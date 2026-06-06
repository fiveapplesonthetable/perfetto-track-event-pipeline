# `track_event` — the whole trace_processor pipeline, end to end

How a Perfetto trace becomes SQL tables: from a blob of protobuf bytes on disk,
through tokenization, sorting, the proto **module** system, sequence state and
interning, **track-event** parsing, the **args parser**, the **plugin**
infrastructure, and proto2 **extensions** — all the way to a row you can
`SELECT`. Taught from the ground up, in C++ detail, with verbatim code snippets
and ASCII diagrams.

The running example throughout is the **`android_framework_track_event`
plugin**: two framework signals — `AndroidProcessStartEvent` (extension field
2010) and `AndroidBinderDiedEvent` (2013) — that ride on ordinary
`TrackEvent`s and end up in `__intrinsic_android_track_event_process(upid,
fw_start_ts, fw_end_ts)`. By the end you'll be able to read, review, and write
this code yourself.

### How to read this

Written for two readers at once:

* **New to Perfetto / protobuf / the trace_processor internals?** Read the
  **📘 Primer** boxes — they teach protobuf wire format, pbzero zero-copy
  decoders, windowed sorting, interning, descriptors, RAII handles, and the
  plugin model from scratch. Read top to bottom.
* **Know the trace_processor code already?** Skip the primers; the **⚙️ For
  Perfetto devs** asides and the verbatim snippets (each tagged with its
  `file:line`) are the substance.

> 📎 **Companion doc:** the full chapter-by-chapter walkthrough lives in
> [**pipeline-deep-dive.md**](pipeline-deep-dive.md). This README is the map and
> the thesis; that file is the territory.

---

## The thesis

trace_processor is a **two-phase, descriptor-driven, modular** proto importer.

1. **Tokenize** every packet cheaply, in arrival order, extracting only its
   timestamp, and stash it.
2. **Sort** the stashed packets into global timestamp order (a bounded window).
3. **Parse** them in timestamp order: route each packet's field id to a
   **module**, which turns it into rows (slices, counters, processes, args…).

Track events are the richest case: they are **stateful** (delta-encoded
timestamps, interned names — meaningless without their *sequence state*), they
materialize into **slices/counters**, and their args are produced by a generic
**descriptor-driven walk** (`ProtoToArgsParser`) that knows nothing about any
specific message.

That last fact is the key to the whole plugin design: because args are produced
by a *generic* walk driven by the descriptor pool, a plugin can **hook the same
walk** — register a parsing override keyed by message type — and get handed the
parsed extension message *for free*, with no second decode, while the fields
*still* flow into the args table. The plugin's job is not to *display* the
fields (the generic walk already does that) but to fold them into the trace's
**process model** and a **structured lifecycle table** that scattered args
cannot express.

And because the extension's *descriptor* is registered only in the **full**
build (not **minimal**), and the plugin's C++ lives in its own target, none of
this pulls the frameworks/base proto into a minimal trace_processor.

---

## The master diagram

The single end-to-end picture. Every chapter zooms into one box.

```
                         ┌──────────────────────────────────────────────┐
   file / pipe bytes ───▶│  TraceProcessor::Parse(TraceBlobView)         │   §2
                         │  ref-counted, zero-copy slice of the bytes    │
                         └───────────────────────┬──────────────────────┘
                                                 │  sniff trace type
                                                 ▼
                         ┌──────────────────────────────────────────────┐
                         │  ProtoTraceReader  — outer stream of          │   §2
                         │  length-delimited TracePackets                │
                         └───────────────────────┬──────────────────────┘
                                                 │  PHASE 1: TOKENIZE (arrival order)
                                                 │  • resolve sequence state / interning   §5
                                                 │  • module->TokenizePacket() by field id  §4,§6
                                                 │  • extract timestamp, push to sorter
                                                 ▼
                         ┌──────────────────────────────────────────────┐
                         │  TraceSorter — windowed sort to global        │   §3
                         │  TIMESTAMP order, then flush                  │
                         └───────────────────────┬──────────────────────┘
                                                 │  PHASE 2: PARSE (timestamp order)
                                                 ▼
                         ┌──────────────────────────────────────────────┐
                         │  ProtoTraceParserImpl → module->ParsePacket   │   §4
                         │  routes field id → module                     │
                         └───────────────────────┬──────────────────────┘
                                                 │  TracePacket.track_event
                                                 ▼
   ┌─────────────────────────────────────────────────────────────────────────────┐
   │  TrackEventModule                                                        §6   │
   │     owns ── TrackEventParser  (THE OWNER, one per trace)                 §7   │
   │                 • args_parser_ (ProtoToArgsParser)                       §9   │
   │                 • plugin registry pointer                               §10   │
   │                 • ParseTrackEvent(ts, blob)                                   │
   │                       └─▶ TrackEventEventImporter (per-event worker)     §7   │
   │                              • resolve track, event type                      │
   │                              • slice_tracker->Begin/Scoped(...)          §8   │
   │                                   1. insert slice row → SliceId               │
   │                                   2. BoundInserter bound to its args          │
   │                                   3. args callback ▼                          │
   │                              • ParseTrackEventArgs(inserter)                  │
   │                                   └─▶ args_parser_.ParseMessage(blob,    §9   │
   │                                         ".perfetto.protos.TrackEvent")        │
   │                                         descriptor-driven walk:               │
   │                                         for each present field…               │
   │                                           reach process_start_event (2010)    │
   │                                             ├─ MaybeApplyOverrideForType  ────┼──▶ PLUGIN  §10,§12
   │                                             │     ".com.android.internal.…"   │    HandleProcessStart
   │                                             │     decode once, side effect    │    • GetOrCreateProcess
   │                                             │     return std::nullopt ────────┼──▶ • SetProcessUid/Name
   │                                             └─ fall through → emit args        │    • fw_start_ts (first-wins)
   └─────────────────────────────────────────────────────────────────────────────┘
                                                 │
                                                 ▼
                         ┌──────────────────────────────────────────────┐
                         │  trace_storage tables                        │  §13
                         │   • slice / process / thread / args          │
                         │   • __intrinsic_android_track_event_process  │
                         └───────────────────────┬──────────────────────┘
                                                 ▼
                                          SELECT … FROM …
```

Two side channels feed the boxes above and are the reason extensions work at all:

```
  full build only:
    RegisterAdditionalModules()  ──▶  DescriptorPool.AddFromFileDescriptorSet(    §11
                                        kAndroidExtensionDescriptor )   (DATA)
        → the walk now RECOGNISES field 2010 as AndroidProcessStartEvent
        → in minimal: not registered → field 2010 = unknown extension → skipped

  plugin registration (full build only):                                          §10
    proto_trace_reader: RegisterDefaultModules()  →  parser ctor publishes
                          args_parser_ to the registry      (registry still empty)
                        register_additional_proto_modules() →  plugin Register()
                          → installs the type overrides on the published parser
```

---

## Table of contents (`pipeline-deep-dive.md`)

1. Protobuf & protozero — the wire, pbzero zero-copy decoders, and proto2 extensions
2. Ingestion — from a blob of bytes to TracePackets
3. Two phases: Tokenize vs Parse, and the TraceSorter
4. The proto module system — `ProtoImporterModule`, contexts, minimal vs full
5. Sequence state & interning — why track events are stateful
6. Track-event tokenization — `TrackEventModule` and the tokenizer
7. Track-event parsing — the owner vs the per-event worker
8. Slices, tracks, and the args trackers
9. The args parser — `ProtoToArgsParser`, the descriptor pool, and overrides
10. The plugin infrastructure — core `Plugin<>` vs `ProtoImporterModule`, and the TrackEvent registry
11. Extensions end-to-end & the descriptor pool wiring
12. The `android_framework` plugin, line by line
13. Tables & storage — how a row becomes SQL
14. One event, bytes → row — the full call stack

> ⚙️ **Provenance.** Every code snippet in the deep-dive is copied verbatim from
> the Perfetto tree and tagged with `file:line`; each chapter was drafted from
> the source and then independently re-checked against it line by line. Where a
> line number drifts between revisions, trust the symbol name.
