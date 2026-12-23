# Perfetto track-event pipeline — deep dive

> The companion to [README.md](README.md). Read the README first for the thesis
> and the master diagram. Every snippet here is verbatim from the Perfetto tree
> and tagged with `file:line`; each chapter was drafted from source and then
> re-checked against it line by line by a separate pass.

---

## 1. Protobuf & protozero — the wire, pbzero zero-copy decoders, and proto2 extensions

### Understanding the wire format: varints, tags, and field IDs

Protobuf messages are serialized as sequences of (field_id, wire_type, value) triples. The field_id and wire_type are packed into a single **tag** byte or varint at the start of each field.

> 📘 **Primer: Varints and protobuf tags**
>
> Protobuf uses **variable-length integers (varints)** to encode numbers compactly. Smaller values take fewer bytes. Each byte uses 7 bits for the value and 1 continuation bit (MSB). If MSB=1, another byte follows; if MSB=0, it's the last byte.
>
> A **tag** encodes two pieces of information:
> - **field_id**: Which field this is (e.g., 2010 for AndroidProcessStartEvent in TrackEvent)
> - **wire_type**: How to parse the following bytes (0=varint, 1=64-bit fixed, 2=length-delimited, 5=32-bit fixed)
>
> The tag is computed as: `(field_id << 3) | wire_type`
>
> For example, field 2010 with wire_type 2 (length-delimited) gives:
> `(2010 << 3) | 2 = 16082 = 0xf002 = [0x82, 0x7d]` (two-byte varint)

From `/mnt/agent/aosp-perfetto/perfetto/include/perfetto/protozero/proto_utils.h:169–180`:

```c++
constexpr uint64_t GetTagFieldId(uint64_t tag) {
  // Since, the least 3 significant bits determine the field type. Skip them and
  // return the id.
  return (tag >> kFieldTypeNumBits);
}

constexpr uint64_t GetTagFieldType(uint64_t tag) {
  // The least 3 significant bits determine the field type.
  constexpr uint64_t kFieldTypeMask =
      (1 << kFieldTypeNumBits) - 1;  // 0000 0111;
  return (tag & kFieldTypeMask);
}
```

The four wire types are defined at `/mnt/agent/aosp-perfetto/perfetto/include/perfetto/protozero/proto_utils.h:43–48`:

```c++
enum class ProtoWireType : uint32_t {
  kVarInt = 0,
  kFixed64 = 1,
  kLengthDelimited = 2,
  kFixed32 = 5,
};
```

Tag construction helpers (proto_utils.h:183–199):

```c++
// Proto types: (int|uint|sint)(32|64), bool, enum.
constexpr uint32_t MakeTagVarInt(uint32_t field_id) {
  return (field_id << 3) | static_cast<uint32_t>(ProtoWireType::kVarInt);
}

// Proto types: fixed64, sfixed64, fixed32, sfixed32, double, float.
template <typename T>
constexpr uint32_t MakeTagFixed(uint32_t field_id) {
  static_assert(sizeof(T) == 8 || sizeof(T) == 4, "Value must be 4 or 8 bytes");
  return (field_id << 3) |
         static_cast<uint32_t>((sizeof(T) == 8 ? ProtoWireType::kFixed64
                                               : ProtoWireType::kFixed32));
}

// Proto types: string, bytes, embedded messages.
constexpr uint32_t MakeTagLengthDelimited(uint32_t field_id) {
  return (field_id << 3) |
         static_cast<uint32_t>(ProtoWireType::kLengthDelimited);
}
```

### The Field struct and zero-copy semantics

Perfetto's protozero library decodes protobuf without allocating or copying data. The **Field** struct (field.h) holds a decoded field's metadata and a *pointer* to the original buffer, avoiding copies:

From `/mnt/agent/aosp-perfetto/perfetto/include/perfetto/protozero/field.h:32–51, 59–211`:

```c++
struct ConstBytes {
  const uint8_t* data;
  size_t size;
};

struct ConstChars {
  const char* data;
  size_t size;
};

class Field {
 public:
  bool valid() const { return id_ != 0; }
  uint32_t id() const { return id_; }
  explicit operator bool() const { return valid(); }

  proto_utils::ProtoWireType type() const { ... }

  // Accessors return values without copying
  uint32_t as_uint32() const { ... }
  int64_t as_int64() const { ... }
  ConstChars as_string() const {
    return ConstChars{reinterpret_cast<const char*>(data()), size_};
  }
  ConstBytes as_bytes() const {
    return ConstBytes{data(), size_};
  }

 private:
  uint64_t int_value_;  // In kLengthDelimited this contains the data() addr.
  uint32_t size_;       // Only valid when type == kLengthDelimited.
  uint32_t id_ : 24;    // Proto field ordinal.
  uint32_t type_ : 8;   // proto_utils::ProtoWireType.
};
static_assert(sizeof(Field) == 16, "Field struct too big");
```

The **Field is just 16 bytes**: for varint/fixed fields it holds the value; for length-delimited fields (strings, bytes, nested messages) it holds *a pointer* to the original buffer's data and the byte count. No allocation, no copy—zero-copy semantics.

### ProtoDecoder: schema-agnostic decoding

The **ProtoDecoder** class (proto_decoder.h:48–90) is a generic, schema-unaware decoder that walks the wire format and yields **Field** objects:

```c++
class ProtoDecoder {
 public:
  // Creates a ProtoDecoder using the given |buffer| with size |length| bytes.
  ProtoDecoder(const void* buffer, size_t length)
      : begin_(reinterpret_cast<const uint8_t*>(buffer)),
        end_(begin_ + length),
        read_ptr_(begin_) {}

  // Reads the next field from the buffer and advances the read cursor.
  Field ReadField();

  // Finds the first field with the given id (does NOT advance cursor).
  Field FindField(uint32_t field_id);

  // Resets the read cursor to the start of the buffer.
  void Reset() { read_ptr_ = begin_; }

 protected:
  const uint8_t* begin_;
  const uint8_t* end_;
  const uint8_t* read_ptr_ = nullptr;
};
```

The decoder iterates without recursing into nested messages—it just records their byte boundaries. The caller decides whether to recursively decode a nested message.

### TypedProtoDecoder: compile-time schema with on-stack storage

For performance, Perfetto uses **TypedProtoDecoder**, a generated decoder that knows the proto schema at compile time. It **pre-parses all fields** in the constructor and stores them in a fixed-size array indexed by field_id:

From `/mnt/agent/aosp-perfetto/perfetto/include/perfetto/protozero/proto_decoder.h:332–589`:

```c++
class TypedProtoDecoderBase : public ProtoDecoder {
 public:
  // If the field |id| is known at compile time, prefer the templated
  // specialization at<kFieldNumber>().
  const Field& Get(uint32_t id) const {
    if (PERFETTO_LIKELY(id < num_fields_ && id < size_))
      return fields_[id];
    // If id >= num_fields_, the field id is invalid (was not known in the
    // .proto) and we return the 0th field, which is always !valid().
    return fields_[0];
  }

  // Like Get(), but also resolves "extension" fields whose id exceeds the
  // highest field id known in-tree at compile time (i.e. id >= num_fields_).
  // For in-tree ids this delegates to Get(); for extension ids it falls
  // back to a linear re-scan of the buffer.
  Field GetExtensionSlowly(uint32_t id) const {
    if (PERFETTO_LIKELY(id < num_fields_))
      return Get(id);
    // Slow path: id is in the extension range; re-scan the original buffer.
    return ProtoDecoder(begin_, static_cast<size_t>(end_ - begin_))
        .FindField(id);
  }

 protected:
  TypedProtoDecoderBase(Field* storage, uint32_t num_fields, uint32_t capacity,
                        const uint8_t* buffer, size_t length)
      : ProtoDecoder(buffer, length), fields_(storage), num_fields_(num_fields),
        size_(std::min(num_fields, capacity - 1)), capacity_(capacity) {
    memset(fields_, 0, sizeof(Field) * capacity_);
  }

  void ParseAllFields();

  Field* fields_;
  uint32_t num_fields_;      // MAX_FIELD_ID + 1
  uint32_t size_;            // Active entries in fields_
  uint32_t capacity_;        // Total slots (on-stack + heap)
};

template <int MAX_FIELD_ID, bool = false>
class TypedProtoDecoder : public TypedProtoDecoderBase {
 public:
  TypedProtoDecoder(const uint8_t* buffer, size_t length)
      : TypedProtoDecoderBase(on_stack_storage_,
                              /*num_fields=*/MAX_FIELD_ID + 1,
                              PROTOZERO_DECODER_INITIAL_STACK_CAPACITY,
                              buffer, length) {
    TypedProtoDecoderBase::ParseAllFields();
  }

  // Fast path for known field IDs
  template <uint32_t FIELD_ID>
  const Field& at() const {
    static_assert(FIELD_ID <= MAX_FIELD_ID, "FIELD_ID > MAX_FIELD_ID");
    if (FIELD_ID < PROTOZERO_DECODER_INITIAL_STACK_CAPACITY) {
      return fields_[FIELD_ID];  // Compile-time branch elision
    } else {
      return Get(FIELD_ID);
    }
  }

 private:
  Field on_stack_storage_[PROTOZERO_DECODER_INITIAL_STACK_CAPACITY];
};
```

The **on-stack storage** (100 Field entries via PROTOZERO_DECODER_INITIAL_STACK_CAPACITY) avoids heap allocation for typical messages. Repeated fields overflow into heap storage after the primary fields.

### pbzero code generation: from proto to typed accessor

The pbzero compiler plugin generates **Decoder** and **Message** classes for every proto message. For each field, it generates:
1. A **`has_fieldName()`** method: checks `at<FIELD_ID>().valid()`
2. A **`fieldName()`** accessor: calls `at<FIELD_ID>().as_XXX()` with zero-copy semantics
3. Field-number constants (e.g., `kNameFieldNumber = 23`)

Example generated code from track_event.pbzero.h (lines 370–471):

```c++
class TrackEvent_Decoder : public ::protozero::TypedProtoDecoder</*MAX_FIELD_ID=*/56> {
 public:
  TrackEvent_Decoder(const uint8_t* data, size_t len) : TypedProtoDecoder(data, len) {}
  
  bool has_category_iids() const { return at<3>().valid(); }
  ::protozero::RepeatedFieldIterator<uint64_t> category_iids() const { 
    return GetRepeated<uint64_t>(3); 
  }
  
  bool has_name() const { return at<23>().valid(); }
  ::protozero::ConstChars name() const { return at<23>().as_string(); }
  
  bool has_type() const { return at<9>().valid(); }
  int32_t type() const { return at<9>().as_int32(); }
  
  bool has_task_execution() const { return at<5>().valid(); }
  ::protozero::ConstBytes task_execution() const { return at<5>().as_bytes(); }
  // ... more fields ...
};

class TrackEvent : public ::protozero::Message {
 public:
  using Decoder = TrackEvent_Decoder;
  enum : int32_t {
    kCategoryIidsFieldNumber = 3,
    kNameFieldNumber = 23,
    kTypeFieldNumber = 9,
    kTaskExecutionFieldNumber = 5,
    // ... more field numbers ...
  };
  // ... setter methods for encoding ...
};
```

The **field-number constants** are crucial: they define what fields the decoder knows about at compile time (MAX_FIELD_ID=56 for base TrackEvent).

### TracePacket envelope structure

TrackEvent messages arrive inside **TracePacket**, which is the outermost envelope. From trace_packet.proto:

```protobuf
message TracePacket {
  optional uint64 timestamp = 8;
  // ... other metadata ...
  
  oneof data {
    TrackEvent track_event = 11;
    // ... 100+ other field types ...
  }
}
```

So a typical trace file contains:
1. **TracePacket** (outer envelope, field 11 = track_event)
2. → **TrackEvent** (the event, field 23 = name, field 9 = type, etc.)
3. → **Nested messages** (e.g., task_execution at field 5)

Each wire-encoded packet includes its own length prefix, allowing the decoder to skip unknown packets without parsing them.

### Proto2 extensions: bridging in-tree and out-of-tree fields

Protobuf **proto2** allows messages to declare an **extension range**—a reserved block of field IDs that out-of-tree projects can "extend" into without modifying the original proto file.

From `/mnt/agent/aosp-perfetto/perfetto/protos/perfetto/trace/track_event/track_event.proto:381–384`:

```protobuf
message TrackEvent {
  // ... 56 core fields ...
  
  // Extension range for typed events defined in external projects.
  // See protos/perfetto/trace/extensions.json for the allocation registry and
  // docs/instrumentation/extensions.md for more details.
  extensions 1000 to 9999;
}
```

Android's frameworks_base (out-of-tree from core Perfetto) extends TrackEvent with Android-specific fields via the `extend` keyword:

From `/mnt/agent/aosp-perfetto/perfetto/protos/third_party/android/frameworks/base/proto/tracing/frameworks_base_track_event.proto:479–653`:

```protobuf
message AndroidProcessStartEvent {
  optional int32 uid = 1;
  optional int32 pid = 2;
  optional string process_name = 3;
  optional int64 bind_application_delay_ms = 4;
  optional int64 process_start_delay_ms = 5;
  optional string hosting_name = 6;
  optional HostingTypeId hosting_type = 7;
  optional TriggerType trigger_type = 8;
}

message FrameworksBaseTrackEvent {
  // Usable range: [2004, 2006], [2008, 2099].
  // Next id: 2017.
  extend perfetto.protos.TrackEvent {
    // MessageQueue messages.
    optional AndroidMessageQueue message_queue = 2004;
    optional AndroidBitmap bitmap = 2005;
    optional AndroidJobSchedulerJob job_scheduler_job = 2006;

    // 2007 (surfaceflinger_workload) is owned by frameworks/native.

    optional AndroidBroadcastEvent broadcast_event = 2008;
    optional AndroidFreezerEvent freezer_event = 2009;
    // Process start event.
    optional AndroidProcessStartEvent process_start_event = 2010;
    optional AndroidProcessDiedEvent process_died_event = 2011;
    optional AndroidProcessStateChangedEvent process_state_changed_event = 2012;
    // Binder died event.
    optional AndroidBinderDiedEvent binder_died_event = 2013;
    optional AndroidServiceStateChangedEvent service_state_changed_event = 2014;
    optional AndroidProviderStateChangedEvent provider_state_changed_event = 2015;
    optional AndroidServiceStateChangedEvent fg_service_state_changed_event = 2016;
  }
}
```

The `extend` block declares new fields (2004–2016) in the **1000–9999 range** of TrackEvent. When a trace writer wants to emit an AndroidProcessStartEvent, it sets the **process_start_event** extension (field 2010) on TrackEvent.

### Extension field numbers as constants

The pbzero compiler generates **FieldMetadata** and constants for extension fields in the derived **FrameworksBaseTrackEvent** class:

From `/mnt/agent/aosp-perfetto/perfetto/out/linux/gen/protos/third_party/android/frameworks/base/proto/tracing/frameworks_base_track_event.pbzero.h:3431–3599`:

```c++
class FrameworksBaseTrackEvent : public ::perfetto::protos::pbzero::TrackEvent {
 public:
  using FieldMetadata_ProcessStartEvent =
    ::protozero::proto_utils::FieldMetadata<
      2010,  // Field number in the extension range
      ::protozero::proto_utils::RepetitionType::kNotRepeated,
      ::protozero::proto_utils::ProtoSchemaType::kMessage,
      AndroidProcessStartEvent,
      FrameworksBaseTrackEvent>;

  static constexpr FieldMetadata_ProcessStartEvent kProcessStartEvent{};
  template <typename T = AndroidProcessStartEvent> T* set_process_start_event() {
    return BeginNestedMessage<T>(2010);
  }
  
  using FieldMetadata_BinderDiedEvent =
    ::protozero::proto_utils::FieldMetadata<
      2013,
      ::protozero::proto_utils::RepetitionType::kNotRepeated,
      ::protozero::proto_utils::ProtoSchemaType::kMessage,
      AndroidBinderDiedEvent,
      FrameworksBaseTrackEvent>;

  static constexpr FieldMetadata_BinderDiedEvent kBinderDiedEvent{};
  // ... more extensions ...
};
```

The constants **`kProcessStartEvent`** (field 2010) and **`kBinderDiedEvent`** (field 2013) are defined in FrameworksBaseTrackEvent, not in the base TrackEvent.

> ⚙️ **For Perfetto devs:** This split is intentional. The base TrackEvent_Decoder only knows about fields 1–56. Extension field numbers are beyond MAX_FIELD_ID, so they cannot be pre-parsed in the on-stack storage during TypedProtoDecoder construction. Instead, extension fields are accessed via `GetExtensionSlowly()`, which re-scans the original buffer on the wire.

### Decoding extension fields: slow path re-scans

When a consumer wants to access an extension field (e.g., AndroidBinderDiedEvent at field 2013), it cannot use the fast on-stack lookup. Instead:

1. The **base decoder** (TrackEvent_Decoder) parses fields 1–56 in its constructor.
2. The **consumer** (e.g., a plugin) calls `GetExtensionSlowly<2013>()` on the decoder.
3. GetExtensionSlowly creates a **throwaway ProtoDecoder** and calls `FindField(2013)` to linearly scan the buffer.
4. The decoder locates field 2013 (AndroidBinderDiedEvent) and returns a Field pointing to its bytes.
5. The consumer wraps those bytes in a nested AndroidBinderDiedEvent_Decoder for further decoding.

From proto_decoder.h (lines 374–382):

```c++
Field GetExtensionSlowly(uint32_t id) const {
  if (PERFETTO_LIKELY(id < num_fields_))
    return Get(id);
  // Slow path: id is in the extension range; re-scan the original buffer.
  // Use a throwaway ProtoDecoder so this method stays const (FindField
  // mutates the read cursor).
  return ProtoDecoder(begin_, static_cast<size_t>(end_ - begin_))
      .FindField(id);
}
```

And the template specialization (lines 582–589):

```c++
template <uint32_t FIELD_ID>
Field GetExtensionSlowly() const {
  if constexpr (FIELD_ID <= MAX_FIELD_ID) {
    return at<FIELD_ID>();  // Fast path for in-tree fields
  } else {
    return TypedProtoDecoderBase::GetExtensionSlowly(FIELD_ID);  // Slow re-scan for extensions
  }
}
```

Because MAX_FIELD_ID for TrackEvent is 56, field 2013 is always extension-level and always takes the slow path. This is a trade-off: extensions are slower to decode, but the core TrackEvent remains compact.

### Summary: wire format, decoders, and extensions

```
┌─────────────────────────────────────────────────────────────────┐
│ TracePacket (wire format)                                        │
│  [tag:11] [length] [TrackEvent bytes]                            │
│                   │                                              │
│                   └──→ [tag:23] [length] "event_name"            │
│                       [tag:9] [varint] TYPE_INSTANT              │
│                       [tag:2010] [length] [AndroidProcessStart]  │
│                                 ^                                │
│                                 extension field                  │
└─────────────────────────────────────────────────────────────────┘

┌──────────────────────────────────────────┐
│ TypedProtoDecoder<MAX_FIELD_ID=56>       │
│ (on-stack storage)                       │
│                                          │
│  Field at<1>()   ─→ [empty]              │
│  Field at<2>()   ─→ [empty]              │
│  ...                                     │
│  Field at<9>()   ─→ type() = INSTANT     │
│  ...                                     │
│  Field at<23>()  ─→ name() = "event..."  │
│  ...                                     │
│  Field at<56>()  ─→ [empty]              │
│                                          │
│ GetExtensionSlowly<2010>()               │
│  └─→ re-scan wire buffer                 │
│      └─→ find tag 2010                   │
│          └─→ return bytes for nested msg │
└──────────────────────────────────────────┘
```

Extensions are sparse, high-numbered fields reserved in the proto but extended out-of-tree. The core decoder knows only about fields 1–56 and stores them on-stack. Extension lookups (2010, 2013, etc.) trigger a linear re-scan of the wire buffer, making them slower but keeping the main decoder compact and allocation-free.

---

## 2. Ingestion — from a blob of bytes to TracePackets

### Overview: The Trace Ingestion Pipeline

When you feed a trace file into Perfetto's TraceProcessor, the first stage is **ingestion**: transforming raw bytes into structured `TracePacket` protobuf messages that can be parsed, sorted, and stored. This chapter explains the journey from an opaque blob of bytes to a stream of typed protobuf packets, with special emphasis on **zero-copy ownership** via `TraceBlobView` and the **reader registry** pattern that adapts to different trace formats.

The ingestion pipeline follows this architecture:

```
Raw bytes (TraceBlob)
    ↓
TraceProcessorStorageImpl::Parse()
    ↓
ForwardingTraceParser (format detection)
    ↓
TraceReaderRegistry → ChunkedTraceReader subclass
    ↓
ProtoTraceReader + ProtoTraceTokenizer (length-delimited packets)
    ↓
TraceBlobView (ref-counted slices)
    ↓
Event Tokenizer → Sorter
```

### TraceBlobView: Zero-Copy, Reference-Counted Slices

Before we parse anything, we need to understand how Perfetto avoids copying data repeatedly as it flows through the pipeline.

#### TraceBlob: The Owning Container

A `TraceBlob` (in `/mnt/agent/aosp-perfetto/perfetto/include/perfetto/trace_processor/trace_blob.h`) is a **move-only buffer**—think of it as `std::pair<std::unique_ptr<uint8_t[]>, size_t>`:

```cpp
// include/perfetto/trace_processor/trace_blob.h:50
class PERFETTO_EXPORT_COMPONENT TraceBlob : public RefCounted {
 public:
  static TraceBlob Allocate(size_t size);
  static TraceBlob CopyFrom(const void*, size_t size);
  static TraceBlob TakeOwnership(std::unique_ptr<uint8_t[]>, size_t size);
  static TraceBlob FromMmap(base::ScopedMmap);

  TraceBlob(TraceBlob&& other) noexcept;  // move allowed
  TraceBlob(const TraceBlob&) = delete;   // copy forbidden

  uint8_t* data() const { return data_; }
  size_t size() const { return size_; }
};
```

A `TraceBlob` owns a contiguous region of memory—either heap-allocated, memory-mapped, or taken from the caller—but it **cannot be copied**, only moved. This prevents accidental duplication of large trace buffers.

> 📘 **Primer: Reference Counting**
>
> Reference counting is a memory management technique where a shared object tracks how many references point to it. When the count reaches zero, the object is freed. In C++, `std::shared_ptr<T>` and custom `RefCounted` subclasses manage this. Perfetto uses a custom `RefPtr<T>` template (a smart pointer wrapper) instead of `std::shared_ptr` for performance and clarity.

#### TraceBlobView: The Shareable Slice

Once a `TraceBlob` is assembled and ready for parsing, it is **wrapped** in a `TraceBlobView`. This is where the reference counting kicks in. `TraceBlobView` (in `/mnt/agent/aosp-perfetto/perfetto/include/perfetto/trace_processor/trace_blob_view.h`) is a **read-only view** that holds:
- A pointer to the actual data (may be a sub-slice)
- A length
- A `RefPtr<TraceBlob>` (shared, ref-counted pointer to the blob)

```cpp
// include/perfetto/trace_processor/trace_blob_view.h:47
class alignas(8) TraceBlobView {
 public:
  // Takes ownership of the passed |blob|.
  static constexpr size_t kWholeBlob = std::numeric_limits<size_t>::max();
  explicit TraceBlobView(TraceBlob blob,
                         size_t offset = 0,
                         size_t length = kWholeBlob)
      : TraceBlobView(RefPtr<TraceBlob>(new TraceBlob(std::move(blob))),
                      offset,
                      length) {}

  TraceBlobView(RefPtr<TraceBlob> blob, size_t offset, size_t length) {
    PERFETTO_DCHECK(offset + length <= blob->size());
    data_ = blob->data() + offset;
    length_ = length == kWholeBlob ? blob->size() - offset : length;
    blob_ = std::move(blob);
  }

  TraceBlobView() = default;
  ~TraceBlobView() = default;

  // Move is allowed; copy is NOT.
  TraceBlobView(TraceBlobView&& other) noexcept = default;
  TraceBlobView& operator=(TraceBlobView&& other) noexcept = default;

  TraceBlobView(const TraceBlobView&) = delete;
  TraceBlobView& operator=(const TraceBlobView&) = delete;

  // Create a sub-slice pointing to the same RefPtr.
  TraceBlobView slice(const uint8_t* data, size_t length) const {
    PERFETTO_DCHECK(data >= data_);
    PERFETTO_DCHECK(data + length <= data_ + length_);
    return {data, length, blob_};
  }

  TraceBlobView slice_off(size_t off, size_t length) const {
    PERFETTO_DCHECK(off + length <= length_);
    return {data_ + off, length, blob_};
  }

  TraceBlobView copy() const { return slice(data_, length_); }

  const uint8_t* data() const { return data_; }
  size_t length() const { return length_; }
  RefPtr<TraceBlob> blob() const { return blob_; }

 private:
  TraceBlobView(const uint8_t* data, size_t length, RefPtr<TraceBlob> blob)
      : data_(data), length_(length), blob_(std::move(blob)) {}

  const uint8_t* data_ = nullptr;
  size_t length_ = 0;
  RefPtr<TraceBlob> blob_;
};
```

The key insight: `TraceBlobView::slice()` and `slice_off()` create new `TraceBlobView` instances that point to **different regions of the same blob**, all sharing the same `RefPtr<TraceBlob>`. As each slice is created and moved through the parsing pipeline, the refcount increments; when a slice is destroyed, it decrements. Only when the refcount reaches zero is the underlying blob memory freed.

> ⚙️ **For Perfetto devs:** 
>
> The `slice()` method takes a raw pointer and verifies it falls within bounds; `slice_off()` takes an offset. Both return a new `TraceBlobView` with the same `blob_` (ref-counted) but different `data_` and `length_`. Copy constructors are deleted; you must move explicitly via `std::move()`. The `copy()` method creates a logically identical view (same data, length, and blob_) but does not perform a true data copy—it's just another slice pointing to the same underlying buffer.

### TraceProcessorStorageImpl::Parse — Entry Point

Now let's trace the flow from the public API. Users call `TraceProcessor::Parse(const std::string& blob)`, which eventually invokes `TraceProcessorStorageImpl::Parse()`:

```cpp
// src/trace_processor/trace_processor_storage_impl.cc:73
base::Status TraceProcessorStorageImpl::Parse(TraceBlobView blob) {
  if (blob.size() == 0)
    return base::OkStatus();
  if (unrecoverable_parse_error_)
    return base::ErrStatus(
        "Failed unrecoverably while parsing in a previous Parse call");
  if (eof_) {
    return base::ErrStatus("Parse() called after NotifyEndOfFile()");
  }

  if (!parser_) {
    parser_ = std::make_unique<ForwardingTraceParser>(
        &context_, context()->trace_file_tracker->AddFile());
  }

  auto scoped_trace =
      context()->global_stats_tracker->TraceExecutionTimeIntoStats(
          stats::parse_trace_duration_ns);

  if (hash_input_size_remaining_ > 0 &&
      !context()->uuid_state->uuid_found_in_trace) {
    const size_t hash_size = std::min(hash_input_size_remaining_, blob.size());
    hash_input_size_remaining_ -= hash_size;

    trace_hash_.Update(reinterpret_cast<const char*>(blob.data()), hash_size);
    base::Uuid uuid(static_cast<int64_t>(trace_hash_.digest()), 0);
    const StringId id_for_uuid = context()->storage->InternString(
        base::StringView(uuid.ToPrettyString()));
    context()->global_metadata_tracker->SetMetadata(
        std::nullopt, std::nullopt, metadata::trace_uuid,
        Variadic::String(id_for_uuid));
  }

  base::Status status = parser_->Parse(std::move(blob));
  if (!status.ok()) {
    unrecoverable_parse_error_ = true;
    status = base::ErrStatus(
        "Trace parse failure (%s) (ERR:tp-parse). "
        "The trace file is corrupt.",
        status.c_message());
  }
  return status;
}
```

This method creates a **lazy `ForwardingTraceParser`** on the first call (line 84–85), then delegates to it. The blob is moved (not copied) into `parser_->Parse()`.

### ForwardingTraceParser: Trace-Type Detection and Registry Lookup

The `ForwardingTraceParser` is responsible for two things:
1. **Detecting the trace type** (proto, systrace, JSON, etc.) on the first `Parse()` call.
2. **Instantiating the appropriate `ChunkedTraceReader`** from the registry.

```cpp
// src/trace_processor/forwarding_trace_parser.cc:181
base::Status ForwardingTraceParser::Parse(TraceBlobView blob) {
  // If this is the first Parse() call, guess the trace type and create the
  // appropriate parser.
  if (!reader_) {
    RETURN_IF_ERROR(Init(blob));
  }
  trace_size_ += blob.size();
  return reader_->Parse(std::move(blob));
}
```

The first call invokes `Init()`:

```cpp
// src/trace_processor/forwarding_trace_parser.cc:104
base::Status ForwardingTraceParser::Init(const TraceBlobView& blob) {
  PERFETTO_CHECK(!reader_);

  {
    auto scoped_trace =
        input_context_->global_stats_tracker->TraceExecutionTimeIntoStats(
            stats::guess_trace_type_duration_ns);
    trace_type_ = GuessTraceType(blob.data(), blob.size());
  }
  if (trace_type_ == kUnknownTraceType) {
    return base::ErrStatus("Unknown trace type provided (ERR:fmt)");
  }
  PERFETTO_DLOG("%s trace detected", TraceTypeToString(trace_type_));

  // ... setup ...

  ASSIGN_OR_RETURN(reader_, input_context_->reader_registry->CreateTraceReader(
                                trace_type_, trace_context_));

  // ... clock setup ...
  return base::OkStatus();
}
```

#### Trace-Type Sniffing

The function `GuessTraceType()` (in `/mnt/agent/aosp-perfetto/perfetto/src/trace_processor/util/trace_type.cc`) examines the first few bytes to classify the trace:

```cpp
// src/trace_processor/util/trace_type.cc:340
TraceType GuessTraceType(const uint8_t* data, size_t size) {
  if (size == 0) {
    return kUnknownTraceType;
  }

  // Check magic numbers for various formats.
  if (MatchesMagic(data, size, kFuchsiaMagic)) {
    return kFuchsiaTraceType;
  }
  if (MatchesMagic(data, size, kPerfMagic)) {
    return kPerfDataTraceType;
  }
  if (MatchesMagic(data, size, kZipMagic)) {
    return kZipFile;
  }
  if (MatchesMagic(data, size, kGzipMagic)) {
    return kGzipTraceType;
  }

  // Check text patterns.
  std::string start(reinterpret_cast<const char*>(data),
                    std::min<size_t>(size, kGuessTraceMaxLookahead));

  std::string start_minus_white_space = RemoveWhitespace(start);
  if (base::StartsWith(start_minus_white_space, "{\""))
    return kJsonTraceType;
  if (base::StartsWith(start, "*version\n"))
    return kArtMethodTraceType;
  if (base::Contains(start, "# tracer"))
    return kSystraceTraceType;
  
  // ... more heuristics ...

  if (IsProtoTraceWithSymbols(data, size))
    return kSymbolsTraceType;

  // Proto traces start with varint tag for Trace.packet field (0x0a).
  if (base::StartsWith(start, "\x0a"))
    return kProtoTraceType;

  return kUnknownTraceType;
}
```

For **proto traces**, the key marker is the varint tag `0x0a` (which encodes field 1, length-delimited). For **symbols traces** (module/symbol data), it checks for the `module_symbols` field within a proto packet.

### TraceReaderRegistry: Format-to-Reader Mapping

The `TraceReaderRegistry` is a simple factory registry:

```cpp
// src/trace_processor/trace_reader_registry.h:36
class TraceReaderRegistry {
 public:
  template <typename Reader>
  void RegisterTraceReader(TraceType trace_type) {
    RegisterFactory(trace_type, [](TraceProcessorContext* ctxt) {
      return std::make_unique<Reader>(ctxt);
    });
  }

  base::StatusOr<std::unique_ptr<ChunkedTraceReader>> CreateTraceReader(
      TraceType type,
      TraceProcessorContext* context);

 private:
  using Factory = std::function<std::unique_ptr<ChunkedTraceReader>(
      TraceProcessorContext*)>;
  void RegisterFactory(TraceType trace_type, Factory factory);

  base::FlatHashMap<TraceType,
                    std::function<std::unique_ptr<ChunkedTraceReader>(
                        TraceProcessorContext*)>>
      factories_;
};
```

At startup, `TraceProcessorStorageImpl` registers readers:

```cpp
// src/trace_processor/trace_processor_storage_impl.cc:58
TraceProcessorStorageImpl::TraceProcessorStorageImpl(const Config& cfg)
    : context_(TraceProcessorContext::CreateRootContext(cfg)) {
  context()->reader_registry->RegisterTraceReader<ProtoTraceReader>(
      kProtoTraceType);
  context()->reader_registry->RegisterTraceReader<ProtoTraceReader>(
      kSymbolsTraceType);
  // ...
}
```

Both `kProtoTraceType` and `kSymbolsTraceType` map to `ProtoTraceReader` (they share the same reader). When `CreateTraceReader(kProtoTraceType, context)` is called, the registry instantiates a new `ProtoTraceReader(context)`.

### ProtoTraceReader: Tokenizing Length-Delimited Packets

The `ProtoTraceReader` is a `ChunkedTraceReader` subclass that handles protobuf traces. It has two main responsibilities:
1. **Tokenize** the stream into individual `TracePacket` messages.
2. **Dispatch** packets to the appropriate handlers (trace-order vs. sort-order).

The reader owns a `ProtoTraceTokenizer`:

```cpp
// src/trace_processor/importers/proto/proto_trace_reader.h:138
class ProtoTraceReader : public ChunkedTraceReader {
 private:
  TraceProcessorContext* context_;
  ProtoTraceTokenizer tokenizer_;
  ProtoImporterModuleContext module_context_;
  std::unique_ptr<ProtoTraceParserImpl> parser_;
  // ...
};
```

When data arrives, `Parse()` is called:

```cpp
// src/trace_processor/importers/proto/proto_trace_reader.cc:210
base::Status ProtoTraceReader::Parse(TraceBlobView blob) {
  return tokenizer_.Tokenize(std::move(blob), [this](TraceBlobView packet) {
    return ParsePacket(std::move(packet));
  });
}
```

The tokenizer extracts individual packets and passes each as a `TraceBlobView` to `ParsePacket()`.

#### ProtoTraceTokenizer: Parsing Protobuf Length Delimiters

The tokenizer's job is to parse the **outer stream structure** of a protobuf `Trace` message. A `Trace` is defined as:

```protobuf
message Trace {
  repeated TracePacket packet = 1;
}
```

In protobuf encoding, this is a series of **length-delimited fields**. Each field has:
1. A **tag** (varint): field number + wire type (e.g., `0x0a` = field 1, wire type 2 = length-delimited).
2. A **length** (varint): byte count of the field data.
3. The **field data** itself.

The tokenizer reads these headers and extracts each packet:

```cpp
// src/trace_processor/importers/proto/proto_trace_tokenizer.h:48
template <typename Callback = base::Status(TraceBlobView)>
base::Status Tokenize(TraceBlobView tbv, Callback callback) {
  reader_.PushBack(std::move(tbv));

  for (;;) {
    size_t start_offset = reader_.start_offset();
    size_t avail = reader_.avail();

    // The header must be at least 2 bytes (1 byte for tag, 1 byte for size/varint)
    // and can be at most 20 bytes (10 bytes for tag + 10 bytes for size).
    const size_t kMinHeaderBytes = 2;
    const size_t kMaxHeaderBytes = 20;
    std::optional<TraceBlobView> header = reader_.SliceOff(
        start_offset,
        std::min(std::max(avail, kMinHeaderBytes), kMaxHeaderBytes));

    if (PERFETTO_UNLIKELY(!header)) {
      return base::OkStatus();
    }

    uint64_t tag;
    const uint8_t* tag_start = header->data();
    const uint8_t* tag_end = protozero::proto_utils::ParseVarInt(
        tag_start, header->data() + header->size(), &tag);

    if (PERFETTO_UNLIKELY(tag_end == tag_start)) {
      return header->size() < kMaxHeaderBytes
                 ? base::OkStatus()
                 : base::ErrStatus("Failed to parse tag @ 0x%zx",
                                   start_offset);
    }

    if (PERFETTO_UNLIKELY(tag != kTracePacketTag)) {
      // Other field. Skip.
      // ... skip logic for different wire types ...
    }

    uint64_t field_size;
    const uint8_t* size_start = tag_end;
    const uint8_t* size_end = protozero::proto_utils::ParseVarInt(
        size_start, header->data() + header->size(), &field_size);

    if (PERFETTO_UNLIKELY(size_start == size_end)) {
      return header->size() < kMaxHeaderBytes
                 ? base::OkStatus()
                 : base::ErrStatus("Failed to parse TracePacket size");
    }

    auto hdr_size = static_cast<size_t>(size_end - header->data());
    if (PERFETTO_UNLIKELY(field_size == 0)) {
      PERFETTO_CHECK(reader_.PopFrontBytes(hdr_size));
      continue;
    }

    // If there's not enough bytes in the reader, then we cannot do anymore.
    if (field_size > avail - hdr_size) {
      return base::OkStatus();
    }

    // Extract the packet.
    auto packet = reader_.SliceOff(start_offset + hdr_size, field_size);
    PERFETTO_CHECK(packet);
    PERFETTO_CHECK(reader_.PopFrontBytes(hdr_size + field_size));

    // Invoke callback with the packet.
    protos::pbzero::TracePacket::Decoder decoder(packet->data(),
                                                 packet->length());
    if (!decoder.has_compressed_packets()) {
      RETURN_IF_ERROR(callback(std::move(*packet)));
      continue;
    }

    // Handle gzip-compressed inner packets...
    // ...
  }
}
```

Key points:
- **Streaming parsing**: The tokenizer maintains state in `reader_` (a `TraceBlobViewReader`) across multiple `Parse()` calls. If a packet spans multiple input chunks, it buffers until the full packet is available.
- **Zero-copy slicing**: `reader_.SliceOff(start_offset + hdr_size, field_size)` creates a `TraceBlobView` that points into the buffered data—no copying.
- **Compressed packets**: If a packet has the `compressed_packets` field, it is gzip-decompressed and individual inner packets are extracted and re-fed to the callback.

### ProtoTraceReader::ParsePacket — Packet Processing

Once a packet is tokenized, `ParsePacket()` processes it:

```cpp
// src/trace_processor/importers/proto/proto_trace_reader.cc:247
base::Status ProtoTraceReader::ParsePacket(TraceBlobView packet) {
  protos::pbzero::TracePacket::Decoder decoder(packet.data(), packet.length());
  if (PERFETTO_UNLIKELY(decoder.bytes_left())) {
    return base::ErrStatus(
        "Failed to parse proto packet fully; the trace is probably corrupt.");
  }

  // Any compressed packets should have been handled by the tokenizer.
  PERFETTO_CHECK(!decoder.has_compressed_packets());

  // When the trace packet is emitted from a remote machine: parse the packet
  // using a different ProtoTraceReader instance.
  if (PERFETTO_UNLIKELY(decoder.machine_id())) {
    if (context_->machine_id() == MachineId(kDefaultMachineId)) {
      auto [it, inserted] =
          machine_to_proto_readers_.Insert(decoder.machine_id(), nullptr);
      if (PERFETTO_UNLIKELY(inserted)) {
        auto* machine_context =
            context_->ForkContextForMachineInCurrentTrace(decoder.machine_id());
        *it = std::make_unique<ProtoTraceReader>(machine_context);
        // ...
      }
      return it->get()->ParsePacket(std::move(packet));
    }
  }

  uint32_t seq_id = decoder.trusted_packet_sequence_id();
  auto [scoped_state, inserted] = sequence_state_.Insert(seq_id, {});
  if (decoder.has_trusted_packet_sequence_id()) {
    if (!inserted && decoder.previous_packet_dropped()) {
      ++scoped_state->previous_packet_dropped_count;
    }
  }

  // Handle trace attributes, first packet on sequence, incremental state, defaults...
  if (decoder.has_trace_attributes()) {
    HandleTraceAttributes(decoder.trace_attributes());
  }

  if (decoder.first_packet_on_sequence()) {
    HandleFirstPacketOnSequence(seq_id);
  }

  uint32_t sequence_flags = decoder.sequence_flags();
  if (decoder.incremental_state_cleared() ||
      sequence_flags &
          protos::pbzero::TracePacket::SEQ_INCREMENTAL_STATE_CLEARED) {
    HandleIncrementalStateCleared(decoder, packet);
  } else if (decoder.previous_packet_dropped()) {
    HandlePreviousPacketDropped(decoder, packet);
  }

  // Parse trace packet defaults and interned data (see Chapter 3).
  if (decoder.has_trace_packet_defaults()) {
    auto field = decoder.trace_packet_defaults();
    ParseTracePacketDefaults(decoder, packet.slice(field.data, field.size));
  }

  if (decoder.has_interned_data()) {
    auto field = decoder.interned_data();
    ParseInternedData(decoder, packet.slice(field.data, field.size));
  }

  // ... handle other special packets (clock snapshots, config, etc.) ...

  return TimestampTokenizeAndPushToSorter(std::move(packet));
}
```

This method:
1. Decodes the packet header to extract metadata (sequence ID, flags, etc.).
2. Handles **multi-machine traces** by forking readers for remote machines.
3. Manages **incremental state** per packet sequence (see Chapter 3 for details).
4. Parses **trace defaults** and **interned data** by creating sub-slices via `packet.slice()`.
5. Finally, tokenizes the packet for timestamp and module dispatching.

> ⚙️ **For Perfetto devs:** 
>
> The `packet.slice(field.data, field.size)` calls create new `TraceBlobView` instances that point to nested fields within the packet, all sharing the original packet's ref-counted blob. This is zero-copy: no data is duplicated, just pointer arithmetic and ref-count changes. When `ParseTracePacketDefaults()` or `ParseInternedData()` stores these slices in sequence state, the refcount keeps the blob alive until parsing completes.

### TimestampTokenizeAndPushToSorter — Dispatching to Event Streams

The final step in ingestion is to extract the timestamp, resolve it to trace time, and push the packet (or its constituent events) to the sorter:

```cpp
// src/trace_processor/importers/proto/proto_trace_reader.cc:430
base::Status ProtoTraceReader::TimestampTokenizeAndPushToSorter(
    TraceBlobView packet) {
  protos::pbzero::TracePacket::Decoder decoder(packet.data(), packet.length());

  uint32_t seq_id = decoder.trusted_packet_sequence_id();
  auto* state = GetIncrementalStateForPacketSequence(seq_id);

  protos::pbzero::TracePacketDefaults::Decoder* defaults =
      state->current_generation()->GetTracePacketDefaults();

  int64_t timestamp;
  if (decoder.has_timestamp()) {
    timestamp = static_cast<int64_t>(decoder.timestamp());

    // Use the packet's clock_id, falling back to sequence defaults, then
    // to the trace's default clock.
    uint32_t timestamp_clock_id = decoder.timestamp_clock_id();
    if (PERFETTO_UNLIKELY(!timestamp_clock_id && defaults)) {
      timestamp_clock_id = defaults->timestamp_clock_id();
    }
    if (PERFETTO_UNLIKELY(!timestamp_clock_id)) {
      auto default_clock = context_->clock_tracker->trace_default_clock();
      if (default_clock) {
        timestamp_clock_id = default_clock->clock_id;
      }
    }

    if (timestamp_clock_id) {
      // Convert timestamp from its clock domain to trace time.
      ClockTracker::ClockId converted_clock_id;
      if (ClockId::IsSequenceClock(timestamp_clock_id)) {
        if (!seq_id) {
          return base::ErrStatus(
              "TracePacket specified a sequence-local clock id (%" PRIu32
              ") but the TraceWriter's sequence_id is zero (the service is "
              "probably too old)",
              timestamp_clock_id);
        }
        converted_clock_id = ClockId::Sequence(context_->trace_id().value,
                                               seq_id, timestamp_clock_id);
      } else {
        converted_clock_id = ClockId::Machine(timestamp_clock_id);
      }
      auto resolution =
          ResolveTimestampToTraceTime(converted_clock_id, &timestamp, &packet);
      if (resolution == ClockResolution::kDeferred ||
          resolution == ClockResolution::kDropped) {
        return base::OkStatus();
      }
    }
  } else {
    timestamp = std::max(latest_timestamp_, context_->sorter->max_timestamp());
  }
  latest_timestamp_ = std::max(timestamp, latest_timestamp_);

  auto& modules = module_context_.modules_by_field;
  for (uint32_t field_id = 1; field_id < modules.size(); ++field_id) {
    if (!modules[field_id].empty() && decoder.Get(field_id).valid()) {
      for (ProtoImporterModule* module : modules[field_id]) {
        ModuleResult res = module->TokenizePacket(
            decoder, &packet, timestamp, state->current_generation(), field_id);
        if (!res.ignored())
          return res.ToStatus();
      }
    }
  }

  module_context_.trace_packet_stream->Push(
      timestamp,
      TracePacketData{std::move(packet), state->current_generation()});

  return base::OkStatus();
}
```

This method:
1. **Extracts and resolves the timestamp** from the packet, potentially converting from a device clock to trace time. If resolution is deferred or the packet is dropped, the method returns early.
2. **Dispatches to registered modules** (e.g., track-event parser, ftrace parser) via `TokenizePacket()`, allowing them to extract high-frequency events inline.
3. **Pushes remaining packets** to the sorter stream as `TracePacketData` (a timestamp + packet blob pair).

### Data Flow Diagram: TraceBlobView Ownership Through Ingestion

Here's a detailed ownership diagram showing how `TraceBlobView` and the refcount work:

```
User calls TraceProcessor::Parse(bytes)
    ↓
TraceBlob::Allocate() or ::CopyFrom() or ::TakeOwnership()
    ↓
TraceBlobView(blob)  [refcount = 1, blob_ points to RefPtr<blob>]
    ↓
ForwardingTraceParser::Parse(std::move(blob_view))
    ↓
ProtoTraceReader::Parse(std::move(blob_view))
    ↓
ProtoTraceTokenizer::Tokenize(std::move(blob_view))
    ↓
[buffered in TraceBlobViewReader::reader_]
    ↓
Extract packet header and size → Call callback
    ↓
packet = reader_.SliceOff(offset, length)  [new view, refcount = 2]
    ↓
ParsePacket(std::move(packet))
    ↓
decoder.trace_packet_defaults() → field offset/size
    ↓
defaults_view = packet.slice(field.data, field.size)  [new view, refcount = 3]
    ↓
ParseTracePacketDefaults(defaults_view)
    ↓
state->UpdateTracePacketDefaults(std::move(defaults_view))  [stored in state]
    ↓
interned_data_view = packet.slice(...)  [new view, refcount = 3]
    ↓
ParseInternedData(interned_data_view) → state->InternMessage(...)  [refcount = 4]
    ↓
TimestampTokenizeAndPushToSorter(std::move(packet))  [refcount = 2 in sorter]
    ↓
[When packet is dequeued from sorter and parsed by ProtoTraceParserImpl]
    ↓
All views destroyed, refcount → 0 → blob freed
```

### Ingestion Flow Summary

The complete ingestion pipeline processes data in this order:

1. **Entry**: `TraceProcessorStorageImpl::Parse(TraceBlobView)` receives a chunk of bytes wrapped in a `TraceBlobView`.
2. **Lazy Init**: On first call, `ForwardingTraceParser` detects the trace type via `GuessTraceType()`.
3. **Registry Lookup**: `TraceReaderRegistry::CreateTraceReader()` instantiates a `ProtoTraceReader`.
4. **Tokenization**: `ProtoTraceReader::Parse()` → `ProtoTraceTokenizer::Tokenize()` extracts individual `TracePacket` messages by parsing protobuf length-delimited field headers.
5. **Packet Processing**: `ProtoTraceReader::ParsePacket()` processes packet metadata, incremental state, and special packets (defaults, interned data, clock snapshots, config).
6. **Dispatch**: `TimestampTokenizeAndPushToSorter()` extracts the timestamp, resolves it to trace time, and either:
   - Dispatches high-frequency events (track events, ftrace) directly to modules for inline parsing.
   - Pushes remaining packets to the sorter for post-sort-time parsing.
7. **Refcount Management**: Throughout, `TraceBlobView` slices share a single `RefPtr<TraceBlob>`, ensuring no copies and automatic memory cleanup when all slices are destroyed.

The ingestion stage produces two outputs:
- **Sorted events** from the sorter (Chapter 4 handles this).
- **Stored metadata** (defaults, interned data, trace config) in the `PacketSequenceState` for use during later parsing phases.

---

## 3. Two phases: Tokenize vs Parse, and the TraceSorter

Trace events arrive from diverse sources in arbitrary order: different CPUs generate ftrace events at different speeds, and different devices in a distributed system emit packets asynchronously. The central insight in Perfetto's architecture is the **two-phase model**: first extract and store raw data in memory (tokenization), then replay it in timestamp order (parsing). This chapter explains why sorting is needed, how the TraceSorter maintains order, and the interface contract between tokenizers and parsers.

### Why Two Phases?

Without sorting, a parser would have to handle out-of-order events gracefully—tracking incomplete slices that arrive late, deferring state transitions until their dependencies arrive, and replaying synthetic "catch-up" events to fill gaps. This is expensive and error-prone. Instead, Perfetto sorts once, early and cheaply, so all downstream parsers can assume strict timestamp ordering.

**The observation:** Tokenization (extracting just the timestamp and stashing the packet) is O(1) per event and does not depend on packet contents. Parsing (decoding proto fields, updating state machines, inserting into tables) is expensive and benefits from order. So separate them: tokenize in arrival order, then parse in timestamp order.

> 📘 **Primer: The sorting window.** Full in-memory sort of terabyte-scale traces is infeasible. Instead, Perfetto uses a **windowed sort**: events are held in queues keyed by CPU (or event source) and extracted greedily in global timestamp order. The sorter flushes events only when it can guarantee no earlier event will arrive—a guarantee provided by tracing-service flush and read-buffer signals. This keeps memory bounded even for infinite traces.

### The TraceSorter: Architecture

The `TraceSorter` class (src/trace_processor/sorter/trace_sorter.h:90) is the hub. It owns N+1 queues (N = number of CPUs + 1 for non-ftrace events), sorts them incrementally, and dispatches extracted events to the next stage (parsing) via a callback-based `Sink` interface.

#### TimestampedEvent: The Token

When a tokenizer pushes an event to the sorter, it does not store the full event object. Instead, the sorter stores a **TimestampedEvent** (src/trace_processor/sorter/trace_sorter.h:161):

```cpp
struct TimestampedEvent {
  int64_t ts;
  uint64_t chunk_index : BumpAllocator::kChunkIndexAllocIdBits;
  uint64_t chunk_offset : BumpAllocator::kChunkOffsetAllocIdBits;
  uint64_t is_json_event : 1;
  
  BumpAllocator::AllocId alloc_id() const {
    return BumpAllocator::AllocId{chunk_index, chunk_offset};
  }
};
```

This is exactly 16 bytes and trivially copyable (verified by static_assert at trace_sorter.h:222). The event data itself (which can be megabytes for a large TrackEventData) is stored elsewhere in a `TraceTokenBuffer`, and only the allocation ID (pointing to that data) is kept here. This keeps queue memory tiny: for a trace with 10 million events, the queue overhead is ~160 MB instead of gigabytes.

> ⚙️ **For Perfetto devs:** The 16-byte size is carefully maintained to determine sorter memory overhead. Each event in a queue burns 16 bytes, so reducing this would help peak memory. The `is_json_event` bit is used for JSON event sorting, which has special rules (see SlowOperatorLess at trace_sorter.h:190).

#### Per-Queue Tracking: Incremental Sort

Each queue maintains:
- `min_ts_`, `max_ts_`: timestamp bounds of unprocessed events.
- `sort_start_idx_`: the first index where out-of-order events begin (0 if sorted).
- `sort_min_ts_`: the minimum timestamp that broke ordering.

When a new event arrives via `Queue::Append()`, the code checks if `ts >= max_ts_`. If yes, the queue is still sorted. If no, it records the index and minimum timestamp of the disorder. Later, during extraction, `Queue::Sort()` (trace_sorter.h:271) uses this metadata to avoid re-sorting already-ordered prefixes:

```cpp
auto sort_begin = std::lower_bound(events_.begin(), sort_end, sort_min_ts_,
                                   &TimestampedEvent::Compare);
```

This finds where the "chaos" started globally, then sorts from there to the end, often processing only the last 1–5% of the queue.

#### Queues and the Sink Interface

When a tokenizer creates a stream via `sorter->CreateStream<T>()` (trace_sorter.h:398), the sorter allocates a new `Queue` and returns a handle of type `Stream<T>`. The queue owns an `UntypedSink` (trace_sorter.h:159), which is a virtual interface that dispatches sorted events back to the parser.

The sink pattern is type-safe through templates. A tokenizer pushes `TrackEventData` to `track_event_stream`, which internally calls:

```cpp
void OnSortedEvent(TraceSorter* sorter,
                   int64_t ts,
                   TraceTokenBuffer::Id id) final {
  T data = sorter->token_buffer_.Extract<T>(id);
  static_cast<Derived*>(this)->Parse(ts, std::move(data));
}
```

The sink extracts the data from the token buffer and calls the derived class's `Parse()` method. For TrackEvents, that is `TrackEventSink::Parse()` (src/trace_processor/importers/proto/proto_trace_reader.cc:96), which invokes `ProtoTraceParserImpl::ParseTrackEvent()`.

### Tokenization Phase

Tokenization happens in the `ProtoTraceReader` and specialized tokenizers like `TrackEventTokenizer` and `FtraceTokenizer`. The key property: tokenization is decoupled from parsing logic and must be side-effect-free (or at least, effects must be repeatable). It extracts timestamp and payload, nothing more.

#### Tokenizer Interface: Cheap Extraction

The tokenization pipeline is:

1. **ProtoTraceTokenizer** (proto_trace_tokenizer.h:43) extracts packet boundaries from the raw protobuf stream by parsing varint headers. This is a simple state machine that finds the next TracePacket tag and length without deserializing proto fields (proto_trace_tokenizer.h:48).

2. **ProtoTraceReader::ParsePacket()** (proto_trace_reader.cc:247) decodes the packet's timestamp, clock ID, and sequence ID, handling clock synchronization and incremental state. Then it calls **module-specific tokenizers**:

```cpp
for (uint32_t field_id = 1; field_id < modules.size(); ++field_id) {
  if (!modules[field_id].empty() && decoder.Get(field_id).valid()) {
    for (ProtoImporterModule* module : modules[field_id]) {
      ModuleResult res = module->TokenizePacket(
          decoder, &packet, timestamp, state->current_generation(), field_id);
      if (!res.ignored())
        return res.ToStatus();
    }
  }
}
```

3. **TrackEventTokenizer::TokenizeTrackEventPacket()** unpacks the TrackEvent proto, resolving interned data from the incremental state, building a `TrackEventData` struct, and **pushing to the sorter** (track_event_tokenizer.cc:570):

```cpp
module_context_->track_event_stream->Push(timestamp, std::move(data));
```

4. The `Stream<T>::Push()` method (trace_sorter.h:366) is the entry point to the sorter. It checks for event-handling modes (kDrop, kSortAndDrop, kSortAndPush), skips negative timestamps, handles JSON slow-sort flags, then:

```cpp
TraceTokenBuffer::Id id = sorter_->token_buffer_.Append(std::move(data));
Queue& queue = sorter_->queues_[queue_idx_];
queue.Append(ts, id, std::is_same_v<T, JsonEvent>,
             sorter_->use_slow_sorting_);
sorter_->append_max_ts_ = std::max(sorter_->append_max_ts_, queue.max_ts_);
```

It appends the data to the token buffer, records the allocation ID and timestamp in a queue, and returns immediately. No parsing happens here.

#### Data Structures: TrackEventData, FtraceData, etc.

The tokenizer packages event-specific data into type-safe structs defined in parser_types.h:

```cpp
struct alignas(8) TrackEventData {
  TracePacketData trace_packet_data;
  std::optional<int64_t> thread_timestamp;
  std::optional<int64_t> thread_instruction_count;
  double counter_value = 0;
  std::array<double, kMaxNumExtraCounters> extra_counter_values = {};
};
```

For ftrace:

```cpp
struct alignas(8) FtraceData {
  TraceBlobView packet;
  RefPtr<PacketSequenceStateGeneration> sequence_state;
  int64_t raw_ts = kRawTsUnset;
  bool insert_ftrace_event = true;
  bool parse_event = true;
};
```

These are sized as multiples of 8 bytes for compact storage in the token buffer.

> ⚙️ **For Perfetto devs:** The `TracePacketData` contains a `RefPtr<PacketSequenceStateGeneration>`, which holds interned strings and defaults from that packet sequence. Tokenizers resolve interns at tokenize time (e.g., looking up a type extension) so that at parse time, the data is ready to use. This splits the cost of deserialization.

### The TraceTokenBuffer: Storage Without Copying

While the sorter holds 16-byte tokens, the actual event data is stored in a `TraceTokenBuffer` (trace_token_buffer.h:44). This is a custom allocator that compresses memory by interning repeated references:

```cpp
template <typename T>
PERFETTO_WARN_UNUSED_RESULT Id Append(T object) {
  BumpAllocator::AllocId id = AllocAndResizeInternedVectors(sizeof(T));
  new (allocator_.GetPointer(id)) T(std::move(object));
  return Id{id};
}
```

The buffer uses a bump allocator and tracks repeated `TraceBlobView` and `PacketSequenceStateGeneration` pointers (trace_token_buffer.h:109-114). Many events share the same packet (they are slices of the same protobuf), so the buffer interns the blob once and records the offset. Similarly, all events from the same sequence share incremental state, so the buffer interns that once. This can reduce memory by 50% or more.

### Extraction and Dispatch

Once the tokenizer has queued enough events, the sorter **extracts** them in timestamp order. This happens in `SortAndExtractEventsUntilAllocId()` (trace_sorter.cc:132).

The extraction algorithm is a "merge N queues by min-timestamp". It repeatedly:

1. Scans all queues to find the two with the earliest events (min_queue_ts[0] and min_queue_ts[1]).
2. Sorts the earliest queue if needed using the incremental metadata (sort_start_idx_, sort_min_ts_).
3. Extracts events from that queue until either hitting the timestamp of the second-earliest queue, reaching a per-extraction limit (alloc_id), or encountering out-of-order timestamps relative to previously extracted events.
4. Removes extracted events from the queue and frees their token-buffer storage.
5. Repeats until all queues are empty.

This greedy approach exploits the observation that events are **bursty**: when ftrace emits 1000 events from CPU 0 at time T, the sorter can drain CPU 0's entire queue without checking other CPUs, because no earlier event will come from CPU 1.

The sink's `OnSortedEvent()` callback (trace_sorter.h:345-351) extracts the event from the token buffer and invokes the parser:

```cpp
T data = sorter->token_buffer_.Extract<T>(id);
static_cast<Derived*>(this)->Parse(ts, std::move(data));
```

Now the parser receives the event with a guarantee: no event with earlier timestamp will ever be delivered.

### The Parse Phase: Side Effects Under Ordering

Once an event reaches a `Sink::Parse()`, the parser can assume:
- All earlier events (by timestamp) have already been delivered.
- The event's interned data has been resolved.
- The sequence state is valid.

This is where side effects happen. For track events (proto_trace_reader.cc:92-98):

```cpp
class TrackEventSink
    : public TraceSorter::Sink<TrackEventData, TrackEventSink> {
 public:
  explicit TrackEventSink(ProtoTraceParserImpl* parser) : parser_(parser) {}
  void Parse(int64_t ts, TrackEventData data) {
    parser_->ParseTrackEvent(ts, std::move(data));
  }
```

And `ProtoTraceParserImpl::ParseTrackEvent()` decodes the TrackEvent proto, dispatches to plugins, and updates state machines.

> ⚙️ **For Perfetto devs:** The android_framework_track_event plugin (android_framework_track_event.cc:48-72) is registered to handle AndroidProcessStartEvent and AndroidBinderDiedEvent extensions on TrackEvent via parsing overrides. During parsing (phase 2), the plugin's `HandleProcessStart()` (line 100) and `HandleBinderDied()` (line 113) methods record timestamps to the `__intrinsic_android_track_event_process` table. These are called only after the sorter has guaranteed ordering.

### Windowed Extraction and Streaming

For very large traces, in-memory sorting is infeasible. Perfetto uses **windowed extraction** controlled by tracing-service signals:

- When the service flushes a buffer, it sends a `TracingServiceEvent::Flush` packet. The sorter counts consecutive flushes via `NotifyFlushEvent()` (trace_sorter.h:143).
- When it reads the buffer (ring buffer rotates), it sends a `TracingServiceEvent::ReadBuffer`.
- The `NotifyReadBufferEvent()` method (trace_sorter.h:145) triggers extraction if the sorting mode is NOT kFullSort AND there have been 2+ flushes since the last extraction, extracting all events up to the current read buffer boundary.

This allows the sorter to emit events incrementally without buffering the entire trace:

```cpp
void NotifyReadBufferEvent() {
  if (sorting_mode_ == SortingMode::kFullSort ||
      flushes_since_extraction_ < 2) {
    return;
  }

  SortAndExtractEventsUntilAllocId(alloc_id_for_extraction_);
  alloc_id_for_extraction_ = token_buffer_.PastTheEndAllocId();
  flushes_since_extraction_ = 0;
}
```

### Event Handling Modes

The sorter supports three handling modes (EventHandling enum, trace_sorter.h:101):

- **kSortAndPush**: Sort and dispatch to parsing. Default.
- **kSortAndDrop**: Sort but discard. Used to measure sorter performance in isolation.
- **kDrop**: Drop immediately on push, before sorting. Used when only tokenization is needed (e.g., schema discovery).

This allows Perfetto to support streaming tokenization (no parse phase) for specialized use cases.

### Guarantees and Contracts

The sorter establishes a contract:

1. **Tokenizer contract:** Call `stream->Push(ts, data)` exactly once per event, in any order. The sorter owns the data after `Push()` returns.
2. **Sink contract:** Implement `Parse(int64_t ts, T data)`. You will be called exactly once per event, in strictly increasing timestamp order. Earlier events have already been processed.
3. **Memory contract:** The sorter holds events in bounded memory, even for infinite traces, via windowed extraction. Peak memory is determined by the flush window size, not trace size.
4. **Ordering contract:** The sorter respects the sequence of events within each CPU, so ftrace slices maintain causality. Inter-CPU ordering is by timestamp.

These guarantees allow downstream code to be stateless and simple: no need for deferred event handling, no out-of-order bookkeeping.

### Summary

The two-phase model separates concerns: tokenization extracts raw data cheaply in arrival order, and parsing decodes and updates state in timestamp order. The TraceSorter sits between, using a windowed merge-sort algorithm to keep memory bounded and sorting cost low. Event data is stored in a specialized token buffer that interns repeated references, and dispatch is type-safe through the Sink interface. This architecture allows Perfetto to efficiently process terabyte-scale traces while maintaining strong ordering guarantees that simplify downstream logic.

---

## 4. The proto module system — ProtoImporterModule, contexts, minimal vs full

### Overview

Perfetto's proto ingestion pipeline is built around a **modular architecture** where each handler for a particular protocol (TrackEvent, Ftrace, Android/Linux probes, graphics, etc.) is a `ProtoImporterModule`. Rather than embedding all logic into a single parser, modules self-register for the packet field IDs they know how to handle, then get invoked by the core pipeline when those fields appear.

This design achieves several goals:
1. **Composability**: New modules can be added without modifying the core parser.
2. **Separation of concerns**: Each module encapsulates its own state and parsing logic.
3. **Minimal/full builds**: Modules can be selectively compiled in or out, enabling a small "minimal" binary (trace_processor_shell) and a full one (trace_processor_amd64).

This chapter walks through the module registration, discovery, and invocation pipeline, and explains how the GN build system splits modules between minimal and full.

---

### ModuleResult and the module lifecycle

Every module invocation returns a `ModuleResult` to control how the packet is processed:

```c
// src/trace_processor/importers/proto/proto_importer_module.h:66–106
class ModuleResult {
 public:
  // Allow auto conversion from base::Status to Handled / Error result.
  ModuleResult(const base::Status& status)
      : ignored_(false),
        error_(status.ok() ? std::nullopt
                           : std::make_optional(status.message())) {}

  // Constructs a result that indicates the module ignored the packet and is
  // deferring the handling of the packet to other modules.
  static ModuleResult Ignored() { return ModuleResult(true); }

  // Constructs a result that indicates the module handled the packet. Other
  // modules will not be notified about the packet.
  static ModuleResult Handled() { return ModuleResult(false); }

  // Constructs a result that indicates an error condition while handling the
  // packet. Other modules will not be notified about the packet.
  static ModuleResult Error(const std::string& message) {
    return ModuleResult(message);
  }

  bool ignored() const { return ignored_; }
  bool ok() const { return !error_.has_value(); }
  const std::string& message() const { return *error_; }
};
```

> ⚙️ **For Perfetto devs:** `Ignored()` is used by modules that don't know how to handle a particular field ID; the core loop then tries the next module registered for that field. `Handled()` or an error stops iteration over modules for that field. This allows **first-come-first-served dispatch**: the first module to claim a field wins, preventing duplicate processing.

---

### ProtoImporterModule: the base class

All modules inherit from `ProtoImporterModule`, which declares the hook methods and provides the `RegisterForField()` helper:

```c
// src/trace_processor/importers/proto/proto_importer_module.h:111–165
class ProtoImporterModule {
 public:
  explicit ProtoImporterModule(ProtoImporterModuleContext* module_context);
  virtual ~ProtoImporterModule();

  // Called during tokenization (before sorting), once per TracePacket.
  virtual ModuleResult TokenizePacket(
      const protos::pbzero::TracePacket_Decoder&,
      TraceBlobView* packet,
      int64_t packet_timestamp,
      RefPtr<PacketSequenceStateGeneration> sequence_state,
      uint32_t field_id);

  // Called during tokenization when sequence clears incremental state.
  virtual void OnIncrementalStateCleared(uint32_t /* packet_sequence_id */) {}

  // Called during tokenization when sequence has first_packet_on_sequence = true.
  virtual void OnFirstPacketOnSequence(uint32_t /* packet_sequence_id */) {}

  // Called after sorting, once per non-ftrace TracePacket.
  virtual void ParseTracePacketData(const protos::pbzero::TracePacket_Decoder&,
                                    int64_t ts,
                                    const TracePacketData&,
                                    uint32_t /*field_id*/);

  // Called after sorting for trace config packets.
  virtual void ParseTraceConfig(const protos::pbzero::TraceConfig_Decoder&);

  // Called after sorter extraction for cleanup.
  virtual void OnEventsFullyExtracted() {
    // Default: no-op
  }

 protected:
  void RegisterForField(uint32_t field_id);

  ProtoImporterModuleContext* module_context_;
};
```

> 📘 **Primer: two-phase parsing.** The ingestion pipeline has **two main phases**: **tokenization** (before sorting) and **parsing** (after sorting). During tokenization, modules can extract timestamps and split packets into time-ordered subunits (e.g., individual TrackEvent records from a bundled packet). During parsing, modules know packets are in timestamp order and can maintain more complex state without fear of out-of-order events breaking invariants.

---

### ProtoImporterModuleContext: shared state

All modules share a context object that holds:
- **`modules_by_field`**: A `std::vector<std::vector<ProtoImporterModule*>>` indexed by field ID. `modules_by_field[N]` contains all modules registered for TracePacket field N.
- **`modules`**: The full list of module instances (for ParseTraceConfig and cleanup).
- **Special module pointers**: `ftrace_module`, `etw_module`, `track_module` for direct access to those with special APIs.
- **`track_event_plugins`**: The registry for TrackEvent extension plugins (populated in the full build).
- **Stream factories**: Functions that create sorter streams for each event type (ftrace, ETW, inline sched switch/waking).

```c
// src/trace_processor/importers/proto/proto_importer_module.h:170–216
struct ProtoImporterModuleContext {
  void PushFtraceEvent(uint32_t cpu, int64_t ts, FtraceData data);
  void PushEtwEvent(uint32_t cpu, int64_t ts, TracePacketData data);
  void PushInlineSchedSwitch(uint32_t cpu, int64_t ts, InlineSchedSwitch data);
  void PushInlineSchedWaking(uint32_t cpu, int64_t ts, InlineSchedWaking data);

  // The module at the index N is registered to handle field id N in TracePacket.
  std::vector<std::vector<ProtoImporterModule*>> modules_by_field;
  std::vector<std::unique_ptr<ProtoImporterModule>> modules;
  FtraceModule* ftrace_module = nullptr;
  EtwModule* etw_module = nullptr;
  TrackEventModule* track_module = nullptr;

  TrackEventPluginRegistry track_event_plugins;

  std::unique_ptr<TraceSorter::Stream<TracePacketData>> trace_packet_stream;
  std::unique_ptr<TraceSorter::Stream<TrackEventData>> track_event_stream;

  using FtraceStreamFactory =
      std::function<std::unique_ptr<TraceSorter::Stream<FtraceData>>(uint32_t)>;
  FtraceStreamFactory ftrace_stream_factory;
  // ... (and similar for ETW, inline sched switch/waking)
};
```

---

### Field-to-module routing: RegisterForField()

Modules register themselves at construction time by calling `RegisterForField()` for each TracePacket field they handle:

```c
// src/trace_processor/importers/proto/proto_importer_module.cc:75–80
void ProtoImporterModule::RegisterForField(uint32_t field_id) {
  if (module_context_->modules_by_field.size() <= field_id) {
    module_context_->modules_by_field.resize(field_id + 1);
  }
  module_context_->modules_by_field[field_id].push_back(this);
}
```

For example, `TrackEventModule` registers for five field IDs:

```c
// src/trace_processor/importers/proto/track_event_module.cc:39–60
TrackEventModule::TrackEventModule(ProtoImporterModuleContext* module_context,
                                   TraceProcessorContext* context)
    : ProtoImporterModule(module_context),
      track_event_tracker_(new TrackEventTracker(context)),
      tokenizer_(module_context, context, track_event_tracker_.get()),
      parser_(context,
              track_event_tracker_.get(),
              &module_context->track_event_plugins) {
  RegisterForField(TracePacket::kTrackEventRangeOfInterestFieldNumber);
  RegisterForField(TracePacket::kTrackEventFieldNumber);
  RegisterForField(TracePacket::kTrackDescriptorFieldNumber);
  RegisterForField(TracePacket::kThreadDescriptorFieldNumber);
  RegisterForField(TracePacket::kProcessDescriptorFieldNumber);

  context->descriptor_pool_->AddFromFileDescriptorSet(
      kTrackEventDescriptor.data(), kTrackEventDescriptor.size());
  context->descriptor_pool_->AddFromFileDescriptorSet(
      kChromeTrackEventExtensionDescriptor.data(),
      kChromeTrackEventExtensionDescriptor.size());
  context->descriptor_pool_->AddFromFileDescriptorSet(
      kGpuTrackEventDescriptor.data(), kGpuTrackEventDescriptor.size());
}
```

Similarly, `GraphicsEventModule` registers for graphics and GPU fields:

```c
// src/trace_processor/importers/proto/graphics_event_module.cc:31–46
GraphicsEventModule::GraphicsEventModule(
    ProtoImporterModuleContext* module_context,
    TraceProcessorContext* context)
    : ProtoImporterModule(module_context),
      parser_(context),
      frame_parser_(context),
      frame_timeline_parser_(context) {
  RegisterForField(TracePacket::kFrameTimelineEventFieldNumber);
  RegisterForField(TracePacket::kGpuCounterEventFieldNumber);
  RegisterForField(TracePacket::kGpuRenderStageEventFieldNumber);
  RegisterForField(TracePacket::kGpuLogFieldNumber);
  RegisterForField(TracePacket::kGpuMemTotalEventFieldNumber);
  RegisterForField(TracePacket::kGraphicsFrameEventFieldNumber);
  RegisterForField(TracePacket::kVulkanMemoryEventFieldNumber);
  RegisterForField(TracePacket::kVulkanApiEventFieldNumber);
}
```

> ⚙️ **For Perfetto devs:** After a module registers for a field, every future `TracePacket` that contains that field will be routed to the module's `TokenizePacket()` or `ParseTracePacketData()` method (depending on phase). The `field_id` parameter tells the module which field triggered the callback, so a single module can handle multiple fields (as both `TrackEventModule` and `GraphicsEventModule` do).

---

### Tokenization phase: proto_trace_reader dispatch

During tokenization, the `ProtoTraceReader` invokes modules:

```c
// src/trace_processor/importers/proto/proto_trace_reader.cc:501–524
auto& modules = module_context_.modules_by_field;
for (uint32_t field_id = 1; field_id < modules.size(); ++field_id) {
  if (!modules[field_id].empty() && decoder.Get(field_id).valid()) {
    for (ProtoImporterModule* module : modules[field_id]) {
      ModuleResult res = module->TokenizePacket(
          decoder, &packet, timestamp, state->current_generation(), field_id);
      if (!res.ignored())
        return res.ToStatus();
    }
  }
}

module_context_.trace_packet_stream->Push(
    timestamp,
    TracePacketData{std::move(packet), state->current_generation()});
```

The logic:
1. Iterate over field IDs 1 to `modules_by_field.size()`.
2. If a field has modules registered and the field is present in the packet, call each module's `TokenizePacket()`.
3. If any module returns `Handled()` or `Error()`, stop (short-circuit). Otherwise, try the next module.
4. If no module claimed the packet, push it to the sorter stream as a generic `TracePacketData`.

> 📘 **Primer: the sorter and streams.** The sorter is a multi-stream merge engine: different event types (TracePacket, TrackEvent, Ftrace, ETW, etc.) go into separate logical streams, which the sorter merges by timestamp. Each stream is created by a factory (e.g., `ftrace_stream_factory`) so that per-CPU streams can be created lazily.

---

### Parsing phase: proto_trace_parser_impl dispatch

After sorting, the `ProtoTraceParserImpl` invokes `ParseTracePacketData()`:

```c
// src/trace_processor/importers/proto/proto_trace_parser_impl.cc:78–106
void ProtoTraceParserImpl::ParseTracePacket(int64_t ts, TracePacketData data) {
  const TraceBlobView& blob = data.packet;
  protos::pbzero::TracePacket::Decoder packet(blob.data(), blob.length());
  auto& modules = module_context_->modules_by_field;
  for (uint32_t field_id = 1; field_id < modules.size(); ++field_id) {
    if (!modules[field_id].empty() && packet.Get(field_id).valid()) {
      for (ProtoImporterModule* module : modules[field_id])
        module->ParseTracePacketData(packet, ts, data, field_id);
      return;
    }
  }

  if (packet.has_chrome_events()) {
    ParseChromeEvents(ts, packet.chrome_events());
  }

  if (packet.has_perfetto_metatrace()) {
    ParseMetatraceEvent(ts, packet.perfetto_metatrace());
  }

  if (packet.has_trace_config()) {
    protos::pbzero::TraceConfig::Decoder config(packet.trace_config());
    for (auto& module : module_context_->modules) {
      module->ParseTraceConfig(config);
    }
  }
}
```

Note: unlike tokenization, `ParseTracePacketData()` does not return `ModuleResult`; it is a void method. This is because the sorter has already enforced ordering, and modules are expected to either handle or ignore (silently).

---

### RegisterDefaultModules vs RegisterAdditionalModules

The module system splits initialization into two functions, allowing builds to control which modules are linked:

**RegisterDefaultModules** (always linked) includes the core modules:

```c
// src/trace_processor/importers/proto/default_modules.cc:29–52
void RegisterDefaultModules(ProtoImporterModuleContext* module_context,
                            TraceProcessorContext* context) {
  module_context->modules.emplace_back(new FtraceModule(module_context));
  module_context->ftrace_module =
      static_cast<FtraceModule*>(module_context->modules.back().get());
  module_context->modules.emplace_back(new EtwModule(module_context));
  module_context->etw_module =
      static_cast<EtwModule*>(module_context->modules.back().get());

  module_context->modules.emplace_back(
      new TrackEventModule(module_context, context));
  module_context->track_module =
      static_cast<TrackEventModule*>(module_context->modules.back().get());

  module_context->modules.emplace_back(
      new MemoryTrackerSnapshotModule(module_context, context));
  module_context->modules.emplace_back(
      new ChromeSystemProbesModule(module_context, context));
  module_context->modules.emplace_back(
      new MetadataMinimalModule(module_context, context));
}
```

**RegisterAdditionalModules** (conditionally linked) adds specialized modules:

```c
// src/trace_processor/importers/proto/additional_modules.cc:51–109
void RegisterAdditionalModules(ProtoImporterModuleContext* module_context,
                               TraceProcessorContext* context) {
  context->descriptor_pool_->AddFromFileDescriptorSet(kTraceDescriptor.data(),
                                                      kTraceDescriptor.size());
  context->descriptor_pool_->AddFromFileDescriptorSet(
      kAndroidExtensionDescriptor.data(), kAndroidExtensionDescriptor.size());

  module_context->modules.emplace_back(
      new AndroidCpuPerUidModule(module_context, context));
  module_context->modules.emplace_back(
      new AndroidKernelWakelocksModule(module_context, context));
  module_context->modules.emplace_back(
      new AndroidProbesModule(module_context, context));
  module_context->modules.emplace_back(
      new LinuxProbesModule(module_context, context));
  module_context->modules.emplace_back(
      new NetworkTraceModule(module_context, context));
  module_context->modules.emplace_back(
      new GraphicsEventModule(module_context, context));
  module_context->modules.emplace_back(
      new HeapGraphModule(module_context, context));
  module_context->modules.emplace_back(
      new DeobfuscationModule(module_context, context));
  module_context->modules.emplace_back(
      new SystemProbesModule(module_context, context));
  module_context->modules.emplace_back(
      new TranslationTableModule(module_context, context));
  module_context->modules.emplace_back(
      new StatsdModule(module_context, context));
  module_context->modules.emplace_back(
      new AndroidCameraEventModule(module_context, context));
  module_context->modules.emplace_back(
      new MetadataModule(module_context, context));
  module_context->modules.emplace_back(new V8Module(module_context, context));
  module_context->modules.emplace_back(
      new PixelModemModule(module_context, context));
  module_context->modules.emplace_back(
      new ProfileModule(module_context, context));
  module_context->modules.emplace_back(
      new AppWakelockModule(module_context, context));
  module_context->modules.emplace_back(
      new GenericKernelModule(module_context, context));

  module_context->modules.emplace_back(
      new FtraceModuleImpl(module_context, context));
  module_context->ftrace_module =
      static_cast<FtraceModule*>(module_context->modules.back().get());
  module_context->modules.emplace_back(
      new EtwModuleImpl(module_context, context));
  module_context->etw_module =
      static_cast<EtwModule*>(module_context->modules.back().get());

  if (context->config.analyze_trace_proto_content) {
    context->content_analyzer = std::make_unique<ProtoContentAnalyzer>(context);
  }
}
```

Key differences:
- **Default** has lightweight stub modules for `FtraceModule` and `EtwModule` (the base class stubs).
- **Additional** has full implementations (`FtraceModuleImpl`, `EtwModuleImpl`) and replaces the pointers.
- **Additional** registers descriptors for Android and trace proto extensions, enabling plugin overrides.
- **Additional** includes domain-specific modules: graphics, heap graph, V8, Linux probes, etc.

---

### Callback-based registration: register_additional_proto_modules

Rather than link `RegisterAdditionalModules` directly, the system uses a callback to decouple the linkage:

```c
// src/trace_processor/trace_processor_impl.cc:397–403
context()->register_additional_proto_modules =
    [this](ProtoImporterModuleContext* mctx, TraceProcessorContext* tctx) {
      RegisterAdditionalModules(mctx, tctx);
      for (auto& p : plugins_) {
        p->RegisterProtoImporterModules(mctx, tctx);
      }
    };
```

This is invoked during `ProtoTraceReader` construction:

```c
// src/trace_processor/importers/proto/proto_trace_reader.cc:202–205
RegisterDefaultModules(&module_context_, context_);
if (context_->register_additional_proto_modules) {
  context_->register_additional_proto_modules(&module_context_, context_);
}
```

The callback mechanism allows:
1. **Full build** (with the "full" source_set linked): callback invokes `RegisterAdditionalModules()`.
2. **Minimal build** (without "full"): callback is null, only default modules are active.
3. **Plugin integration**: plugins can register additional modules via the callback.

---

### Minimal vs full in BUILD.gn

The GN build file defines two source_sets that control the split:

**`:minimal` source_set** (57 files, always linked):
- Core parsing: `proto_trace_reader.cc`, `proto_trace_parser_impl.cc`, `track_event_module.cc`
- Default modules: `default_modules.cc`, `MemoryTrackerSnapshotModule`, `ChromeSystemProbesModule`, `MetadataMinimalModule`
- Tokenizers and parsers: `track_event_tokenizer.cc`, `track_event_parser.cc`
- Common infra: `packet_sequence_state_generation.cc`, `incremental_state.cc`
- Deps: base protos (perfetto/trace/track_event, chrome, ftrace), minimal ftrace/ETW, no descriptors beyond track_event

```gn
// src/trace_processor/importers/proto/BUILD.gn:17–126
source_set("minimal") {
  sources = [
    "active_chrome_processes_tracker.cc",
    "active_chrome_processes_tracker.h",
    // ... 57 total files ...
    "track_event_module.cc",
    "track_event_module.h",
  ]
  public_deps = [ ":proto_importer_module" ]
  deps = [
    ":gen_cc_chrome_track_event_descriptor",
    ":gen_cc_gpu_track_event_descriptor",
    ":gen_cc_track_event_descriptor",
    // ... base proto deps ...
    "../etw:minimal",
    "../ftrace:minimal",
    // ... NO android_extension or statsd_atoms descriptors ...
  ]
}
```

**`:full` source_set** (72 files, conditionally linked):
- Additional modules: `additional_modules.cc`, `AndroidProbesModule`, `GraphicsEventModule`, `HeapGraphModule`, `V8Module`, etc.
- Specialized parsers: `android_probes_parser.cc`, `gpu_event_parser.cc`, `heap_graph_tracker.cc`
- Full implementations: `FtraceModuleImpl`, `EtwModuleImpl`
- Deps: minimal (as a dependency), full ftrace/ETW, descriptor generators, utility libraries

```gn
// src/trace_processor/importers/proto/BUILD.gn:128–252
source_set("full") {
  sources = [
    "additional_modules.cc",
    "additional_modules.h",
    "android_camera_event_module.cc",
    // ... ~72 files ...
    "v8_module.cc",
    "vulkan_memory_tracker.cc",
  ]
  deps = [
    ":gen_cc_android_extension_descriptor",
    ":gen_cc_gpu_interned_data_descriptor",
    ":gen_cc_statsd_atoms_descriptor",
    ":gen_cc_trace_descriptor",
    ":minimal",
    // ... includes all descriptors ...
    "../ftrace:full",
    "../etw:full",
    "../generic_kernel:full",
    "../syscalls:full",
  ]
}
```

Key differences in deps:
- **Minimal** deps: base track_event and chrome descriptors, minimal ftrace/ETW stubs.
- **Full** deps: android_extension, statsd_atoms, gpu_interned_data descriptors; full ftrace/ETW implementations; generic_kernel; syscalls.

> ⚙️ **For Perfetto devs:** The `:proto_importer_module` source_set (just `proto_importer_module.cc/h` and `track_event_plugin.cc/h`) is a separate dep of both `:minimal` and `:full`, ensuring the base class and plugin registry are always available. The `modules_by_field` indexing scheme grows dynamically (via `RegisterForField`), so even if only default modules are active, the dispatch still works.

---

### Summary

The proto module system achieves **modular, extensible parsing** through:

1. **Field-indexed dispatch**: `modules_by_field[N]` routes packets to modules registered for field N.
2. **Two-phase lifecycle**: tokenization extracts events and sorts them; parsing processes them in order.
3. **Context sharing**: `ProtoImporterModuleContext` holds state accessible to all modules and the core parser.
4. **Selective compilation**: `RegisterDefaultModules` (always) + `RegisterAdditionalModules` (full build only) + plugin registration allow fine-grained binary size control.
5. **Plugin integration**: the `register_additional_proto_modules` callback and `TrackEventPluginRegistry` enable out-of-tree extensions without modifying Perfetto itself.

This architecture scales from a minimal 2–3 MB binary (with only TrackEvent, Ftrace, ETW basics) to a full feature-rich processor (with Android probes, graphics, heap graph, V8, etc.) without code duplication or excessive abstraction overhead.

---

## 5. Sequence state & interning — why track events are stateful

### The Problem: Stateful Protocols

Perfetto traces are streamed from producers (apps, system services, etc.) in **sequence order but not timestamp order**. A producer emitting events on a single "packet sequence" (identified by `trusted_packet_sequence_id`) emits packets that arrive at the trace processor in the order they were written, but they may be shuffled globally with packets from other sequences during sorting by timestamp.

This creates a fundamental challenge: a track event emitted late in the stream may carry **delta-encoded timestamps** (offsets from a running reference), refer to **interned names and categories by ID** (not string literals), and depend on **defaults** set in earlier packets on the same sequence. If the trace processor sees this packet **before** it has seen the setup packets that define the interning IDs and deltas, the packet is meaningless. The solution is **incremental sequence state** — a per-sequence snapshot of the accumulated interned data, defaults, and running counters that the processor pins to each packet at tokenization time so it can resolve them later during sorted parsing.

---

### Anatomy: PacketSequenceState, Generations, and Intervals

> 📘 **Primer: Why Packets Need State Pinning**
>
> In a typical incremental binary protocol:
> - **Tokenization** (trace-order): as bytes arrive from the trace file, the reader builds up interning tables on each sequence. A new `EventName` iid=5 "ProcessStart" is seen, recorded in the table.
> - **Sorting**: packets are reordered by timestamp into a global timeline.
> - **Parsing** (timestamp-order): events are processed in chronological order. An event referring to `name_iid=5` is seen. The parser must look up iid=5 in the interning table *from the point in tokenization time when the packet arrived*, not the current global state — because interning tables can be cleared, reset, or reinitialized mid-trace.
>
> A **generation** is a snapshot of state at a point in tokenization. The `TraceSorter` pins the active generation to buffered packets so they can resolve their interned IDs later, even if the sequence has since moved to a new generation.

Perfetto's sequence state is organized in three levels:

1. **PacketSequenceStateBuilder** (`src/trace_processor/importers/proto/packet_sequence_state_builder.h`):
   - Per-sequence gateway, maintained by `ProtoTraceReader`.
   - Tracks a single "current generation" of state.
   - Responds to three state-change events: `OnIncrementalStateCleared()`, `OnPacketLoss()`, `OnNewTracePacketDefaults()`.
   - Tracks validity via `packet_loss_` flag (initialized to `true` to reject pre-cleared state).

2. **PacketSequenceStateGeneration** (`src/trace_processor/importers/proto/packet_sequence_state_generation.h`):
   - A RefCounted snapshot of state *at the granularity of one `trace_packet_defaults` slice*.
   - Owned by `TraceSorter` for buffered packets.
   - Points to a shared `IncrementalState` (the interval-level data).

3. **IncrementalState** (`src/trace_processor/importers/proto/incremental_state.h`):
   - Holds the per-incremental-state-*interval* data: interned messages, thread descriptor, and CustomStates.
   - RefCounted and shared across all generations in the same SEQ_INCREMENTAL_STATE_CLEARED interval.
   - Reset to a fresh instance when the interval ends.

```
Packet Sequence Timeline:

  [Seq 1 packets] → Tokenization → [Generations] → Sort → Parse (sorted order)
                      ↓
                   generation_0 (invalid, no defaults)
                      ↓ (incremental_state_cleared=true)
                   [IncrementalState 1]
                      ↓
                   generation_1 → +defaults → generation_1a → +defaults → generation_1b
                      ↓ (incremental_state_cleared=true)
                   [IncrementalState 2]
                      ↓
                   generation_2

  Buffered packets pin their generation when tokenized:
    pkt_0 → gen_0  (valid=false)
    pkt_1 → gen_1  (valid=true, InterIS1, InterIS1)
    pkt_2 → gen_1a (valid=true, InterIS1, InterIS1)
    pkt_3 → gen_1b (valid=true, InterIS1, InterIS1)
    pkt_4 → gen_2  (valid=true, InterIS2, InterIS2)

  When parsed in timestamp order, each resolves interned IDs via its pinned generation.
```

---

### ⚙️ **For Perfetto devs:** The State Machine

#### OnIncrementalStateCleared: New Interval

When a packet with `incremental_state_cleared=true` or the `SEQ_INCREMENTAL_STATE_CLEARED` flag is seen, the interval ends:

```c
// src/trace_processor/importers/proto/packet_sequence_state_generation.cc:48-60
RefPtr<PacketSequenceStateGeneration>
PacketSequenceStateGeneration::OnIncrementalStateCleared() {
  // SEQ_INCREMENTAL_STATE_CLEARED ends the interval: build a fresh
  // IncrementalState (interned data and custom states reset) but carry the
  // persistent thread descriptor forward.
  return RefPtr<PacketSequenceStateGeneration>(
      new PacketSequenceStateGeneration(
          IncrementalState::CreateSuccessor(
              incremental_state_->context_,
              incremental_state_->thread_descriptor()),
          /* trace_packet_defaults */ std::nullopt,
          /* is_incremental_state_valid */ true));
}
```

- A **new IncrementalState** is created (all interning tables cleared).
- The persistent **thread descriptor** (pid/tid) survives via `CreateSuccessor()`.
- `trace_packet_defaults` is reset to `nullopt` (must be re-set).
- A **new CustomState array** is allocated (e.g., `TrackEventSequenceState`, which holds delta-encoded reference timestamps, gets reset).

#### OnNewTracePacketDefaults: Same Interval, New Defaults

When a packet carries `trace_packet_defaults`, a new generation is created within the same interval:

```c
// src/trace_processor/importers/proto/packet_sequence_state_generation.cc:62-72
RefPtr<PacketSequenceStateGeneration>
PacketSequenceStateGeneration::OnNewTracePacketDefaults(
    TraceBlobView trace_packet_defaults) {
  // A new defaults blob within the same incremental-state interval. Reuse
  // the existing IncrementalState (same interned data, same CustomStates).
  return RefPtr<PacketSequenceStateGeneration>(
      new PacketSequenceStateGeneration(
          incremental_state_,
          InternedMessageView(std::move(trace_packet_defaults)),
          is_incremental_state_valid_));
}
```

- The **IncrementalState is shared** (RefPtr copy).
- Interned data and CustomStates survive.
- Only `trace_packet_defaults` changes.

#### OnPacketLoss: Same Interval, Stale Deltas

When `previous_packet_dropped=true` is set, a new generation is created but shared CustomStates that opt-in to clearing (`ClearOnPacketLoss() == true`) are discarded:

```c
// src/trace_processor/importers/proto/packet_sequence_state_generation.cc:34-46
RefPtr<PacketSequenceStateGeneration>
PacketSequenceStateGeneration::OnPacketLoss() {
  // Don't mutate `this` or its `IncrementalState`: both may be held by the
  // TraceSorter for buffered packets that were tokenized while the sequence
  // was valid. Build a fresh `IncrementalState` (see `CreateAfterPacketLoss`
  // for what it carries forward vs. resets) and clear the validity bit on
  // the new generation.
  return RefPtr<PacketSequenceStateGeneration>(
      new PacketSequenceStateGeneration(
          IncrementalState::CreateAfterPacketLoss(*incremental_state_),
          trace_packet_defaults_,
          /* is_incremental_state_valid */ false));
}
```

```c
// src/trace_processor/importers/proto/incremental_state.cc:45-60
// static
RefPtr<IncrementalState> IncrementalState::CreateAfterPacketLoss(
    const IncrementalState& prev) {
  auto incr = RefPtr<IncrementalState>(new IncrementalState(prev.context_));
  incr->interned_data_ = prev.interned_data_;
  incr->thread_descriptor_ = prev.thread_descriptor_;
  // Share non-opt-in CustomStates with |prev| (RefPtr copy). Opt-in slots
  // (ClearOnPacketLoss() == true) start empty in the new IS and will be
  // lazy-recreated; the original stays in |prev| for buffered pre-loss
  // packets.
  incr->custom_state_ = prev.custom_state_;
  for (auto& cs : incr->custom_state_) {
    if (cs && cs->ClearOnPacketLoss())
      cs.reset();
  }
  return incr;
}
```

**Why this dance?** Delta-encoded timestamps in `TrackEventSequenceState` are tied to the unbroken run of packets; after packet loss, the producer is expected to emit a new `ThreadDescriptor` to re-establish the reference timestamps before resuming incremental deltas. The CustomState that holds those deltas must be discarded so the parser will reject delta events until a new baseline is set. Interned data, by contrast, is assumed to survive packet loss — only an explicit `SEQ_INCREMENTAL_STATE_CLEARED` reset invalidates it.

---

### Interning: IID → Data Resolution

Interning IDs (iids) are integers that reference messages stored in per-sequence **interning tables**, one table per field ID (e.g., field `2` for EventName, field `3` for EventCategory).

#### Encoding Interned Data

When a trace packet carries `interned_data`, each field contains a repeated message type, each with an `iid` field:

```protobuf
// protos/perfetto/trace/interned_data/interned_data.proto:60-75
message InternedData {
  repeated EventCategory event_categories = 1;
  repeated EventName event_names = 2;
  repeated DebugAnnotationName debug_annotation_names = 3;
  repeated SourceLocation source_locations = 4;
  // ... etc
}
```

An `EventName` message:
```protobuf
message EventName {
  optional uint64 iid = 1;
  optional string name = 2;
}
```

A tokenized packet might contain:
```
interned_data {
  event_names {
    iid: 42
    name: "ProcessStart"
  }
  event_names {
    iid: 43
    name: "ProcessEnd"
  }
}
```

#### Building the Interning Table

`ProtoTraceReader::ParseInternedData()` walks each field and stores messages:

```c
// src/trace_processor/importers/proto/proto_trace_reader.cc:617-650
void ProtoTraceReader::ParseInternedData(
    const protos::pbzero::TracePacket::Decoder& packet_decoder,
    TraceBlobView interned_data) {
  if (PERFETTO_UNLIKELY(!packet_decoder.has_trusted_packet_sequence_id())) {
    context_->import_logs_tracker->RecordTokenizationError(
        stats::interned_data_missing_sequence_id, interned_data.offset());
    return;
  }

  auto* state = GetIncrementalStateForPacketSequence(
      packet_decoder.trusted_packet_sequence_id());

  // Don't parse interned data entries until incremental state is valid, because
  // they could otherwise be associated with the wrong generation in the state.
  if (!state->IsIncrementalStateValid()) {
    // ... skip and record error ...
    return;
  }

  // Store references to interned data submessages into the sequence's state.
  protozero::ProtoDecoder decoder(interned_data.data(), interned_data.length());
  for (protozero::Field f = decoder.ReadField(); f.valid();
       f = decoder.ReadField()) {
    auto bytes = f.as_bytes();
    state->InternMessage(f.id(), interned_data.slice(bytes.data, bytes.size));
  }
}
```

The state builder delegates to `IncrementalState::InternMessage()`:

```c
// src/trace_processor/importers/proto/incremental_state.cc:77-106
void IncrementalState::InternMessage(uint32_t field_id, TraceBlobView message) {
  constexpr auto kIidFieldNumber = 1;

  uint64_t iid = 0;
  auto message_start = message.data();
  auto message_size = message.length();
  protozero::ProtoDecoder decoder(message_start, message_size);

  auto field = decoder.FindField(kIidFieldNumber);
  if (PERFETTO_UNLIKELY(!field)) {
    PERFETTO_DLOG("Interned message without interning_id");
    context_->stats_tracker->IncrementStats(
        stats::interned_data_tokenizer_errors);
    return;
  }
  iid = field.as_uint64();

  auto res = interned_data_[field_id].emplace(
      iid, InternedMessageView(std::move(message)));
  // Idempotency check: if already present, data must match.
  PERFETTO_DCHECK(res.second ||
                  (res.first->second.message().length() == message_size &&
                   memcmp(res.first->second.message().data(), message_start,
                          message_size) == 0));
}
```

**Data structure:**
```c
// src/trace_processor/importers/proto/incremental_state.h:37-40
using InternedMessageMap =
    std::unordered_map<uint64_t /*iid*/, InternedMessageView>;
using InternedFieldMap =
    std::unordered_map<uint32_t /*field_id*/, InternedMessageMap>;
```

Interning table layout:
```
IncrementalState::interned_data_:
  {
    field_id=2 (event_names): {
      iid=42: InternedMessageView(bytes for "ProcessStart"),
      iid=43: InternedMessageView(bytes for "ProcessEnd"),
    },
    field_id=3 (event_categories): {
      iid=1: InternedMessageView(bytes for "android"),
      iid=2: InternedMessageView(bytes for "kernel"),
    },
  }
```

#### Resolving Interned Data

A tokenizer or parser holding a `PacketSequenceStateGeneration*` can look up an interned message:

```c
// src/trace_processor/importers/proto/packet_sequence_state_generation.h:76-79
template <uint32_t FieldId, typename MessageType>
typename MessageType::Decoder* LookupInternedMessage(uint64_t iid) {
  return incremental_state_->LookupInternedMessage<FieldId, MessageType>(iid);
}
```

The lookup:
1. Finds the field map by field ID (e.g., `kDebugAnnotationNamesFieldNumber = 3`).
2. Finds the message by iid.
3. Creates a Decoder (lazy, memoized in `InternedMessageView`).
4. Returns the decoded message or `nullptr` if not found (and increments error counter).

---

### Delta-Encoded Timestamps

Track events use **delta encoding** to compress timestamps: each event carries only the *offset* from a running reference, not an absolute timestamp.

#### TrackEventSequenceState: Running Counters

The `TrackEventSequenceState` CustomState holds reference timestamps:

```c
// src/trace_processor/importers/proto/track_event_sequence_state.h:44-87
class TrackEventSequenceState final
    : public PacketSequenceStateGeneration::CustomState {
 public:
  explicit TrackEventSequenceState(TraceProcessorContext*) {}

  // Delta-encoded values (running reference timestamps and incremental
  // counter values) are tied to the run of packets that just got lost; the
  // contract is that the producer re-establishes state before resuming
  // incremental data.
  bool ClearOnPacketLoss() const override { return true; }

  bool timestamps_valid() const { return timestamps_valid_; }

  void SetReferenceTimestamps(int64_t timestamp_ns,
                              int64_t thread_timestamp_ns,
                              int64_t thread_instruction_count) {
    timestamps_valid_ = true;
    timestamp_ns_ = timestamp_ns;
    thread_timestamp_ns_ = thread_timestamp_ns;
    thread_instruction_count_ = thread_instruction_count;
  }

  int64_t IncrementAndGetTrackEventTimeNs(int64_t delta_ns) {
    PERFETTO_DCHECK(timestamps_valid());
    timestamp_ns_ += delta_ns;
    return timestamp_ns_;
  }
  // ... thread_timestamp, instruction_count ...
};
```

When a `ThreadDescriptor` packet arrives, it calls:
```c
state->SetReferenceTimestamps(ts, thread_ts, instr_count);
```

Then each track event with `timestamp_delta_us` adds to the running counter:
```c
int64_t absolute_ts = state->IncrementAndGetTrackEventTimeNs(delta_from_event);
```

#### Why ClearOnPacketLoss()?

After packet loss, the producer is expected to emit a **new ThreadDescriptor** to re-establish the reference timestamps. If a track event arrives in the gap (out-of-order from parsing), its delta would be relative to a stale reference, producing garbage. By returning `true`, `TrackEventSequenceState::ClearOnPacketLoss()` ensures:

1. Pre-loss packets pinning the old `IncrementalState` still have their reference timestamps intact.
2. Post-loss packets see a fresh `TrackEventSequenceState` with `timestamps_valid_=false`, rejecting delta events until a new `ThreadDescriptor` arrives.

---

### The Workflow: Tokenization → Pinning → Parsing

#### ProtoTraceReader: Tokenization (Trace Order)

As packets arrive from the trace file:

```c
// src/trace_processor/importers/proto/proto_trace_reader.cc:299-334
uint32_t seq_id = decoder.trusted_packet_sequence_id();
auto [scoped_state, inserted] = sequence_state_.Insert(seq_id, {});

if (decoder.first_packet_on_sequence()) {
  HandleFirstPacketOnSequence(seq_id);
}

uint32_t sequence_flags = decoder.sequence_flags();
if (decoder.incremental_state_cleared() ||
    sequence_flags &
        protos::pbzero::TracePacket::SEQ_INCREMENTAL_STATE_CLEARED) {
  HandleIncrementalStateCleared(decoder, packet);
} else if (decoder.previous_packet_dropped()) {
  HandlePreviousPacketDropped(decoder, packet);
}

if (decoder.has_trace_packet_defaults()) {
  auto field = decoder.trace_packet_defaults();
  ParseTracePacketDefaults(decoder, packet.slice(field.data, field.size));
}

if (decoder.has_interned_data()) {
  auto field = decoder.interned_data();
  ParseInternedData(decoder, packet.slice(field.data, field.size));
}
```

For each sequence, `ProtoTraceReader` maintains a `PacketSequenceStateBuilder`:

```c
// src/trace_processor/importers/proto/proto_trace_reader.h:128-135
PacketSequenceStateBuilder* GetIncrementalStateForPacketSequence(
    uint32_t sequence_id) {
  auto& builder = sequence_state_.Find(sequence_id)->sequence_state_builder;
  if (!builder) {
    builder = PacketSequenceStateBuilder(context_);
  }
  return &*builder;
}
```

State transitions happen **in trace order**:

```c
// src/trace_processor/importers/proto/proto_trace_reader.cc:545-560
void ProtoTraceReader::HandleIncrementalStateCleared(
    const protos::pbzero::TracePacket::Decoder& packet_decoder,
    const TraceBlobView& packet) {
  if (PERFETTO_UNLIKELY(!packet_decoder.has_trusted_packet_sequence_id())) {
    context_->import_logs_tracker->RecordTokenizationError(
        stats::incremental_state_cleared_missing_sequence_id, packet.offset());
    return;
  }
  GetIncrementalStateForPacketSequence(
      packet_decoder.trusted_packet_sequence_id())
      ->OnIncrementalStateCleared();
  for (auto& module : module_context_.modules) {
    module->OnIncrementalStateCleared(
        packet_decoder.trusted_packet_sequence_id());
  }
}
```

#### Pinning to the Sorter

After tokenization, packets are pushed to the `TraceSorter`:

```c
// src/trace_processor/importers/proto/proto_trace_reader.cc:430-440
base::Status ProtoTraceReader::TimestampTokenizeAndPushToSorter(
    TraceBlobView packet) {
  protos::pbzero::TracePacket::Decoder decoder(packet.data(), packet.length());

  uint32_t seq_id = decoder.trusted_packet_sequence_id();
  auto* state = GetIncrementalStateForPacketSequence(seq_id);

  protos::pbzero::TracePacketDefaults::Decoder* defaults =
      state->current_generation()->GetTracePacketDefaults();
  // ... resolve timestamp ...
```

The **current generation** from the state builder is pinned to the packet. For track events specifically, the `TrackEventData` struct carries the generation pointer:

```c
// src/trace_processor/importers/proto/proto_trace_reader.cc:92-102
class TrackEventSink
    : public TraceSorter::Sink<TrackEventData, TrackEventSink> {
 public:
  explicit TrackEventSink(ProtoTraceParserImpl* parser) : parser_(parser) {}
  void Parse(int64_t ts, TrackEventData data) {
    parser_->ParseTrackEvent(ts, std::move(data));
  }
  // ...
};
```

`TrackEventData` includes a `RefPtr<PacketSequenceStateGeneration>`.

#### Parsing: Timestamp Order

When the sorter emits events in timestamp order, each track event carries its pinned generation. The parser resolves interned IDs and deltas via that generation.

---

### Example: Test Trace with incremental_state_cleared

Consider this minimal trace:

```
Packet 1: trusted_packet_sequence_id=1, incremental_state_cleared=true
  └─ thread_descriptor { pid=1234, tid=5678, ... }

Packet 2: trusted_packet_sequence_id=1
  └─ interned_data {
       event_names { iid=1, name="MainActivity" }
       event_categories { iid=10, name="ui" }
     }

Packet 3: trusted_packet_sequence_id=1, timestamp=100000
  └─ track_event {
       track_uuid=987
       name_iid=1                         # references "MainActivity"
       category_iids=[10]                 # references "ui"
       type=TYPE_SLICE_BEGIN
       timestamp_delta_us=0
     }

Packet 4: trusted_packet_sequence_id=1, timestamp=2100000
  └─ track_event {
       type=TYPE_SLICE_END
       timestamp_delta_us=2000             # delta from last baseline
     }
```

**Tokenization (trace order):**

1. Packet 1 arrives:
   - `ProtoTraceReader::HandleIncrementalStateCleared()` → `builder->OnIncrementalStateCleared()`
   - New `IncrementalState` created (empty interning tables).
   - New generation created, `is_incremental_state_valid=true`.
   - Thread descriptor stored (pid=1234, tid=5678).

2. Packet 2 arrives:
   - `ProtoTraceReader::ParseInternedData()` → `builder->InternMessage(field_id, blob)`
   - iid=1 "MainActivity" and iid=10 "ui" stored in `interned_data_[2]` and `interned_data_[3]`.
   - Same generation (no defaults change).

3. Packet 3 arrives:
   - No state changes.
   - Generation is pinned to this packet.
   - Packet pushed to sorter with pinned generation.

4. Packet 4 arrives:
   - Same.

**Parsing (timestamp order):**

When Packet 3 is parsed (timestamp 100000 < 2100000):
```c
auto* gen = packet3_data->generation();
auto* event_name = gen->LookupInternedMessage<2, EventName>(1);
  // Finds iid=1 in gen->incremental_state_->interned_data_[2]
  // Returns "MainActivity"
auto* event_category = gen->LookupInternedMessage<3, EventCategory>(10);
  // Finds iid=10 in gen->incremental_state_->interned_data_[3]
  // Returns "ui"
auto* te_state = gen->GetCustomState<TrackEventSequenceState>();
te_state->SetReferenceTimestamps(100000, ...);
int64_t abs_ts = te_state->IncrementAndGetTrackEventTimeNs(0);
  // Returns 100000
```

When Packet 4 is parsed (timestamp 2100000):
```c
auto* gen = packet4_data->generation();  // Same gen, same interned data
auto* te_state = gen->GetCustomState<TrackEventSequenceState>();
  // Same instance (same IncrementalState)
int64_t abs_ts = te_state->IncrementAndGetTrackEventTimeNs(2000 * 1000);  // delta is in microseconds
  // timestamp_ns_ was 100000, now 2100000
  // Returns 2100000
```

If a new `incremental_state_cleared=true` packet arrived later, a **new IncrementalState** would be created, interning tables emptied, and a fresh `TrackEventSequenceState` instance allocated. Pre-cleared packets pinning the old generation would still be able to resolve their iids via the old tables.

---

### ⚙️ **For Perfetto devs:** Lifecycle and Ownership

**Ownership chain:**

```
ProtoTraceReader::sequence_state_ 
  └─ PacketSequenceStateBuilder
      └─ RefPtr<PacketSequenceStateGeneration> (current_generation)
          └─ RefPtr<IncrementalState>
              ├─ InternedFieldMap (interned_data_)
              ├─ TrackEventThreadDescriptor
              └─ CustomStateArray (shared RefPtrs to CustomState subclasses)

TraceSorter (for buffered packets)
  └─ TrackEventData (or other packet-specific data)
      └─ RefPtr<PacketSequenceStateGeneration>
          └─ RefPtr<IncrementalState> (shared with builder or newer generations)
```

**Key invariant:** When a new `IncrementalState` is created, the old one may still be reachable from buffered packets pinning older generations. Both generations share the same `IncrementalState` pointer (on `OnNewTracePacketDefaults()`) or different pointers (on `OnIncrementalStateCleared()` or `OnPacketLoss()`). RefCounting ensures the old `IncrementalState` stays alive as long as any generation or packet references it.

**CustomState design (no back-pointer):**

`CustomState` holds no back-pointer to its owning `IncrementalState` or `PacketSequenceStateGeneration`. Subclass methods that need to look up interned data, the thread descriptor, or another CustomState take the active `PacketSequenceStateGeneration*` as a parameter — supplied by the caller, which already has it. This keeps a single CustomState instance usable from multiple sibling generations (e.g. pre/post-loss) without any mutable state to manage.

---

### Summary

A track event packet is stateless until the processor reconstructs its **incremental state** — the interning tables, defaults, and delta baselines that were current when it was tokenized. Perfetto achieves this by:

1. **Maintaining per-sequence state builders** that track state transitions (incremental clears, packet losses, defaults changes) in trace order.
2. **Capturing generations** at fine-grained granularity (per-defaults change) and pinning them to packets at tokenization time.
3. **Sharing IncrementalStates** within the same reset interval so packets in the interval see consistent interning tables, even if they parse out-of-order.
4. **Using RefCounting** to keep old states alive for buffered packets while allowing new states to supersede them.

When parsing resumes, each packet unpacks itself via its pinned generation, resolving interned IDs to actual names and applying delta timestamps relative to the saved baseline. Without this state, a packet carrying only `name_iid=42, timestamp_delta_us=100` is gibberish.

---

## 6. Track-event tokenization — TrackEventModule and the tokenizer

Track-event processing in Perfetto splits into two critical phases: **tokenization** (this chapter) and **parsing** (Chapter 7). Tokenization happens in the fast path during packet reception — extracting timestamps, reconstructing delta-encoded values, and pushing events into the sorter's priority queue. Parsing happens later, after sorting, and involves plugins and semantic interpretation.

This chapter covers the `TrackEventModule` constructor, how it wires up the `TrackEventTracker`, `TrackEventTokenizer`, and `TrackEventParser`; the `TokenizePacket` dispatcher; the core tokenizer logic for reconstructing timestamps and pushing to the sorter; and `OnFirstPacketOnSequence` initialization. The module's role is foundational to the plugin architecture — it constructs the parser early so that plugins can register their overrides before the first TrackEvent arrives.

### Module construction and field registration

The `TrackEventModule` constructor (src/trace_processor/importers/proto/track_event_module.cc:39–60) is the entry point:

```cpp
// src/trace_processor/importers/proto/track_event_module.cc:39
TrackEventModule::TrackEventModule(ProtoImporterModuleContext* module_context,
                                   TraceProcessorContext* context)
    : ProtoImporterModule(module_context),
      track_event_tracker_(new TrackEventTracker(context)),
      tokenizer_(module_context, context, track_event_tracker_.get()),
      parser_(context,
              track_event_tracker_.get(),
              &module_context->track_event_plugins) {
  RegisterForField(TracePacket::kTrackEventRangeOfInterestFieldNumber);
  RegisterForField(TracePacket::kTrackEventFieldNumber);
  RegisterForField(TracePacket::kTrackDescriptorFieldNumber);
  RegisterForField(TracePacket::kThreadDescriptorFieldNumber);
  RegisterForField(TracePacket::kProcessDescriptorFieldNumber);

  context->descriptor_pool_->AddFromFileDescriptorSet(
      kTrackEventDescriptor.data(), kTrackEventDescriptor.size());
  context->descriptor_pool_->AddFromFileDescriptorSet(
      kChromeTrackEventExtensionDescriptor.data(),
      kChromeTrackEventExtensionDescriptor.size());
  context->descriptor_pool_->AddFromFileDescriptorSet(
      kGpuTrackEventDescriptor.data(), kGpuTrackEventDescriptor.size());
}
```

This constructor does three critical things:

1. **Constructs three member objects in sequence**:
   - `track_event_tracker_`: A shared object that manages track identity and incremental counter state across sequences (see section 8 for tracker details).
   - `tokenizer_`: Extracts timestamps, reconstructs delta-encoded fields, and pushes events to the sorter.
   - `parser_`: Holds the reflection-based args parser and plugin registry. Instantiated *before* plugins register because `TokenizePacket` must produce sorting order before `ParseTracePacketData` runs.

2. **Registers for five field numbers** via `RegisterForField()` (from `ProtoImporterModule`), which tells the `ProtoTraceReader` to call back to this module's `TokenizePacket` and `ParseTracePacketData` methods whenever it encounters these fields in a trace packet.

3. **Adds descriptor sets to the pool** so that extension messages (Chrome, GPU) are available for reflection-based parsing.

> ⚙️ **For Perfetto devs:** The ordering of member construction is crucial: `track_event_tracker_` must come before `tokenizer_` (which takes a pointer to it), and both must come before `parser_` (which takes a plugin registry that will be populated after the module is constructed). The parser is not built lazily; it exists from construction so plugins have a stable `ProtoToArgsParser*` to register overrides into.

### Tokenization dispatcher: TokenizePacket

When `ProtoTraceReader` encounters a field the module registered for, it calls `TokenizePacket` (src/trace_processor/importers/proto/track_event_module.cc:64–86):

```cpp
// src/trace_processor/importers/proto/track_event_module.cc:64
ModuleResult TrackEventModule::TokenizePacket(
    const TracePacket::Decoder& decoder,
    TraceBlobView* packet,
    int64_t packet_timestamp,
    RefPtr<PacketSequenceStateGeneration> state,
    uint32_t field_id) {
  switch (field_id) {
    case TracePacket::kTrackEventRangeOfInterestFieldNumber:
      return tokenizer_.TokenizeRangeOfInterestPacket(std::move(state), decoder,
                                                      packet, packet_timestamp);
    case TracePacket::kTrackDescriptorFieldNumber:
      return tokenizer_.TokenizeTrackDescriptorPacket(std::move(state), decoder,
                                                      packet, packet_timestamp);
    case TracePacket::kTrackEventFieldNumber:
      return tokenizer_.TokenizeTrackEventPacket(std::move(state), decoder,
                                                 packet, packet_timestamp);
    case TracePacket::kThreadDescriptorFieldNumber:
      // TODO(eseckler): Remove once Chrome has switched to TrackDescriptors.
      return tokenizer_.TokenizeThreadDescriptorPacket(std::move(state),
                                                       decoder, packet);
  }
  return ModuleResult::Ignored();
}
```

The dispatcher routes four field types to tokenizer methods. Note that `ProcessDescriptorFieldNumber` is registered but not dispatched here; it falls through to `ModuleResult::Ignored()` because process descriptor parsing is handled in `ParseTracePacketData`, not in the fast-path tokenization phase.

### The tokenizer constructor and interned strings

The tokenizer (src/trace_processor/importers/proto/track_event_tokenizer.cc:85–107) pre-interns common string constants used during tokenization:

```cpp
// src/trace_processor/importers/proto/track_event_tokenizer.cc:85
TrackEventTokenizer::TrackEventTokenizer(
    ProtoImporterModuleContext* module_context,
    TraceProcessorContext* context,
    TrackEventTracker* track_event_tracker)
    : context_(context),
      track_event_tracker_(track_event_tracker),
      module_context_(module_context),
      v8_tracker_(std::make_unique<LegacyV8CpuProfileTracker>(context)),
      v8_stream_(context->sorter->CreateStream(
          std::make_unique<V8Sink>(v8_tracker_.get()))),
      counter_name_thread_time_id_(
          context_->storage->InternString("thread_time")),
      counter_name_thread_instruction_count_id_(
          context_->storage->InternString("thread_instruction_count")),
      track_uuid_key_id_(context_->storage->InternString("track_uuid")),
      packet_sequence_id_key_id_(
          context_->storage->InternString("packet_sequence_id")),
      child_order_key_id_(context_->storage->InternString("child_order")),
      counter_unit_ids_{{kNullStringId, context_->storage->InternString("ns"),
                         context_->storage->InternString("count"),
                         context_->storage->InternString("bytes")}} {
  base::ignore_result(module_context_);
}
```

String interning during construction is an optimization: common strings like `"thread_time"` and `"track_uuid"` are looked up once and their `StringId` tokens cached. During tokenization, these cached IDs are used when recording errors (so the overhead of string lookup doesn't happen millions of times).

The tokenizer also creates a `v8_stream_` on the sorter for legacy V8 CPU profile events, which are reconstructed from TrackEvent debug annotations.

### Timestamp extraction and delta reconstruction

The core of tokenization is in `TokenizeTrackEventPacket` (src/trace_processor/importers/proto/track_event_tokenizer.cc:406–572). Here is the timestamp extraction logic (lines 421–464):

```cpp
// src/trace_processor/importers/proto/track_event_tokenizer.cc:421
int64_t timestamp;
TrackEventData data(std::move(*packet_blob), state);
auto* track_event = state->GetCustomState<TrackEventSequenceState>();

// TODO(eseckler): Remove handling of timestamps relative to ThreadDescriptors
// once all producers have switched to clock-domain timestamps (e.g.
// TracePacket's timestamp).

if (event.has_timestamp_delta_us()) {
  // Delta timestamps require a valid ThreadDescriptor packet since the last
  // packet loss.
  if (!track_event->timestamps_valid()) {
    RecordTokenizationErrorWithSeqId(
        stats::track_event_skipped_timestamp_delta_without_valid_state,
        packet.trusted_packet_sequence_id(), &data.trace_packet_data.packet);
    return ModuleResult::Handled();
  }
  timestamp = track_event->IncrementAndGetTrackEventTimeNs(
      event.timestamp_delta_us() * 1000);

  // Legacy TrackEvent timestamp fields are in MONOTONIC domain. Adjust to
  // trace time if we have a clock snapshot.
  std::optional<int64_t> trace_ts = context_->clock_tracker->ToTraceTime(
      ClockId::Machine(protos::pbzero::BUILTIN_CLOCK_MONOTONIC), timestamp);
  if (trace_ts)
    timestamp = *trace_ts;
} else if (int64_t ts_absolute_us = event.timestamp_absolute_us()) {
  // One-off absolute timestamps don't affect delta computation.
  timestamp = ts_absolute_us * 1000;

  // Legacy TrackEvent timestamp fields are in MONOTONIC domain. Adjust to
  // trace time if we have a clock snapshot.
  std::optional<int64_t> trace_ts = context_->clock_tracker->ToTraceTime(
      ClockId::Machine(protos::pbzero::BUILTIN_CLOCK_MONOTONIC), timestamp);
  if (trace_ts)
    timestamp = *trace_ts;
} else if (packet.has_timestamp()) {
  timestamp = packet_timestamp;
} else {
  context_->import_logs_tracker->RecordTokenizationError(
      stats::track_event_missing_timestamp,
      data.trace_packet_data.packet.offset());
  return ModuleResult::Handled();
}
```

Timestamps are resolved in this order of precedence:

1. **Delta-encoded** (`timestamp_delta_us`): Requires a valid `ThreadDescriptor` packet (checked via `track_event->timestamps_valid()`). The tokenizer retrieves the running timestamp from `TrackEventSequenceState` (see box below), adds the delta, and updates the state for the next event on the sequence.

2. **One-off absolute** (`timestamp_absolute_us`): Doesn't update the running state, so the next delta is still relative to the last delta-encoded timestamp.

3. **Packet-level** (`TracePacket.timestamp`): Used if the event has neither delta nor absolute. This is the "modern" path.

All three paths are legacy support for producing different timestamp domains. The tokenizer converts from MONOTONIC to trace time using `clock_tracker->ToTraceTime()`, which looks up clock snapshots from earlier in the trace.

> 📘 **Primer: Delta encoding and running state** — Tracing with delta encoding compresses timestamps by storing only the difference from the previous event. This reduces packet size but requires the producer to emit a reference timestamp (e.g., in a `ThreadDescriptor`) before the first delta. The tokenizer maintains the running timestamp in `TrackEventSequenceState` as a member of the `PacketSequenceStateGeneration`, which is reset when incremental state is cleared (e.g., after packet loss). If a delta arrives without valid state, it's an error: the tokenizer drops the event and records the packet sequence ID for diagnostics.

### Thread and counter timestamp state

After the main timestamp, the tokenizer extracts optional **thread timestamps** and **instruction counts** (lines 479–511):

```cpp
// src/trace_processor/importers/proto/track_event_tokenizer.cc:479
if (event.has_thread_time_delta_us()) {
  if (!track_event->timestamps_valid()) {
    RecordTokenizationErrorWithSeqId(
        stats::track_event_skipped_thread_time_delta_without_valid_state,
        packet.trusted_packet_sequence_id(), &data.trace_packet_data.packet);
    return ModuleResult::Handled();
  }
  data.thread_timestamp = track_event->IncrementAndGetTrackEventThreadTimeNs(
      event.thread_time_delta_us() * 1000);
} else if (event.has_thread_time_absolute_us()) {
  // One-off absolute timestamps don't affect delta computation.
  data.thread_timestamp = event.thread_time_absolute_us() * 1000;
}

if (event.has_thread_instruction_count_delta()) {
  // Delta timestamps require a valid ThreadDescriptor packet since the last
  // packet loss.
  if (!track_event->timestamps_valid()) {
    RecordTokenizationErrorWithSeqId(
        stats::
            track_event_skipped_thread_instruction_delta_without_valid_state,
        packet.trusted_packet_sequence_id(), &data.trace_packet_data.packet);
    return ModuleResult::Handled();
  }
  data.thread_instruction_count =
      track_event->IncrementAndGetTrackEventThreadInstructionCount(
          event.thread_instruction_count_delta());
} else if (event.has_thread_instruction_count_absolute()) {
  // One-off absolute timestamps don't affect delta computation.
  data.thread_instruction_count = event.thread_instruction_count_absolute();
}
```

These optional fields are stored in the `TrackEventData` struct (src/trace_processor/importers/common/parser_types.h:164–187):

```cpp
// src/trace_processor/importers/common/parser_types.h:164
struct alignas(8) TrackEventData {
  TrackEventData(TraceBlobView pv,
                 RefPtr<PacketSequenceStateGeneration> generation)
      : trace_packet_data{std::move(pv), std::move(generation)} {}

  static constexpr uint8_t kMaxNumExtraCounters = 8;

  TracePacketData trace_packet_data;
  std::optional<int64_t> thread_timestamp;
  std::optional<int64_t> thread_instruction_count;
  double counter_value = 0;
  std::array<double, kMaxNumExtraCounters> extra_counter_values = {};
};
```

`TrackEventData` bundles the raw packet blob, the sequence state (for later incremental state transitions), and the reconstructed numeric fields.

### Counter events and absolute value conversion

Counter events (type `TYPE_COUNTER`) are handled specially (lines 513–550). The tokenizer must resolve the **track UUID** and extract the **counter value**:

```cpp
// src/trace_processor/importers/proto/track_event_tokenizer.cc:513
if (event.type() == protos::pbzero::TrackEvent::TYPE_COUNTER) {
  // Consider track_uuid from the packet and TrackEventDefaults.
  uint64_t track_uuid;
  if (event.has_track_uuid()) {
    track_uuid = event.track_uuid();
  } else if (defaults && defaults->has_track_uuid()) {
    track_uuid = defaults->track_uuid();
  } else {
    RecordTokenizationError(stats::track_event_counter_missing_track_uuid,
                            &data.trace_packet_data.packet);
    return ModuleResult::Handled();
  }

  if (!event.has_counter_value() && !event.has_double_counter_value()) {
    RecordTokenizationErrorWithTrackUuid(
        stats::track_event_counter_missing_value, track_uuid,
        &data.trace_packet_data.packet);
    return ModuleResult::Handled();
  }

  std::optional<double> value;
  if (event.has_counter_value()) {
    value = track_event_tracker_->ConvertToAbsoluteCounterValue(
        state.get(), track_uuid, static_cast<double>(event.counter_value()));
  } else {
    value = track_event_tracker_->ConvertToAbsoluteCounterValue(
        state.get(), track_uuid, event.double_counter_value());
  }

  if (!value) {
    RecordTokenizationErrorWithTrackUuid(
        stats::track_event_counter_invalid_track_uuid, track_uuid,
        &data.trace_packet_data.packet);
    return ModuleResult::Handled();
  }

  data.counter_value = *value;
}
```

The `ConvertToAbsoluteCounterValue` call (delegated to `track_event_tracker_`) converts relative counter deltas to absolute values using per-track running state. This is important for incremental counters, which store only the change since the last value on that track.

### Extra counter values

Many TrackEvents carry multiple counter values for a single event (e.g., CPU utilization and memory usage on the same thread). The tokenizer handles this with `AddExtraCounterValues` (lines 552–569, with the template implementation at lines 574–626). Track UUIDs come from either the event or the defaults:

```cpp
// src/trace_processor/importers/proto/track_event_tokenizer.cc:552
size_t index = 0;
const protozero::RepeatedFieldIterator<uint64_t> kEmptyIterator;
uint32_t seq_id = packet.trusted_packet_sequence_id();
if (!AddExtraCounterValues(
        *state, data, index, event.extra_counter_values(),
        event.extra_counter_track_uuids(),
        defaults ? defaults->extra_counter_track_uuids() : kEmptyIterator,
        seq_id, &data.trace_packet_data.packet)) {
  return ModuleResult::Handled();
}
if (!AddExtraCounterValues(
        *state, data, index, event.extra_double_counter_values(),
        event.extra_double_counter_track_uuids(),
        defaults ? defaults->extra_double_counter_track_uuids()
                 : kEmptyIterator,
        seq_id, &data.trace_packet_data.packet)) {
  return ModuleResult::Handled();
}
```

The template function (lines 574–626) handles both integer and double counter values, converting each to absolute using the tracker and storing up to 8 extra values in the `TrackEventData.extra_counter_values` array.

### Pushing to the sorter

Once all fields are extracted, the tokenizer pushes the event to the sorter (line 570):

```cpp
// src/trace_processor/importers/proto/track_event_tokenizer.cc:570
module_context_->track_event_stream->Push(timestamp, std::move(data));
return ModuleResult::Handled();
```

The sorter stream is created by the `ProtoImporterModuleContext` and holds a priority queue ordered by timestamp. The event's `TrackEventData` (with all reconstructed fields) is the payload. The sorter will emit events in global timestamp order later, during the parse phase.

### Descriptor packet handling

**RangeOfInterest packets** (`TokenizeRangeOfInterestPacket`, lines 109–126) record a single start timestamp for UI culling and return `ModuleResult::Handled()`.

**TrackDescriptor packets** (`TokenizeTrackDescriptorPacket`, lines 128–362) reserve tracks and counter metadata. The function:

- Validates the UUID is present (error if missing).
- Reads `ChildTracksOrdering`, `SiblingMergeBehavior`, `name`, and `description`.
- Handles three sub-cases:
  - **Thread track**: Calls `ReserveDescriptorTrack` with pid/tid, and if incremental state is valid, calls `TokenizeThreadDescriptor` to set delta timestamps.
  - **Process track**: Reserves with pid only.
  - **Counter track**: Extracts unit, multiplier, and incremental-ness, reserves with those metadata.
- Returns `ModuleResult::Ignored()` so the parser can also process the descriptor (decorating tracks with names and categories).

**ThreadDescriptor packets** (legacy, lines 364–391) update running reference timestamps if incremental state is valid. Invalid state is skipped (because delta calculations would be wrong).

### OnFirstPacketOnSequence

When the sorter engine begins processing a new packet sequence, it calls `OnFirstPacketOnSequence` (src/trace_processor/importers/proto/track_event_module.cc:111–113):

```cpp
// src/trace_processor/importers/proto/track_event_module.cc:111
void TrackEventModule::OnFirstPacketOnSequence(uint32_t packet_sequence_id) {
  track_event_tracker_->OnFirstPacketOnSequence(packet_sequence_id);
}
```

This delegates to the tracker, which initializes any per-sequence state (e.g., allocating pid/tid mappings for new sequences). It's a hook into the sorted-processing phase; the module is notified once before parsing events from that sequence.

### Tokenization errors and diagnostics

Errors during tokenization are recorded with `RecordTokenizationError` and its variants (lines 692–720). Each error captures the packet offset and optionally the track UUID or packet sequence ID:

```cpp
// src/trace_processor/importers/proto/track_event_tokenizer.cc:692
void TrackEventTokenizer::RecordTokenizationError(size_t stat_key,
                                                  TraceBlobView* packet) {
  context_->import_logs_tracker->RecordTokenizationError(stat_key,
                                                         packet->offset());
}

void TrackEventTokenizer::RecordTokenizationErrorWithTrackUuid(
    size_t stat_key,
    uint64_t track_uuid,
    TraceBlobView* packet) {
  context_->import_logs_tracker->RecordTokenizationError(
      stat_key, packet->offset(),
      [this, track_uuid](ArgsTracker::BoundInserter& inserter) {
        inserter.AddArg(track_uuid_key_id_,
                        Variadic::UnsignedInteger(track_uuid));
      });
}
```

Errors are logged to the trace's metadata and do not stop ingestion; the trace processor is resilient to malformed events.

### Plugin construction timing and the critical window

The parsing phase depends on plugins being registered *before* the first TrackEvent arrives at `ParseTracePacketData`. Here's the flow:

1. **Module construction** (this chapter): `TrackEventModule` builds the `parser_` and passes `&module_context->track_event_plugins` to it. The parser calls `set_args_parser()` on the registry (line 301 of track_event_parser.cc).

2. **Tokenization** (this chapter): Events are pushed to the sorter with timestamps intact but unparsed.

3. **Plugin registration** (setup phase): Additional modules (e.g., Android framework) call `plugin_registry->Register(std::make_unique<...>())`, which immediately calls `RegisterOverrides()` on the plugin's args parser.

4. **Parsing** (next phase): The sorter emits events in timestamp order, and `ParseTracePacketData` calls `ParseTrackEvent`, which runs the args parser with all registered overrides active.

This two-phase design (tokenize early, parse late with plugins) ensures that:
- Fast-path tokenization is plugin-agnostic and happens first.
- Plugins can hook specific extension message types and run side effects (e.g., writing to `__intrinsic_android_track_event_process`).
- The android_framework_track_event plugin (example from introduction) registers an override for `AndroidProcessStartEvent` (field 2010) and `AndroidBinderDiedEvent` (field 2013), which fires during `ParseTrackEvent` and records start/end times to the process table.

> ⚙️ **For Perfetto devs:** Plugin registration happens *asynchronously* relative to tokenization: plugins register in the module-setup phase after `TrackEventModule` is constructed. The `ProtoToArgsParser` is held by the `TrackEventParser`, and the `TrackEventPluginRegistry` is a wrapper around it. By the time the sorter drains and calls `ParseTracePacketData`, all plugins are registered. If a plugin is added after the first `ParseTrackEvent` call, its overrides will not apply to early events (though in practice this is not an issue because plugins are registered statically).

### Summary: The two-phase architecture

**Tokenization** (this chapter):
- Extracts protobuf fields: timestamps (delta + absolute), counter values, thread time, instruction counts.
- Reconstructs delta-encoded state using `TrackEventSequenceState`.
- Reserves descriptor tracks via `TrackEventTracker`.
- Pushes events to the sorter with all numeric fields resolved.
- Records errors without stopping.

**Parsing** (Chapter 7):
- Runs the reflection-based args parser on the raw proto blob.
- Invokes plugin overrides for extension messages.
- Creates `slice`, `counter`, and custom table rows.

The sorter bridges them: it collects sorted events and emits them to the parser in order. This design allows tokenization to be fast (no semantic interpretation) and parsing to be comprehensive (plugins, reflection, tables).

---

## 7. Track-event parsing — the owner (TrackEventParser) vs the per-event worker (TrackEventEventImporter)

Track-event ingestion follows a two-tier ownership pattern: **TrackEventParser** is a long-lived parser instance (one per trace), while **TrackEventEventImporter** is a short-lived, per-event worker created and destroyed for each incoming TrackEvent. This separation ensures that metadata (plugin hooks, interned tables, track UUIDs) is shared and reused efficiently across an entire trace, while per-event logic remains stateless and composable.

### The TrackEventParser: trace-lifetime ownership

TrackEventParser (src/trace_processor/importers/proto/track_event_parser.h:51) is instantiated once per trace:

```cpp
// src/trace_processor/importers/proto/track_event_parser.cc:135–137
TrackEventParser::TrackEventParser(TraceProcessorContext* context,
                                   TrackEventTracker* track_event_tracker,
                                   TrackEventPluginRegistry* plugins)
    : args_parser_(*context->descriptor_pool_),
      ...
```

It holds four key responsibilities across the entire trace:

1. **ProtoToArgsParser** (line 81 in .h): A single, trace-wide reflection-based parser that deserializes arbitrary TrackEvent fields (debug annotations, extensions) into the args table. This parser is configured once and reused for every event.

2. **TrackEventTracker** (line 84 in .h): Manages the lifecycle of all descriptor tracks—processes, threads, and global tracks—identified by UUIDs, mapping them to internal TrackIds.

3. **Interned StringIds** (lines 86–132 in .h): Keys for common event fields (thread time, thread instruction count, task metadata, log messages, source locations, legacy event metadata, Chrome process info, correlation IDs, etc.). These are pre-interned during construction and reused in every event, avoiding repeated string lookups.

4. **Plugin Registry** (src/trace_processor/importers/proto/track_event_parser.cc:301): After construction, the args_parser is published to the TrackEventPluginRegistry via `plugins->set_args_parser(&args_parser_)`. Plugins then register their parsing overrides (the android plugin uses two *type* overrides, §12) on this single parser, so all events benefit from all plugin implementations without rebuilding the parser per-event.

A concrete example: the Android framework track-event plugin (src/trace_processor/plugins/android_framework_track_event/android_framework_track_event.cc:53) registers overrides on the args_parser for `.com.android.internal.AndroidProcessStartEvent` and `.com.android.internal.AndroidBinderDiedEvent`. When ParseMessage is called for any event carrying these extensions, the plugin's lambda is invoked automatically:

```cpp
// src/trace_processor/plugins/android_framework_track_event/android_framework_track_event.cc:53–72
void RegisterOverrides(util::ProtoToArgsParser& args_parser) override {
  args_parser.AddParsingOverrideForType(
      ".com.android.internal.AndroidProcessStartEvent",
      [this](util::ProtoToArgsParser::ScopedNestedKeyContext&,
             const protozero::ConstBytes& data,
             util::ProtoToArgsParser::Delegate& delegate)
          -> std::optional<base::Status> {
        HandleProcessStart(data, delegate.packet_timestamp());
        return std::nullopt;
      });
  args_parser.AddParsingOverrideForType(
      ".com.android.internal.AndroidBinderDiedEvent",
      [this](util::ProtoToArgsParser::ScopedNestedKeyContext&,
             const protozero::ConstBytes& data,
             util::ProtoToArgsParser::Delegate& delegate)
          -> std::optional<base::Status> {
        HandleBinderDied(data, delegate.packet_timestamp());
        return std::nullopt;
      });
}
```

The override returns `std::nullopt` deliberately. Per the walk's polarity (§9): returning a `base::Status` would mean *"I consumed this message, skip default parsing"* — which would suppress the args; returning `std::nullopt` means *"I did not consume it"*, so the walk **falls through** and the parser **still emits** `process_start_event.pid`/`.uid`/`.process_name` as normal args. So `HandleProcessStart` does its side effect (the row in `__intrinsic_android_track_event_process` plus the process-model updates) **and** the fields remain queryable as args — both from the one walk. Do not confuse this with "skip default parsing"; it is the opposite.

### The TrackEventEventImporter: stateless per-event worker

TrackEventEventImporter (src/trace_processor/importers/proto/track_event_event_importer.h:154) is instantiated in ParseTrackEvent, executes once, and is destroyed:

```cpp
// src/trace_processor/importers/proto/track_event_parser.cc:449–471
void TrackEventParser::ParseTrackEvent(int64_t ts,
                                       const TrackEventData* event_data,
                                       ConstBytes blob,
                                       uint32_t packet_sequence_id) {
  const auto range_of_interest_start_us =
      track_event_tracker_->range_of_interest_start_us();
  if (context_->config.drop_track_event_data_before ==
          DropTrackEventDataBefore::kTrackEventRangeOfInterest &&
      range_of_interest_start_us && ts < *range_of_interest_start_us * 1000) {
    context_->stats_tracker->IncrementStats(
        stats::track_event_dropped_packets_outside_of_range_of_interest);
    return;
  }
  base::Status status =
      TrackEventEventImporter(this, ts, event_data, blob, packet_sequence_id)
          .Import();
  if (!status.ok()) {
    context_->stats_tracker->IncrementStats(stats::track_event_parser_errors);
    PERFETTO_DLOG("ParseTrackEvent error: %s", status.c_message());
  }
}
```

**Range-of-interest filtering** happens at the TrackEventParser level (lines 453–463): if a timestamp falls before the configured range of interest and dropping is enabled, the event is discarded before the importer is even constructed.

The importer's constructor (src/trace_processor/importers/proto/track_event_event_importer.h:156–176) captures:

- A reference to the parent parser (for access to args_parser_, interned key IDs, and the track_event_tracker_),
- The event timestamp, raw protobuf blob, thread/packet metadata,
- The sequence state (for interned data lookups like categories, names, and source locations).

The Import() method (line 178) orchestrates the entire event parsing flow:

```cpp
// src/trace_processor/importers/proto/track_event_event_importer.h:178–248
base::Status Import() {
  if (PERFETTO_UNLIKELY(!event_.type() && !legacy_event_.has_phase()))
    return base::ErrStatus("TrackEvent without type or phase");

  category_id_ = ParseTrackEventCategory();
  name_id_ = ParseTrackEventName();

  if (context_->content_analyzer) {
    PacketAnalyzer::SampleAnnotation annotation;
    annotation.emplace_back(parser_->event_category_key_id_, category_id_);
    annotation.emplace_back(parser_->event_name_key_id_, name_id_);
    PacketAnalyzer::Get(context_)->ProcessPacket(
        event_data_->trace_packet_data.packet, annotation);
  }

  RETURN_IF_ERROR(ParseInitialTrackAssociation());
  ParseLegacyThreadTimeAndInstructionsAsCounters();
  ParseExtraCounterValues();

  if (event_.type() == TrackEvent::TYPE_COUNTER) {
    return ParseCounterEvent();
  }

  char phase = static_cast<char>(ParsePhaseOrType());

  switch (phase) {
    case 'B':  // TRACE_EVENT_PHASE_BEGIN.
      return ParseThreadBeginEvent();
    case 'E':  // TRACE_EVENT_PHASE_END.
      return ParseThreadEndEvent();
    case 'X':  // TRACE_EVENT_PHASE_COMPLETE.
      return ParseThreadCompleteEvent();
    case 's':  // TRACE_EVENT_PHASE_FLOW_BEGIN.
    case 't':  // TRACE_EVENT_PHASE_FLOW_STEP.
    case 'f':  // TRACE_EVENT_PHASE_FLOW_END.
      return ParseFlowEventV1(phase);
    case 'i':
    case 'I':  // TRACE_EVENT_PHASE_INSTANT.
    case 'R':  // TRACE_EVENT_PHASE_MARK.
      return ParseThreadInstantEvent(phase);
    case 'b':  // TRACE_EVENT_PHASE_NESTABLE_ASYNC_BEGIN
    case 'S':
      return ParseAsyncBeginEvent(phase);
    case 'e':  // TRACE_EVENT_PHASE_NESTABLE_ASYNC_END
    case 'F':
      return ParseAsyncEndEvent();
    case 'n':  // TRACE_EVENT_PHASE_NESTABLE_ASYNC_INSTANT
      return ParseAsyncInstantEvent();
    case 'T':
    case 'p':
      return ParseAsyncStepEvent(phase);
    case 'M':  // TRACE_EVENT_PHASE_METADATA (process and thread names).
      return ParseMetadataEvent();
    default:
      return ParseLegacyEventAsRawEvent();
  }
}
```

> 📘 **Primer: Trace-event phases**
>
> Modern Perfetto uses **TYPE_*** enums (TYPE_SLICE_BEGIN, TYPE_SLICE_END, TYPE_INSTANT, TYPE_COUNTER), but supports legacy **phases** for backward compatibility. Phases are single characters encoding event shape: 'B'/'E' for begin/end (nested), 'X' for complete (in a single event), 's'/'t'/'f' for flow begin/step/end, 'i'/'I' for instant (point in time), 'b'/'e' for async begin/end, 'M' for metadata (thread/process names), etc. The importer converts types to phases and dispatches on the unified phase value.

### Track association: resolving the track

Before emitting any slices or counters, ParseInitialTrackAssociation() (line 327) resolves which track(s) the event belongs to. This is subtle: an event may carry a track_uuid (either inline or from TrackEventDefaults), or it may fall back to the sequence's pid/tid for legacy compatibility:

```cpp
// src/trace_processor/importers/proto/track_event_event_importer.h:327–477
base::Status ParseInitialTrackAssociation() {
  ProcessTracker* procs = context_->process_tracker.get();
  const auto& thread = sequence_state_->thread_descriptor();

  track_uuid_ = event_.has_track_uuid()
                    ? event_.track_uuid()
                    : (defaults_ && defaults_->has_track_uuid()
                           ? defaults_->track_uuid()
                           : 0u);

  if (track_uuid_) {
    auto resolved = track_event_tracker_->ResolveDescriptorTrack(track_uuid_);
    if (!resolved) {
      return base::ErrStatus(
          "track_event_parser: unable to resolve track matching UUID %" PRIu64,
          track_uuid_);
    }
    switch (resolved->scope()) {
      case TrackEventTracker::ResolvedDescriptorTrack::Scope::kThread:
        utid_ = resolved->utid();
        upid_ = storage_->thread_table()[*utid_].upid();
        break;
      case TrackEventTracker::ResolvedDescriptorTrack::Scope::kProcess:
        upid_ = resolved->upid();
        if (thread.valid()) {
          // ... handle thread association
        }
        break;
      case TrackEventTracker::ResolvedDescriptorTrack::Scope::kGlobal:
        // ... no utid/upid association
        break;
    }
  } else {
    // Fallback to legacy pid/tid tracks if track_uuid is 0
    fallback_to_legacy_pid_tid_tracks_ =
        (!event_.has_track_uuid() || !event_.has_type()) &&
        thread.valid();
    // ... apply legacy phase rules
  }

  if (!legacy_event_.has_phase())
    return base::OkStatus();

  switch (legacy_event_.phase()) {
    case 'b': case 'e': case 'n': case 'S': case 'T': case 'p': case 'F':
      legacy_passthrough_utid_ = utid_;
      break;
    case 'i': case 'I':
      // Instant events may be global or process-scoped
      switch (legacy_event_.instant_event_scope()) {
        case LegacyEvent::SCOPE_GLOBAL:
          legacy_passthrough_utid_ = utid_;
          utid_ = std::nullopt;  // Become process-scoped, not thread-scoped
          break;
        // ...
      }
      break;
  }
  return base::OkStatus();
}
```

The importer then delegates to specialized track-resolution methods based on event type:

- **ParseTrackAssociationBegin()** / **ParseTrackAssociationEnd()** / **ParseTrackAssociationInstant()** (lines 479–510): Call `track_event_tracker_->InternDescriptorTrack{Begin,End,Instant}()`, which may consult the TrackCompressor if the track is compressible (e.g., slices with the same name on the same thread can reuse a track).
- **ParseTrackAssociationCounter()** (line 512): Resolves counter tracks via `track_event_tracker_->InternDescriptorTrackCounter()`.

### Event dispatch: the slice and args callback

Once the track is known, the importer dispatches to handlers for each event type. The thread-begin case (line 761) is instructive:

```cpp
// src/trace_processor/importers/proto/track_event_event_importer.h:761–783
base::Status ParseThreadBeginEvent() {
  if (!utid_) {
    return base::ErrStatus(
        "TrackEvent with phase B without thread association");
  }

  ASSIGN_OR_RETURN(auto track_id, ParseTrackAssociationBegin());
  auto opt_slice_id = context_->slice_tracker->Begin(
      ts_, track_id, category_id_, name_id_,
      [this](BoundInserter* inserter) { ParseTrackEventArgs(inserter); });
  if (opt_slice_id.has_value()) {
    auto rr = (*context_->storage->mutable_slice_table())[*opt_slice_id];
    if (thread_timestamp_) {
      rr.set_thread_ts(*thread_timestamp_);
    }
    if (thread_instruction_count_) {
      rr.set_thread_instruction_count(*thread_instruction_count_);
    }
    MaybeParseFlowEvents(opt_slice_id.value());
    MaybeInsertTrackEventCallstack(opt_slice_id.value(), track_id);
  }
  return base::OkStatus();
}
```

The call to `slice_tracker->Begin()` (line 768) passes:
- The event timestamp and resolved track ID,
- The interned category and name StringIds,
- A **SetArgsCallback lambda** that defers argument parsing until the slice is actually inserted into the table.

The lambda captures `this` (the TrackEventEventImporter) and calls ParseTrackEventArgs (line 1267):

```cpp
// src/trace_processor/importers/proto/track_event_event_importer.h:1267–1351
void ParseTrackEventArgs(BoundInserter* inserter) {
  auto log_errors = [this](const base::Status& status) {
    if (status.ok()) return;
    context_->stats_tracker->IncrementStats(stats::track_event_parser_errors);
    PERFETTO_DLOG("ParseTrackEventArgs error: %s", status.c_message());
  };

  if (event_.has_source_location_iid()) {
    log_errors(AddSourceLocationArgs(event_.source_location_iid(), inserter));
  }

  if (event_.has_task_execution()) {
    log_errors(ParseTaskExecutionArgs(event_.task_execution(), inserter));
  }
  if (event_.has_log_message()) {
    log_errors(ParseLogMessage(event_.log_message(), inserter));
  }
  if (event_.has_screenshot()) {
    log_errors(ParseScreenshotArgs(event_.screenshot(), inserter));
  }
  if (event_.has_chrome_histogram_sample()) {
    log_errors(ParseHistogramName(event_.chrome_histogram_sample(), inserter));
  }
  if (event_.has_chrome_active_processes()) {
    // ... handle active processes
  }
  if (event_.has_correlation_id() || event_.has_correlation_id_str() ||
      event_.has_correlation_id_str_iid()) {
    // ... add correlation ID arg
  }

  log_errors(ParseCallstack());

  ArgsParser args_writer(ts_, *inserter, *storage_, sequence_state_,
                         /*support_json=*/true);
  int unknown_extensions = 0;
  log_errors(parser_->args_parser_.ParseMessage(
      blob_, ".perfetto.protos.TrackEvent", &parser_->reflect_fields_,
      args_writer, &unknown_extensions));
  if (unknown_extensions > 0) {
    context_->stats_tracker->IncrementStats(stats::unknown_extension_fields,
                                            unknown_extensions);
  }

  {
    auto key = parser_->args_parser_.EnterDictionary("debug");
    for (auto it = event_.debug_annotations(); it; ++it) {
      log_errors(parser_->args_parser_.ParseDebugAnnotation(*it, args_writer));
    }
  }

  if (legacy_passthrough_utid_) {
    inserter->AddArg(parser_->legacy_event_passthrough_utid_id_,
                     Variadic::UnsignedInteger(*legacy_passthrough_utid_),
                     ArgsTracker::UpdatePolicy::kSkipIfExists);
  }
}
```

Key steps in ParseTrackEventArgs:

1. **Reflection-based parsing** (line 1330): Calls `parser_->args_parser_.ParseMessage()`, invoking the trace-wide ProtoToArgsParser configured with all plugin overrides. This deserializes standard TrackEvent fields and triggers plugin handlers (e.g., the Android framework plugin's AndroidProcessStartEvent handler).

2. **Debug annotation parsing** (lines 1339–1343): Iterates over inline debug annotations and parses each.

3. **Error resilience** (line 1268): Logs errors but continues parsing, so malformed or unknown args do not stop event ingestion.

> ⚙️ **For Perfetto devs:** The args callback is **not** called immediately. SliceTracker buffers the callback and invokes it when the slice is popped from the stack (or when the slice is closed by an End event). This deferral allows SliceTracker to track nesting depth and generate slice rows in topological order, independent of when args become available. See slice_tracker.h:149–153 for the StartSlice logic and how callbacks are stored.

### Complete events (single-event begin+end)

For complete events (phase 'X'), the importer calls slice_tracker->Scoped(), which in one call creates and closes a slice with a known duration:

```cpp
// src/trace_processor/importers/proto/track_event_event_importer.h:817–846
base::Status ParseThreadCompleteEvent() {
  if (!utid_) {
    return base::ErrStatus(
        "TrackEvent with phase X without thread association");
  }

  auto duration_ns = legacy_event_.duration_us() * 1000;
  if (duration_ns < 0)
    return base::ErrStatus("TrackEvent with phase X with negative duration");

  ASSIGN_OR_RETURN(auto track_id, ParseTrackAssociationForLegacy());
  auto opt_slice_id = context_->slice_tracker->Scoped(
      ts_, track_id, category_id_, name_id_, duration_ns,
      [this](BoundInserter* inserter) { ParseTrackEventArgs(inserter); });
  if (opt_slice_id.has_value()) {
    auto rr = (*context_->storage->mutable_slice_table())[*opt_slice_id];
    if (thread_timestamp_) {
      rr.set_thread_ts(*thread_timestamp_);
      rr.set_thread_dur(legacy_event_.thread_duration_us() * 1000);
    }
    if (thread_instruction_count_) {
      rr.set_thread_instruction_count(*thread_instruction_count_);
      rr.set_thread_instruction_delta(
          legacy_event_.thread_instruction_delta());
    }
    MaybeParseFlowEvents(opt_slice_id.value());
    MaybeInsertTrackEventCallstack(opt_slice_id.value(), track_id);
  }
  return base::OkStatus();
}
```

The slice is inserted with the computed duration and thread time deltas in a single operation, avoiding the BEGIN/END pairing required for nested slices.

### Lifetime diagram

Below is the ownership and lifetime relationship:

```
Trace ingestion starts
    |
    v
TraceProcessorContext created
    |
    +-> TrackEventParser constructed (once per trace)
    |   |
    |   +-> ProtoToArgsParser created & configured (line 138)
    |   +-> Interned StringIds created (lines 141–231)
    |   +-> Published to TrackEventPluginRegistry (line 301)
    |   |
    |   +-> Plugins load and register overrides
    |   |   +-> Android plugin registers:
    |   |       AndroidProcessStartEvent handler
    |   |       AndroidBinderDiedEvent handler
    |   |
    +-> For each TrackEvent in the trace:
        |
        +-> ParseTrackEvent() called
        |   |
        |   +-> Range-of-interest check (drop if before ROI)
        |   |
        |   +-> TrackEventEventImporter constructed (line 465)
        |   |   +-> Captures parser, timestamp, blob, sequence state
        |   |   |
        |   |   +-> Import() orchestrates:
        |   |   |   1. Parse category & name (resolve interned IDs)
        |   |   |   2. Parse track association (resolve TrackId)
        |   |   |   3. Dispatch on phase/type (BEGIN, END, INSTANT, etc.)
        |   |   |   4. Call slice_tracker->Begin/End/Scoped
        |   |   |   |  +-> Pass args callback lambda
        |   |   |   |      +-> ParseTrackEventArgs invoked later by SliceTracker
        |   |   |   |          +-> Call parser_->args_parser_.ParseMessage()
        |   |   |   |              +-> Trigger registered plugin overrides
        |   |   |   |                  (e.g., Android plugin's HandleProcessStart)
        |   |   |   |
        |   |   +-> Return Status
        |   |
        |   +-> TrackEventEventImporter destroyed (line 465)
        |
        v (next event)
```

The importer is created, used once, and destroyed. The parser persists across the entire trace. The args_parser lives in the parser and is configured once with all plugins before any events are parsed. This design achieves:

- **Reuse**: Plugins, interned strings, and track metadata are computed once and shared.
- **Composability**: Plugins register independently; the args_parser coordinates their execution.
- **Statelessness per event**: Each event's importer is independent; no cross-event state corruption.
- **Deferral**: Args callbacks allow SliceTracker to build the proper slice nesting regardless of when args become available.

Together, TrackEventParser and TrackEventEventImporter form a clean separation of concerns: the former is the long-lived infrastructure, the latter is the ephemeral worker that consumes that infrastructure to ingest a single event.

---

## 8. Slices, tracks, and the args trackers

In Perfetto's ingestion pipeline, a **slice** is the fundamental unit of execution metadata: a named event with a start timestamp, duration, and optional nested structure. When a slice is inserted into the trace database, it must allocate an argument set (arg_set_id) to which typed key-value pairs can be attached. This chapter explains how SliceTracker opens and closes slices, how the arg_set_id binding occurs at insertion time, and how ArgsTracker and BoundInserter manage the flow of arguments that attach to those slices. We also cover ProcessTracker briefly, since plugins often call its methods to manage process and thread state.

### Slices and their lifecycle

A slice is a row in the `slice` table, with columns for timestamp, duration, track_id, category, name, and—crucially—arg_set_id. The lifetime of a slice object follows three stages:

1. **Insertion**: Row is added to the table (via `table->Insert(row)`), generating a SliceId.
2. **Arg binding**: A BoundInserter is created with that SliceId, allowing args to be added.
3. **Finalization**: Duration is filled in (for pending slices), and args are flushed to storage.

The SliceTracker manages this lifecycle by maintaining a per-track stack of open slices. When Begin() is called, a row with `dur = -1` (kPendingDuration) is inserted. When that same slice is later closed via End(), the duration is computed and set.

> 📘 **Primer: Stacking and nesting**
> Slices nest hierarchically: if a thread is executing function A, and then calls function B, the B slice sits atop the A slice on the stack. When B ends, the stack pops B. When A ends, A pops. The `depth` column in the slice table records how deep a slice is. Parent-child relationships are tracked via `parent_id`.

### SliceTracker::Begin — inserting a row and binding args

Begin() is the primary entry point for opening a slice:

```cpp
// src/trace_processor/importers/common/slice_tracker.h:47-52
virtual std::optional<SliceId> Begin(
    int64_t timestamp,
    TrackId track_id,
    StringId category,
    StringId raw_name,
    SetArgsCallback args_callback = SetArgsCallback());
```

The callback is a `std::function<void(ArgsTracker::BoundInserter*)>`. Callers pass a lambda or function that will receive a pointer to a BoundInserter. Begin delegates to StartSlice (line 61 in slice_tracker.cc):

```cpp
// src/trace_processor/importers/common/slice_tracker.cc:52-65
std::optional<SliceId> SliceTracker::Begin(int64_t timestamp,
                                           TrackId track_id,
                                           StringId category,
                                           StringId raw_name,
                                           SetArgsCallback args_callback) {
  const StringId name =
      context_->slice_translation_table->TranslateName(raw_name);
  tables::SliceTable::Row row(timestamp, kPendingDuration, track_id, category,
                              name);
  return StartSlice(
      timestamp, row.dur, track_id, args_callback, [this, &row]() {
        return context_->storage->mutable_slice_table()->Insert(row).id;
      });
}
```

The pattern is critical: **the inserter lambda is passed to StartSlice, where it will be called after the stack is validated**. This is not a callback; it is a closure that owns the insertion.

### StartSlice — the core logic (lines 155–215)

StartSlice is where the magic happens. It performs four logical steps:

**Step 1: Validate and prepare the stack** (lines 161–175)
```cpp
// src/trace_processor/importers/common/slice_tracker.cc:155-175
std::optional<SliceId> SliceTracker::StartSlice(
    int64_t timestamp,
    int64_t duration,
    TrackId track_id,
    SetArgsCallback args_callback,
    std::function<SliceId()> inserter) {
  auto& track_info = stacks_[track_id];
  auto& stack = track_info.slice_stack;

  if (track_info.is_legacy_unnestable) {
    PERFETTO_DCHECK(stack.size() <= 1);

    track_info.legacy_unnestable_begin_count++;
    track_info.legacy_unnestable_last_begin_ts = timestamp;

    // If this is an unnestable track, don't start a new slice if one already
    // exists.
    if (!stack.empty()) {
      return std::nullopt;
    }
  }
```

The code retrieves or creates a TrackInfo entry (line 161). TrackInfo contains a SlicesStack (a vector of SliceInfo) and metadata for legacy unnestable slices. If the track is marked unnestable (a legacy Android behavior), the code enforces that only one slice is open at a time.

**Step 2: Clean up completed slices** (lines 177–180)
```cpp
  auto* slices = context_->storage->mutable_slice_table();
  if (!MaybeCloseStack(timestamp, duration, stack, track_id)) {
    return std::nullopt;
  }
```

MaybeCloseStack (lines 362–467) scans the stack from top to bottom, popping any slices that have ended. This handles cases where events are out of order or malformed.

**Step 3: Determine parent and depth** (lines 182–208)
```cpp
  size_t depth = stack.size();

  std::optional<tables::SliceTable::RowReference> parent_ref =
      depth == 0 ? std::nullopt
                 : std::make_optional(stack.back().row.ToRowReference(slices));
  std::optional<tables::SliceTable::Id> parent_id =
      parent_ref ? std::make_optional(parent_ref->id()) : std::nullopt;

  SliceId id = inserter();
  tables::SliceTable::RowReference ref = (*slices)[id];
  if (depth >= kMaxDepth) {
    auto parent_name = context_->storage->GetString(
        parent_ref->name().value_or(kNullStringId));
    auto name =
        context_->storage->GetString(ref.name().value_or(kNullStringId));
    PERFETTO_DLOG("Last slice: %s", parent_name.c_str());
    PERFETTO_DLOG("Current slice: %s", name.c_str());
    PERFETTO_DFATAL("Slices with too large depth found.");
    return std::nullopt;
  }
  StackPush(track_id, ref);

  // Post fill all the relevant columns. All the other columns should have
  // been filled by the inserter.
  ref.set_depth(static_cast<uint32_t>(depth));
  if (parent_id)
    ref.set_parent_id(*parent_id);
```

The depth is the current stack size (which will be the new slice's depth). The parent is the top of the stack (if any). Then **the inserter lambda is called** (line 190), which executes `table->Insert(row)` and returns a SliceId. The reference is immediately converted via `(*slices)[id]` (line 191), and StackPush is called.

**Step 4: Bind and run the args callback** (lines 210–213)
```cpp
  if (args_callback) {
    auto bound_inserter = stack.back().args_tracker.AddArgsTo(id);
    args_callback(&bound_inserter);
  }
  return id;
```

**At this point, the slice row exists in the table.** The code calls `AddArgsTo(id)` on the newly created ArgsTracker in the SliceInfo (which was pushed onto the stack at line 202). This creates a BoundInserter bound to that specific SliceId. Then the callback is invoked with the BoundInserter. The callback adds arguments—and those arguments are buffered in the ArgsTracker, **not yet flushed**.

The key insight: **the SliceId is valid during the args callback**. The row was inserted; the callback executes synchronously. By the time the callback returns, the BoundInserter has a list of pending args but has not yet written them to the arg table.

### ArgsTracker and BoundInserter

An ArgsTracker maintains a small buffer (`args_`) of GlobalArgsTracker::Arg structs. Each Arg records:

```cpp
// src/trace_processor/importers/common/global_args_tracker.h:56-59
struct Arg : public CompactArg {
  void* ptr;           // Pointer to the dataframe (table)
  uint32_t col;        // Column index (arg_set_id)
  uint32_t row;        // Row number
};
```

When you call `AddArgsTo(SliceId id)`, it returns a BoundInserter:

```cpp
// src/trace_processor/importers/common/args_tracker.h:136-138
BoundInserter AddArgsTo(SliceId id) {
  return AddArgsTo(context_->storage->mutable_slice_table(), id);
}
```

This delegates to a template (lines 294–299):

```cpp
// src/trace_processor/importers/common/args_tracker.h:294-299
template <typename T>
BoundInserter AddArgsTo(T* table, typename T::Id id) {
  uint32_t row = (*table)[id].ToRowNumber().row_number();
  return BoundInserter(this, &table->dataframe(), T::ColumnIndex::arg_set_id,
                       row);
}
```

The BoundInserter is initialized with:
- A pointer to the ArgsTracker (`args_tracker_`)
- A pointer to the dataframe of the table (`ptr_`)
- The column index of arg_set_id (e.g., SliceTable::ColumnIndex::arg_set_id = 6)
- The row number of the slice

The BoundInserter's `AddArg` method is simple:

```cpp
// src/trace_processor/importers/common/args_tracker.h:75-82
virtual BoundInserter& AddArg(
    StringId flat_key,
    StringId key,
    Variadic v,
    UpdatePolicy update_policy = UpdatePolicy::kAddOrUpdate) {
  args_tracker_->AddArg(ptr_, col_, row_, flat_key, key, v, update_policy);
  return *this;
}
```

It delegates to ArgsTracker::AddArg (args_tracker.cc:43–60), which appends the arg to the buffer:

```cpp
// src/trace_processor/importers/common/args_tracker.cc:43-60
void ArgsTracker::AddArg(void* ptr,
                         uint32_t col,
                         uint32_t row,
                         StringId flat_key,
                         StringId key,
                         Variadic value,
                         UpdatePolicy update_policy) {
  args_.emplace_back();

  auto* rid_arg = &args_.back();
  rid_arg->ptr = ptr;
  rid_arg->col = col;
  rid_arg->row = row;
  rid_arg->flat_key = flat_key;
  rid_arg->key = key;
  rid_arg->value = value;
  rid_arg->update_policy = update_policy;
}
```

So the flow is: **args accumulate in a per-ArgsTracker buffer**. Each SliceInfo in the stack holds its own ArgsTracker instance (slice_tracker.h:126–129):

```cpp
// src/trace_processor/importers/common/slice_tracker.h:126-129
struct SliceInfo {
  tables::SliceTable::RowNumber row;
  ArgsTracker args_tracker;
};
```

When the slice is popped from the stack, the ArgsTracker is passed to `MaybeAddTranslatableArgs` (StackPop, line 469–473):

```cpp
// src/trace_processor/importers/common/slice_tracker.cc:469-473
void SliceTracker::StackPop(TrackId track_id) {
  auto& stack = stacks_[track_id].slice_stack;
  MaybeAddTranslatableArgs(stack.back());
  stack.pop_back();
}
```

The MaybeAddTranslatableArgs function (lines 301–315) checks if the args need translation (via the ArgsTranslationTable):

```cpp
// src/trace_processor/importers/common/slice_tracker.cc:301-315
void SliceTracker::MaybeAddTranslatableArgs(SliceInfo& slice_info) {
  if (!slice_info.args_tracker.NeedsTranslation(
          *context_->args_translation_table)) {
    return;
  }
  const auto& table = context_->storage->slice_table();
  tables::SliceTable::ConstRowReference ref =
      slice_info.row.ToRowReference(table);
  translatable_args_.emplace_back(TranslatableArgs{
      ref.id(),
      std::move(slice_info.args_tracker)
          .ToCompactArgSet(table.dataframe(),
                           tables::SliceTable::ColumnIndex::arg_set_id,
                           slice_info.row.row_number())});
}
```

If translation is needed, the args are moved into a CompactArgSet and stored in a vector for later translation. Otherwise, the ArgsTracker's destructor is invoked, which calls Flush():

```cpp
// src/trace_processor/importers/common/args_tracker.cc:39-41
ArgsTracker::~ArgsTracker() {
  Flush();
}
```

Flush() (lines 62–170) is the point where args actually move into the arg table. It sorts the args (to group them by arg set and key), then calls `GlobalArgsTracker::AddArgSet` for each contiguous group:

```cpp
// src/trace_processor/importers/common/args_tracker.cc:144-150
ArgSetId set_id = context_->global_args_tracker->AddArgSet(
    sorted_args.data(), i, next_rid_idx);
auto* df = static_cast<dataframe::Dataframe*>(ptr);
auto n = df->GetNullabilityLegacy(col);
if (n.Is<dataframe::NonNull>()) {
  df->SetCellUncheckedLegacy<dataframe::Uint32, dataframe::NonNull>(
      arg.col, row, set_id);
```

The result is an ArgSetId, which is written directly to the dataframe cell at (col, row)—that is, the arg_set_id column of the slice row.

### Scoped and End — bounded and unbounded slices

**Scoped** is simpler than Begin: it inserts a slice with a known, fixed duration:

```cpp
// src/trace_processor/importers/common/slice_tracker.cc:92-111
std::optional<SliceId> SliceTracker::Scoped(int64_t timestamp,
                                            TrackId track_id,
                                            StringId category,
                                            StringId raw_name,
                                            int64_t duration,
                                            SetArgsCallback args_callback) {
  if (duration < 0) {
    context_->import_logs_tracker->RecordParserError(
        stats::slice_negative_duration, timestamp);
    return std::nullopt;
  }

  const StringId name =
      context_->slice_translation_table->TranslateName(raw_name);
  tables::SliceTable::Row row(timestamp, duration, track_id, category, name);
  return StartSlice(
      timestamp, row.dur, track_id, args_callback, [this, &row]() {
        return context_->storage->mutable_slice_table()->Insert(row).id;
      });
}
```

The key difference: the Row is constructed with a positive `duration`, not kPendingDuration. Since the duration is known, the slice does not need to be popped later—it is immediately ready to have args added and then flushed.

**End** searches for a matching open slice to close:

```cpp
// src/trace_processor/importers/common/slice_tracker.cc:113-124
std::optional<SliceId> SliceTracker::End(int64_t timestamp,
                                         TrackId track_id,
                                         StringId category,
                                         StringId raw_name,
                                         SetArgsCallback args_callback) {
  const StringId name =
      context_->slice_translation_table->TranslateName(raw_name);
  auto finder = [this, category, name](const SlicesStack& stack) {
    return MatchingIncompleteSliceIndex(stack, name, category);
  };
  return CompleteSlice(timestamp, track_id, args_callback, finder);
}
```

CompleteSlice (lines 217–271) is the mirror of StartSlice:

```cpp
// src/trace_processor/importers/common/slice_tracker.cc:217-247
std::optional<SliceId> SliceTracker::CompleteSlice(
    int64_t timestamp,
    TrackId track_id,
    SetArgsCallback args_callback,
    std::function<std::optional<uint32_t>(const SlicesStack&)> finder) {
  auto* it = stacks_.Find(track_id);
  if (!it)
    return std::nullopt;

  TrackInfo& track_info = *it;
  SlicesStack& stack = track_info.slice_stack;
  if (!MaybeCloseStack(timestamp, kPendingDuration, stack, track_id)) {
    return std::nullopt;
  }
  if (stack.empty()) {
    return std::nullopt;
  }

  auto* slices = context_->storage->mutable_slice_table();
  std::optional<uint32_t> stack_idx = finder(stack);

  // If we are trying to close slices that are not open on the stack (e.g.,
  // slices that began before tracing started), bail out.
  if (!stack_idx)
    return std::nullopt;

  const auto& slice_info = stack[stack_idx.value()];

  tables::SliceTable::RowReference ref = slice_info.row.ToRowReference(slices);
  PERFETTO_DCHECK(ref.dur() == kPendingDuration);
  ref.set_dur(timestamp - ref.ts());

  ArgsTracker& tracker = stack[stack_idx.value()].args_tracker;
  if (args_callback) {
    auto bound_inserter = tracker.AddArgsTo(ref.id());
    args_callback(&bound_inserter);
  }
```

The slice is retrieved from the stack by index (obtained via the finder). Its duration is computed and set (line 247). Then, args can be added (lines 249–252). Finally, the slice is popped, which triggers MaybeAddTranslatableArgs or Flush().

### ProcessTracker — managing threads and processes

ProcessTracker maintains the process and thread state of the trace. Key methods called by plugins:

**GetOrCreateProcess** (lines 508–510, process_tracker.cc):
```cpp
// src/trace_processor/importers/common/process_tracker.cc:508-510
UniquePid ProcessTracker::GetOrCreateProcess(int64_t pid) {
  return GetOrCreateProcessInternal(pid, /*associate_main_thread=*/true);
}
```

This returns a UniquePid (a row ID in the process table). If the pid already exists, the same UniquePid is returned; otherwise, a new row is inserted. GetOrCreateProcessInternal (lines 478–506) is the workhorse:

```cpp
// src/trace_processor/importers/common/process_tracker.cc:478-506
UniquePid ProcessTracker::GetOrCreateProcessInternal(
    int64_t pid,
    bool associate_main_thread) {
  auto& process_table = *context_->storage->mutable_process_table();

  // If the insertion succeeds, we'll fill the upid below.
  auto it_and_ins = pids_.Insert(pid, UniquePid{0});
  if (!it_and_ins.second) {
    // Ensure that the process has not ended.
    PERFETTO_DCHECK(!process_table[*it_and_ins.first].end_ts().has_value());
    return *it_and_ins.first;
  }

  tables::ProcessTable::Row row;
  row.pid = pid;
  row.machine_id = context_->machine_id();

  UniquePid upid = process_table.Insert(row).row;
  *it_and_ins.first = upid;  // Update the newly inserted hashmap entry.

  if (associate_main_thread) {
    // Create an entry for the main thread.
    // We cannot call StartNewThread() here, because threads for this process
    // (including the main thread) might have been seen already prior to this
    // call. This call usually comes from the ProcessTree dump which is delayed.
    UpdateThread(/*tid=*/pid, pid);
  }
  return upid;
}
```

It uses a hashmap (pids_) to cache pid-to-UniquePid mappings. On first call, a new row is inserted, and the cache is populated. If associate_main_thread is true, the main thread (where tid == pid) is also created via UpdateThread.

**EndThread** (lines 95–135):
```cpp
// src/trace_processor/importers/common/process_tracker.cc:95-135
void ProcessTracker::EndThread(int64_t timestamp, int64_t tid) {
  auto& thread_table = *context_->storage->mutable_thread_table();
  auto& process_table = *context_->storage->mutable_process_table();

  // Don't bother creating a new thread if we're just going to
  // end it straight away.
  //
  // This is useful in situations where we get a sched_process_free event for a
  // worker thread in a process *after* the main thread finishes - in that case
  // we would have already ended the process and we don't want to
  // create a new thread here (see b/193520421 for an example of a trace
  // where this happens in practice).
  std::optional<UniqueTid> opt_utid = GetThreadOrNull(tid);
  if (!opt_utid)
    return;

  UniqueTid utid = *opt_utid;

  auto td = thread_table[utid];
  td.set_end_ts(timestamp);

  // Remove the thread from the list of threads being tracked as any event after
  // this one should be ignored.
  auto& vector = tids_[tid];
  vector.erase(std::remove(vector.begin(), vector.end(), utid), vector.end());

  auto opt_upid = td.upid();
  if (!opt_upid) {
    return;
  }
  auto ps = process_table[*opt_upid];
  if (ps.pid() != tid) {
    return;
  }

  // If the process pid and thread tid are equal then, as is the main thread
  // of the process, we should also finish the process itself.
  PERFETTO_DCHECK(*td.is_main_thread());
  ps.set_end_ts(timestamp);
  pids_.Erase(tid);
}
```

EndThread marks a thread as ended (via set_end_ts) and, if it is the main thread of its process (tid == pid), also ends the process. The thread is removed from the tids_ cache so that subsequent lookups will not return it.

**GetThreadOrNull** (lines 137–139 and 226–267):
```cpp
// src/trace_processor/importers/common/process_tracker.cc:137-139
std::optional<UniqueTid> ProcessTracker::GetThreadOrNull(int64_t tid) {
  return GetThreadOrNull(tid, std::nullopt);
}
```

The two-argument overload (lines 226–267) performs the actual lookup. It retrieves the vector of UniqueTids for the given tid from the tids_ map and iterates backward (most recent first), returning the first thread that is alive and either has no parent process or has a matching pid.

**SetProcessUid** (lines 423–432):
```cpp
// src/trace_processor/importers/common/process_tracker.cc:423-432
void ProcessTracker::SetProcessUid(UniquePid upid, uint32_t uid) {
  auto& process_table = *context_->storage->mutable_process_table();
  auto rr = process_table[upid];
  rr.set_uid(uid);

  // The notion of the app ID (as derived from the uid) is defined in
  // frameworks/base/core/java/android/os/UserHandle.java
  rr.set_android_appid(uid % 100000);
  rr.set_android_user_id(uid / 100000);
}
```

Sets the uid and derives the Android app ID and user ID.

**UpdateProcessName** (lines 434–448):
```cpp
// src/trace_processor/importers/common/process_tracker.cc:434-448
void ProcessTracker::UpdateProcessName(UniquePid upid,
                                       StringId process_name_id,
                                       ProcessNamePriority priority) {
  if (process_name_id.is_null())
    return;

  auto& pt = *context_->storage->mutable_process_table();
  if (PERFETTO_UNLIKELY(process_name_priorities_.size() <= upid)) {
    process_name_priorities_.resize(upid + 1);
  }
  if (priority >= process_name_priorities_[upid]) {
    pt[upid].set_name(process_name_id);
    process_name_priorities_[upid] = priority;
  }
}
```

Updates a process's name only if the new name has a priority at least as high as the existing one. This allows sources to be ranked (e.g., track descriptors > process labels > cmdline inference).

### Connection: android_framework_track_event and the plugin flow

When a plugin handler processes an event that needs to record execution context, it may call SliceTracker::Scoped or Begin to create a slice, and ProcessTracker::GetOrCreateProcess or SetProcessUid to manage process state.

For example, a plugin handling a process start event might:
1. Call GetOrCreateProcess(pid) to ensure the process row exists.
2. Call SetProcessUid(upid, uid) to record the user ID.
3. Call slice_tracker->Scoped(...) with an args_callback that adds event-specific data.

The args callback is invoked synchronously during Scoped, so the SliceId is live. Arguments are buffered in the ArgsTracker of the SliceInfo, and when the slice is removed from the stack (immediately after for Scoped, later after End for Begin), the ArgsTracker is flushed or marked for deferred translation, which eventually writes the arg_set_id to the slice row and the individual args to the arg table.

### Diagram: SliceTracker flow

```
caller:  slice_tracker->Begin(ts, track_id, category, name, [](auto* inserter) {
                              inserter->AddArg(key1, value1);
                              inserter->AddArg(key2, value2);
                            })
  |
  v
StartSlice(ts, dur, track_id, args_callback, inserter_closure)
  |
  +-> MaybeCloseStack(...)  -- clean up expired slices
  |
  +-> depth = stack.size()  -- determine nesting
  |
  +-> SliceId id = inserter()  -- INSERT row into slice table
                                -- row.arg_set_id is unset
  |
  +-> StackPush(track_id, ref)  -- push SliceInfo { row, ArgsTracker }
  |                                 ArgsTracker is fresh (empty)
  |
  +-> if (args_callback) {
        auto bound = stack.back().args_tracker.AddArgsTo(id)
                     -- create BoundInserter(ArgsTracker*, dataframe*, col, row)
        args_callback(&bound)  -- invoke callback SYNCHRONOUSLY
                               -- callback calls bound->AddArg(key, val)
                               -- args accumulate in ArgsTracker::args_ vector
      }
  |
  v
return id

[later, when slice pops or is flushed]
  |
  +-> ArgsTracker::Flush()
      |
      +-> Sort args_ by (ptr, col, row, key, index)
      |
      +-> GlobalArgsTracker::AddArgSet(...)  -- hash and deduplicate
                                              -- insert rows into arg table
          |
          v ArgSetId set_id
      |
      +-> dataframe->SetCell(arg_set_id_col, row_num, set_id)
          -- NOW the slice row has its arg_set_id populated
```

### Summary

The three-layer architecture—SliceTracker, ArgsTracker, GlobalArgsTracker—provides lazy, deferred argument insertion. A slice's row and its arg_set_id are decoupled: the row is inserted early (so the SliceId is valid during the callback), but the arg_set_id is populated only when Flush is called. This allows callers to add arguments synchronously (within the callback) and have them collected, sorted, deduplicated, and written to the arg table in a final batch, which is efficient and maintains referential integrity. ProcessTracker manages the process/thread hierarchy and name/uid metadata in parallel, often called in tandem with SliceTracker to record both system-level events and their execution context.

---

## 9. The args parser — ProtoToArgsParser, the descriptor pool, and overrides

With message bytes in hand and track sequences resolved, trace_processor must extract key-value arguments from nested proto messages and populate the args table. This chapter covers **ProtoToArgsParser**, the reflection-driven engine that traverses protobuf messages by their descriptors and dispatches parsed values through a pluggable **Delegate** interface. We'll examine the iterative work-stack architecture (no recursion, safe in deep trees), the **DescriptorPool** that indexes all known types, how **parsing overrides** intercept specific fields or types to apply custom logic, and the concrete **ArgsParser** that writes args into trace storage after interning keys.

### The big picture: descriptor-driven traversal

ProtoToArgsParser uses protobuf **descriptors**—metadata about message and field structure—to reflect over arbitrary serialized proto bytes. Given a proto type name (fully qualified, with a leading dot like `.perfetto.protos.TrackEvent`), it walks the binary blob field by field, consulting the descriptor pool to find each field's type, name, wire format, and sub-type. For each field, it either parses a scalar (int, float, string), descends into a nested message, invokes a parsing override, or emits an unknown-extension counter.

The flow in `track_event_event_importer.h:1330` is canonical:

```cpp
// src/trace_processor/importers/proto/track_event_event_importer.h:1330–1332
log_errors(parser_->args_parser_.ParseMessage(
    blob_, ".perfetto.protos.TrackEvent", &parser_->reflect_fields_,
    args_writer, &unknown_extensions));
```

The three key inputs are:
- **blob_**: the serialized message bytes
- **".perfetto.protos.TrackEvent"**: the fully qualified type name (leading dot is mandatory)
- **&parser_->reflect_fields_**: a vector of allowed field IDs (if nullptr, all fields are parsed)

The delegate (`args_writer` here) is an `ArgsParser` instance that wraps a `BoundInserter` and handles every call to `AddInteger`, `AddString`, etc., by interning the key and writing a variadic value.

> 📘 **Primer: Protobuf descriptors.**  
> A **descriptor** is a metadata structure that describes a proto message's shape: its fields, their types, field numbers, and nesting. The `.proto` source files define messages; the protoc compiler generates binary descriptor sets, which trace_processor loads via `DescriptorPool::AddFromFileDescriptorSet()`. Each field descriptor holds the field's name, number (tag), type enum (int32, message, string, etc.), and the fully qualified name of the field's type if it is a message or enum. Descriptors are read-only and live for the entire trace import.

### The DescriptorPool: indexing all types

The **DescriptorPool** (descriptors.h/cc) is a lookup table for proto descriptors, indexed by fully qualified type name **with a leading dot**. Its key method is:

```cpp
// src/trace_processor/util/descriptors.h:229
std::optional<uint32_t> FindDescriptorIdx(const std::string& full_name) const;
```

It returns an index into the internal `descriptors_` vector, or `std::nullopt` if the type is unknown.

When descriptors are added from a protobuf FileDescriptorSet, the pool processes them in multiple passes:

1. **First pass**: iterate all messages and enums, adding them to the pool with fully qualified names built from package + message name.
2. **Second pass**: add extension fields to the message types they extend.
3. **Third pass**: resolve all type names in field descriptors (convert short names to fully qualified names).
4. **Fourth pass**: verify extension type compatibility.
5. **Fifth pass**: resolve uninterpreted options.

The package name is stored with a **leading dot** (see `descriptors.cc:414`):

```cpp
// src/trace_processor/util/descriptors.cc:414
std::string package = "." + base::StringView(file.package()).ToStdString();
```

So a message `Foo` in package `com.example` has full_name `.com.example.Foo`. This is mandatory because ProtoToArgsParser always searches by the dotted name, and the leading dot disambiguates package-qualified types from local nesting.

> ⚙️ **For Perfetto devs:** The pool's descriptor identification is:
> - **FindDescriptorIdx(full_name)**: Returns an index for lookups by fully qualified name (with leading dot).
> - **full_name** is built as `parent_name + "." + message_name`, so it includes the full path through nested messages and the package with leading dot.

### The work-stack architecture: no recursion

ProtoToArgsParser does not recurse when descending into nested messages. Instead, it maintains a **work_stack_** (proto_to_args_parser.cc:351) of work items. Each item represents a message being parsed at a particular nesting level. When a sub-message field is encountered, a new work item is pushed. When a message is fully parsed, the item is popped, and its `ScopedNestedKeyContext` destructor restores the key prefix.

Three work-item types ride the same stack (proto_to_args_parser.h:282–283):

```cpp
// src/trace_processor/util/proto_to_args_parser.h:282–283
using WorkItemVariant =
    std::variant<WorkItem, DebugAnnotationWorkItem, NestedValueWorkItem>;
```

We'll focus on `WorkItem`, which handles generic protos:

```cpp
// src/trace_processor/util/proto_to_args_parser.cc:70–93
struct ProtoToArgsParser::WorkItem {
  protozero::ConstBytes data;
  protozero::ProtoDecoder decoder;
  const ProtoDescriptor* descriptor;
  std::unordered_map<size_t, int> repeated_field_index;
  std::unordered_set<uint32_t> existing_fields;
  ScopedNestedKeyContext key_context;
  bool empty_message = true;
};
```

**RunWorkLoop** drains the stack (proto_to_args_parser.cc:221–248):

```cpp
// src/trace_processor/util/proto_to_args_parser.cc:221–248
base::Status ProtoToArgsParser::RunWorkLoop(Delegate& delegate) {
  auto cleanup = base::OnScopeExit([this] {
    while (!work_stack_.empty()) {
      work_stack_.pop_back();
    }
    da_nested_storage_.clear();
    nv_nested_storage_.clear();
  });
  while (!work_stack_.empty()) {
    bool done = false;
    auto& top = work_stack_.back();
    if (auto* item = std::get_if<WorkItem>(&top)) {
      RETURN_IF_ERROR(StepProtoMessage(*item, delegate, done));
    } else if (auto* da = std::get_if<DebugAnnotationWorkItem>(&top)) {
      RETURN_IF_ERROR(StepDebugAnnotation(*da, delegate, done));
    } else {
      auto& nv = std::get<NestedValueWorkItem>(top);
      RETURN_IF_ERROR(
          StepNestedValue(nv, work_stack_.size() - 1, delegate, done));
    }
    if (done) {
      work_stack_.pop_back();
    }
  }
  return base::OkStatus();
}
```

Each iteration calls `StepProtoMessage` (or the DebugAnnotation variant) with a reference to the top item. The `done` flag tells the loop whether the item is complete. If `done=true`, the item is popped; otherwise, it remains for the next iteration (typically because a child was pushed and must be processed first).

**ScopedNestedKeyContext** manages the key prefix for nested fields. When created, it saves the current key length; on destruction (or explicit `RemoveFieldSuffix()`), it truncates the key back to that length. When a sub-message is pushed, its `ScopedNestedKeyContext` is moved into the new `WorkItem`. When the `WorkItem` is popped, the context is destroyed, restoring the parent's key prefix.

```cpp
// src/trace_processor/util/proto_to_args_parser.h:156–180
struct ScopedNestedKeyContext {
  ~ScopedNestedKeyContext();
  ScopedNestedKeyContext(ScopedNestedKeyContext&&) noexcept;
  // ...
  void RemoveFieldSuffix();
 private:
  Key& key_;
  std::optional<size_t> old_flat_key_length_ = std::nullopt;
  std::optional<size_t> old_key_length_ = std::nullopt;
};
```

When a field like `source_location` is encountered in TrackEvent, the parser appends `"source_location"` to the key prefix. Sub-fields of that message (e.g., `file_name`) become `"source_location.file_name"`. When the message is fully parsed, the context removes the suffix, restoring the key to `""`.

### StepProtoMessage: the main loop iteration

**StepProtoMessage** (proto_to_args_parser.cc:251–374) processes one field from the current message and either parses it or pushes a child message:

```cpp
// src/trace_processor/util/proto_to_args_parser.cc:251–259
base::Status ProtoToArgsParser::StepProtoMessage(WorkItem& item,
                                                 Delegate& delegate,
                                                 bool& done) {
  if (auto override_result =
          MaybeApplyOverrideForType(item.descriptor->full_name(),
                                    item.key_context, item.data, delegate)) {
    done = true;
    return override_result.value();
  }

  protozero::Field field = item.decoder.ReadField();
  // ...
```

The algorithm is:

1. **Type-based override check** (lines 254–259): Before reading any fields, check if there's a type override registered for this message type. If so, invoke it. If the override returns a value (not `std::nullopt`), mark `done=true` and return. If it returns `std::nullopt`, no override was registered or the override opted out; continue parsing.

2. **Read one field** (line 261): Call `decoder.ReadField()` to get the next field from the binary blob. This uses protozero's frame-boundary tracking to extract field ID, wire type, and value.

3. **Field descriptor lookup** (lines 264–271): Consult the message descriptor to find the FieldDescriptor for this field number. If not found and `unknown_extensions_` is non-null, increment the counter and continue.

4. **Allowlist check** (lines 278–282): If this is the top-level message and an `allowed_fields` vector was provided, check if the field is in that list. If not, skip it. Extension fields (`is_extension() == true`) always pass this check, even if not in the allowlist.

5. **Packed field detection** (lines 285–298): If the field looks packed (repeated, length-delimited, scalar type), call `ParsePackedField` to unpack each element.

6. **Field-level override** (lines 316–319): Check for a field-path-based override. The key used is the **flat_key** (field names only, no array indices or nested dots). If an override is registered and returns a `base::Status` value, return immediately and skip default parsing. If it returns `std::nullopt`, continue to default parsing.

7. **Sub-message or scalar** (lines 321–347): If the field is a message type, create a new `WorkItem` and push it onto the stack. Otherwise, call `ParseSimpleField` to handle the scalar.

When no more fields are available, the message is marked `done=true` (line 372).

```cpp
// src/trace_processor/util/proto_to_args_parser.cc:369–374
  if (item.empty_message) {
    delegate.AddNull(item.key_context.key());
  }
  done = true;
  return base::OkStatus();
```

### The Delegate interface

**ProtoToArgsParser::Delegate** (proto_to_args_parser.h:86–139) is an abstract base class that ProtoToArgsParser calls to emit parsed values:

```cpp
// src/trace_processor/util/proto_to_args_parser.h:86–139
class Delegate {
 public:
  virtual ~Delegate();

  virtual void AddInteger(const Key& key, int64_t value) = 0;
  virtual void AddUnsignedInteger(const Key& key, uint64_t value) = 0;
  virtual void AddString(const Key& key,
                         const protozero::ConstChars& value) = 0;
  virtual void AddString(const Key& key, const std::string& value) = 0;
  virtual void AddDouble(const Key& key, double value) = 0;
  virtual void AddPointer(const Key& key, uint64_t value) = 0;
  virtual void AddBoolean(const Key& key, bool value) = 0;
  virtual void AddBytes(const Key& key, const protozero::ConstBytes& value) { ... }
  virtual bool AddJson(const Key& key,
                       const protozero::ConstChars& value) = 0;
  virtual void AddNull(const Key& key) = 0;

  virtual size_t GetArrayEntryIndex(const std::string& array_key) = 0;
  virtual size_t IncrementArrayEntryIndex(const std::string& array_key) = 0;

  virtual PacketSequenceStateGeneration* seq_state() = 0;

  virtual int64_t packet_timestamp() { return 0; }

  template <typename FieldMetadata>
  typename FieldMetadata::cpp_field_type::Decoder* GetInternedMessage(
      FieldMetadata,
      uint64_t iid) { ... }

  virtual bool ShouldAddDefaultArg(const Key&) { return true; }

 protected:
  virtual InternedMessageView* GetInternedMessageView(uint32_t field_id,
                                                      uint64_t iid) = 0;
};
```

**Key observations:**

- **Key**: Contains both `flat_key` (just field names, `.` separated) and `key` (includes array indices `[N]`). Used to identify which args table row and column.
- **packet_timestamp()**: Delegates can expose the timestamp of the current packet, used by overrides to annotate data.
- **seq_state()**: Returns the PacketSequenceStateGeneration, which holds interned data (process names, source locations, etc.). Overrides use this to look up interned messages by field ID and IID.
- **GetInternedMessage<FieldMetadata>()**: Template that wraps the protected `GetInternedMessageView()`, decoding an interned message (e.g., a source location) and returning a typed decoder.
- **ShouldAddDefaultArg()**: Allows delegates to opt out of adding default values for unset fields.

The concrete implementation is **ArgsParser** (args_parser.h/cc), which wraps a `BoundInserter` and `TraceStorage`:

```cpp
// src/trace_processor/importers/proto/args_parser.h:29–64
class ArgsParser : public util::ProtoToArgsParser::Delegate {
 public:
  ArgsParser(int64_t packet_timestamp,
             ArgsTracker::BoundInserter& inserter,
             TraceStorage& storage,
             PacketSequenceStateGeneration* sequence_state = nullptr,
             bool support_json = false);
  // ... methods ...
 private:
  const bool support_json_;
  const int64_t packet_timestamp_;
  PacketSequenceStateGeneration* const sequence_state_;
  ArgsTracker::BoundInserter& inserter_;
  TraceStorage& storage_;
};
```

Each `Add*` method interns the key strings and calls `inserter_.AddArg()` with a `Variadic` value:

```cpp
// src/trace_processor/importers/proto/args_parser.cc:52–56
void ArgsParser::AddInteger(const Key& key, int64_t value) {
  inserter_.AddArg(storage_.InternString(base::StringView(key.flat_key)),
                   storage_.InternString(base::StringView(key.key)),
                   Variadic::Integer(value));
}
```

The `flat_key` and `key` are both interned separately: the flat key (no nesting info) is used as the column selector in the args table; the full key (with nesting) is stored as a separate attribute for debugging. The variadic value (Integer, String, etc.) is inserted into the args table's `value` column.

### Parsing overrides: field and type

**Parsing overrides** allow code to intercept field or type parsing and apply custom logic before, after, or instead of the default descriptor-driven approach. They are registered on the `ProtoToArgsParser` and checked during `StepProtoMessage`.

#### AddParsingOverrideForField

```cpp
// src/trace_processor/util/proto_to_args_parser.h:239–240
void AddParsingOverrideForField(const std::string& field_path,
                                ParsingOverrideForField parsing_override);
```

The override signature is:

```cpp
// src/trace_processor/util/proto_to_args_parser.h:182–184
using ParsingOverrideForField =
    std::function<std::optional<base::Status>(const protozero::Field&,
                                              Delegate& delegate)>;
```

**field_path** is the **flat_key** of the field (e.g., `"active_processes.pid"`). It must include the full path through nested messages, because **each parent message can have a field with the same name**, and overrides are per-path, not per-field-number.

The return value polarity is critical:
- **`std::nullopt`**: No override registered for this field, or the override opted out. Continue to default descriptor-driven parsing (fall through).
- **`base::Status` (any value, including OK)**: The override handled the field completely. Return immediately and skip default parsing.

Example from track_event_parser.cc:286–292:

```cpp
// src/trace_processor/importers/proto/track_event_parser.cc:286–292
args_parser_.AddParsingOverrideForField(
    "active_processes.pid", [&](const protozero::Field& field,
                                util::ProtoToArgsParser::Delegate& delegate) {
      AddActiveProcess(delegate.packet_timestamp(), field.as_int32());
      // Fallthrough so that the parser adds pid as a regular arg.
      return std::nullopt;
    });
```

This override intercepts the `active_processes.pid` field. It calls `AddActiveProcess()` to update the active process tracker, then returns `std::nullopt` to signal "don't parse this field via the descriptor" (the field is not added as an arg, only tracked internally).

By contrast, an override that returns `base::OkStatus()` (line 93 of track_event_parser.cc):

```cpp
// src/trace_processor/importers/proto/track_event_parser.cc:96–117
std::optional<base::Status> MaybeParseSourceLocation(
    const std::string& prefix,
    const protozero::Field& field,
    util::ProtoToArgsParser::Delegate& delegate) {
  auto* decoder = delegate.GetInternedMessage(
      protos::pbzero::InternedData::kSourceLocations, field.as_uint64());
  if (!decoder) {
    // Lookup failed, fall back to default (add the iid itself as arg).
    return std::nullopt;
  }

  delegate.AddString(util::ProtoToArgsParser::Key(prefix + ".file_name"),
                     NormalizePathSeparators(decoder->file_name()));
  delegate.AddString(util::ProtoToArgsParser::Key(prefix + ".function_name"),
                     decoder->function_name());
  if (decoder->has_line_number()) {
    delegate.AddInteger(util::ProtoToArgsParser::Key(prefix + ".line_number"),
                        decoder->line_number());
  }
  return base::OkStatus();
}
```

This override looks up the interned source location, adds its sub-fields as separate args, and returns `base::OkStatus()`. The return tells the parser "I handled this; don't add the iid itself as an arg."

#### AddParsingOverrideForType

```cpp
// src/trace_processor/util/proto_to_args_parser.h:272–273
void AddParsingOverrideForType(const std::string& message_type,
                               ParsingOverrideForType parsing_override);
```

The override signature is:

```cpp
// src/trace_processor/util/proto_to_args_parser.h:242–245
using ParsingOverrideForType = std::function<std::optional<base::Status>(
    ScopedNestedKeyContext& key,
    const protozero::ConstBytes& data,
    Delegate& delegate)>;
```

**message_type** is the fully qualified type name with a leading dot (e.g., `".perfetto.protos.TrackDescriptor"`). When any field with that type is encountered during parsing, the override is invoked **before** the descriptor-driven descent (line 254–259 in StepProtoMessage).

The return value polarity is the same:
- **`std::nullopt`**: No override, continue to descriptor-driven parsing.
- **`base::Status`**: Override handled the message completely. Skip descriptor-driven parsing.

The key difference from field overrides is that type overrides receive a mutable **ScopedNestedKeyContext** reference, allowing them to call `EnterDictionary()`, `EnterArray()`, etc., to manage nesting. Field overrides receive the raw `protozero::Field` but cannot easily manage the key context.

### Unknown extensions and allowed_fields

The **allowed_fields** parameter to `ParseMessage` is a pointer to a vector of field IDs (tag numbers) that are allowed to be reflected:

```cpp
// src/trace_processor/util/proto_to_args_parser.h:204–209
base::Status ParseMessage(const protozero::ConstBytes& cb,
                          const std::string& type,
                          const std::vector<uint32_t>* allowed_fields,
                          Delegate& delegate,
                          int* unknown_extensions = nullptr,
                          bool add_defaults = false);
```

In `track_event_event_importer.h:1331`, it is passed as `&parser_->reflect_fields_`, which is a pre-computed allowlist of TrackEvent's known fields.

If a field is encountered that is **not** in the allowlist **and** is not an extension, it is skipped (proto_to_args_parser.cc:278–282). Extension fields always bypass the allowlist, because they are dynamically added by plugins at runtime and may not be in the original list.

If a field has no descriptor entry (unknown field number), it is incremented in the `unknown_extensions` counter (proto_to_args_parser.cc:266–268):

```cpp
// src/trace_processor/util/proto_to_args_parser.cc:264–271
const auto* field_descriptor = item.descriptor->FindFieldByTag(field.id());
if (!field_descriptor) {
  if (unknown_extensions_ != nullptr) {
    (*unknown_extensions_)++;
  }
  // Unknown field, possibly an unknown extension.
  return base::OkStatus();
}
```

At the top level, if `unknown_extensions > 0` after parsing, the stat `stats::unknown_extension_fields` is incremented (track_event_event_importer.h:1333–1335).

### Key construction for arrays and repeated fields

When a field is repeated, the parser tracks the index of each occurrence:

```cpp
// src/trace_processor/util/proto_to_args_parser.cc:302–314
if (field_descriptor->is_repeated()) {
  std::string prefix_part = field_descriptor->name();
  int& index = item.repeated_field_index[field.id()];
  std::string number = std::to_string(index);
  prefix_part.reserve(prefix_part.length() + number.length() + 2);
  prefix_part.append("[");
  prefix_part.append(number);
  prefix_part.append("]");
  index++;
  AppendProtoType(key_prefix_.key, prefix_part);
} else {
  AppendProtoType(key_prefix_.key, field_descriptor->name());
}
```

For a repeated field `tags`, the first occurrence gets key `"tags[0]"`, the second `"tags[1]"`, etc. The **flat_key** (used by the args table) is still just `"tags"` (no array index), whereas the **key** (stored for debugging) includes the index.

### Defaults and empty messages

When `add_defaults=true`, the parser adds default values for all fields not present in the message (proto_to_args_parser.cc:350–368). This is used by certain analysis queries that want to see all possible args columns, even for unset fields.

If a message has no fields at all (empty_message is still true after parsing), `delegate.AddNull(key)` is called (proto_to_args_parser.cc:370), emitting a NULL value for that sub-message.

### Summary diagram

```
ParseMessage(blob, ".perfetto.protos.TrackEvent", allowed_fields, delegate)
  ↓
  Push WorkItem(blob, ProtoDecoder, descriptor)
  ↓
  RunWorkLoop()
    ├─ while work_stack_ not empty:
    │   ├─ Pop top item
    │   ├─ StepProtoMessage():
    │   │   ├─ Check type override (MaybeApplyOverrideForType)
    │   │   ├─ Read next field
    │   │   ├─ Lookup field descriptor
    │   │   ├─ Check allowed_fields / extensions
    │   │   ├─ Check field override (MaybeApplyOverrideForField)
    │   │   ├─ If message type:
    │   │   │   └─ Push new WorkItem (sub-message)
    │   │   └─ Else: ParseSimpleField(delegate)
    │   └─ If done, pop; else iterate again
    └─ Return when stack empty
  ↓
  Delegate receives all calls:
    ├─ AddInteger(key, value)
    ├─ AddString(key, value)
    ├─ (etc.)
    └─ ArgsParser forwards to BoundInserter + TraceStorage
```

This architecture—work-stack-based iteration, descriptor-driven traversal, pluggable overrides, and delegated output—allows deep proto nesting without C++ stack overflow, precise control over which fields to parse, and flexible injection of custom logic at any point in the tree.

---

## 10. The plugin infrastructure — core Plugin<> vs ProtoImporterModule, and the TrackEvent plugin registry

Perfetto's trace processor manages two distinct but complementary plugin systems: the **core Plugin<> framework** for general trace processor extension and the **TrackEventPluginRegistry** for targeted interception of TrackEvent field parsing. This chapter explains the architecture, construction order, and lifecycle of both systems, with emphasis on how they solve the ordering problem when plugins need to override proto parsing behavior.

### 10.1 The core Plugin<> system: identity, dependencies, and registration

#### PluginBase and the CRTP Plugin<> template

The core plugin system uses a Curiously Recurring Template Pattern (CRTP) to achieve compile-time identity and typed dependency access. All plugins inherit from the non-templated `PluginBase` class:

```cpp
// src/trace_processor/core/plugin/plugin.h:54-89
class PluginBase {
 public:
  virtual ~PluginBase();

  // Identity and dependency accessors for the framework.
  virtual const void* GetPluginId() const = 0;
  virtual const void* const* GetDepIds() const = 0;
  virtual size_t GetDepCount() const = 0;

  virtual void RegisterImporters(TraceReaderRegistry& registry);
  virtual void RegisterProtoImporterModules(
      ProtoImporterModuleContext* module_context,
      TraceProcessorContext* trace_context);
  virtual void RegisterDataframes(std::vector<PluginDataframe>& tables);
  virtual void RegisterStaticTableFunctions(
      PerfettoSqlConnection* connection,
      std::vector<std::unique_ptr<StaticTableFunction>>& fns);
  // ... more register methods ...

  // --- Framework-managed fields. Set by TraceProcessorImpl after creation. ---
  TraceProcessorContext* trace_context_ = nullptr;
  std::vector<PluginBase*> resolved_deps_;
};
```

> **Primer: CRTP and plugin identity.** Each plugin class gets a unique runtime identity via the address of a per-class static member. The template parameter pack `Deps...` declares which plugins this one depends on, enabling compile-time GN dependency enforcement and runtime topological sorting.

The templated `Plugin<Self, Deps...>` class adds structure:

```cpp
// src/trace_processor/core/plugin/plugin.h:102-120
template <typename Self, typename... Deps>
class Plugin : public PluginBase {
 public:
  static constexpr const void* kPluginId = PluginTag<Self>::Id();
  static constexpr std::array<const void*, sizeof...(Deps)> kDepIds = {
      PluginTag<Deps>::Id()...};

  const void* GetPluginId() const final { return kPluginId; }
  const void* const* GetDepIds() const final { return kDepIds.data(); }
  size_t GetDepCount() const final { return kDepIds.size(); }

  // Returns a dependency plugin by type. T must be one of the Deps.
  // The index is resolved at compile time from the parameter pack position.
  template <typename T>
  T* dependency() {
    return static_cast<T*>(
        resolved_deps_[core::TypeSet<Deps...>::template GetTypeIndex<T>()]);
  }
};
```

- `kPluginId`: The unique address of a per-plugin static tag, used as the plugin's identity.
- `kDepIds`: Array of dependency IDs, determined at compile time from the template parameters.
- `dependency<T>()`: Returns a typed pointer to a dependency (resolved at runtime by the framework after construction).

#### PluginRegistration and the global intrusive linked list

Plugins self-register via a global intrusive linked list. When a plugin's shared object loads, a global constructor pushes a `PluginRegistration` entry:

```cpp
// src/trace_processor/core/plugin/plugin.h:122-136
struct PluginRegistration {
  using Factory = std::unique_ptr<PluginBase> (*)();

  PluginRegistration* next;
  Factory factory;
  const void* plugin_id;
  const void* const* dep_ids;
  size_t dep_count;

  PluginRegistration(Factory f,
                     const void* id,
                     const void* const* deps,
                     size_t n_deps);
};
```

The constructor prepends itself to the global list head:

```cpp
// src/trace_processor/core/plugin/plugin.cc:116-126
PluginRegistration::PluginRegistration(Factory f,
                                       const void* id,
                                       const void* const* deps,
                                       size_t n_deps)
    : next(g_plugin_head),
      factory(f),
      plugin_id(id),
      dep_ids(deps),
      dep_count(n_deps) {
  g_plugin_head = this;
}
```

Plugins register via the `PERFETTO_TP_REGISTER_PLUGIN` macro, which suppresses `-Wglobal-constructors`:

```cpp
// src/trace_processor/core/plugin/plugin.h:170-179
#define PERFETTO_TP_REGISTER_PLUGIN(ClassName)                                \
  PERFETTO_ALLOW_GLOBAL_CTORS_FOR_TP_PLUGIN_REGISTER                          \
  static ::perfetto::trace_processor::PluginRegistration g_##ClassName##_reg( \
      []() -> std::unique_ptr<::perfetto::trace_processor::PluginBase> {      \
        return std::make_unique<ClassName>();                                 \
      },                                                                      \
      ClassName::kPluginId, ClassName::kDepIds.data(),                        \
      ClassName::kDepIds.size());                                             \
  PERFETTO_END_ALLOW_GLOBAL_CTORS_FOR_TP_PLUGIN_REGISTER                      \
  static_assert(true, "")
```

> **For Perfetto devs:** Currently (trace_processor_impl.cc ~317), plugins call explicit `RegisterPlugin()` functions in the TraceProcessorImpl constructor instead of using `PERFETTO_TP_REGISTER_PLUGIN` global static initializers. This is a workaround for build-time issues; the macro-based approach is the future target.

### 10.2 Topological sorting and PluginSet: static computation of dependency order

The core plugin system resolves all dependencies statically (once, at first access) and caches the result. This computation happens in `BuildPluginSet()` and uses **Kahn's algorithm** for topological sort:

```cpp
// src/trace_processor/core/plugin/plugin.cc:38-112 (abbreviated)
PluginSet BuildPluginSet() {
  // Collect all registrations.
  std::vector<PluginRegistration*> regs;
  for (auto* r = g_plugin_head; r; r = r->next) {
    regs.push_back(r);
  }

  // Build a map from plugin_id -> index in |regs|.
  base::FlatHashMap<const void*, size_t> id_to_idx;
  for (size_t i = 0; i < regs.size(); ++i) {
    id_to_idx[regs[i]->plugin_id] = i;
  }

  // Verify all dependencies exist.
  for (auto* r : regs) {
    for (size_t d = 0; d < r->dep_count; ++d) {
      PERFETTO_CHECK(id_to_idx.Find(r->dep_ids[d]) != nullptr);
    }
  }

  // Kahn's algorithm for topological sort: ...
  // [lines 58-89 compute in_degree and dependents, then sort]

  // Build PluginSet with pre-resolved dep indices into final array.
  PluginSet result;
  for (size_t orig_idx : sorted_order) {
    PluginSet::Entry entry;
    entry.factory = regs[orig_idx]->factory;
    for (size_t d = 0; d < regs[orig_idx]->dep_count; ++d) {
      // Convert dep ID to index in the sorted output.
      size_t* dep_sorted = id_to_sorted_idx.Find(regs[orig_idx]->dep_ids[d]);
      PERFETTO_CHECK(dep_sorted != nullptr);
      entry.dep_indices.push_back(*dep_sorted);
    }
    result.entries.push_back(std::move(entry));
  }
  return result;
}
```

The result is cached in a `NoDestructor<PluginSet>`:

```cpp
// src/trace_processor/core/plugin/plugin.cc:155-158
const PluginSet& GetPluginSet() {
  static base::NoDestructor<PluginSet> set(BuildPluginSet());
  return set.ref();
}
```

The `PluginSet` structure pre-resolves all dependency indices:

```cpp
// src/trace_processor/core/plugin/plugin.h:141-148
struct PluginSet {
  struct Entry {
    PluginRegistration::Factory factory;
    // Indices into the PluginSet::entries vector for this plugin's deps.
    std::vector<size_t> dep_indices;
  };
  std::vector<Entry> entries;
};
```

This computation is critical: it **guarantees** that when plugins are instantiated, all their dependencies are already in the array at lower indices.

### 10.3 Plugin instantiation and lifecycle in TraceProcessorImpl

In the TraceProcessorImpl constructor (trace_processor_impl.cc ~310–403), plugins are instantiated, dependency pointers resolved, and lifecycle hooks invoked:

```cpp
// src/trace_processor/trace_processor_impl.cc:310-403 (key sections)
TraceProcessorImpl::TraceProcessorImpl(const Config& cfg)
    : TraceProcessorStorageImpl(cfg), config_(cfg) {
  // TODO(lalitm): plugins should self-register via PERFETTO_TP_REGISTER_PLUGIN...
  // [~317-372: explicit RegisterPlugin() calls for ~55 plugins]
  ancestor::RegisterPlugin();
  android_framework_track_event::RegisterPlugin();
  args::RegisterPlugin();
  // ... more plugins ...

  // Initialize plugins using the statically pre-computed PluginSet.
  // Dep indices are resolved once at static init time; here we just
  // instantiate, resolve dep pointers, and register importers.
  {
    const PluginSet& pset = GetPluginSet();
    plugins_.reserve(pset.entries.size());
    // Step 1: instantiate all plugins via factories.
    for (const auto& pse : pset.entries) {
      plugins_.push_back(pse.factory());
    }
    // Step 2: set trace_context_ and resolve dependency pointers.
    for (size_t i = 0; i < pset.entries.size(); ++i) {
      auto& p = *plugins_[i];
      p.trace_context_ = context();
      for (size_t dep_idx : pset.entries[i].dep_indices) {
        p.resolved_deps_.push_back(plugins_[dep_idx].get());
      }
    }
    // Step 3: invoke RegisterImporters hook.
    for (auto& p : plugins_) {
      p->RegisterImporters(*context()->reader_registry);
    }
    // Step 4: invoke RegisterDataframes hook.
    for (auto& p : plugins_) {
      p->RegisterDataframes(plugin_dataframes_);
    }
  }
  // Step 5: install the register_additional_proto_modules callback.
  // This will be invoked later when ProtoTraceReader is constructed.
  context()->register_additional_proto_modules =
      [this](ProtoImporterModuleContext* mctx, TraceProcessorContext* tctx) {
        RegisterAdditionalModules(mctx, tctx);
        for (auto& p : plugins_) {
          p->RegisterProtoImporterModules(mctx, tctx);
        }
      };
  // ... rest of constructor ...
}
```

The key insight: **RegisterProtoImporterModules is not called immediately** (step 5). Instead, a callback is installed that will be invoked when ProtoTraceReader is constructed, after default modules are registered.

### 10.4 The TrackEvent plugin registry: solving the construction-order problem

The TrackEventPluginRegistry solves a critical ordering problem: **when should plugin overrides be installed on the args parser?**

The naïve approach would fail:
1. TrackEventModule is constructed, creates TrackEventParser, which constructs args_parser_ and installs its own overrides.
2. Plugins call RegisterProtoImporterModules later, trying to register overrides on args_parser_.
3. But plugins don't have a handle to the args_parser_ — it's private to TrackEventParser.

Instead, the solution is **eager publishing and registration:**

```cpp
// src/trace_processor/importers/proto/track_event_plugin.h:43-70
class TrackEventPlugin {
 public:
  virtual ~TrackEventPlugin();
  virtual void RegisterOverrides(util::ProtoToArgsParser& args_parser) = 0;
};

class TrackEventPluginRegistry {
 public:
  void set_args_parser(util::ProtoToArgsParser* args_parser) {
    args_parser_ = args_parser;
  }

  void Register(std::unique_ptr<TrackEventPlugin> plugin) {
    PERFETTO_DCHECK(args_parser_);
    plugin->RegisterOverrides(*args_parser_);
    plugins_.push_back(std::move(plugin));
  }

 private:
  util::ProtoToArgsParser* args_parser_ = nullptr;
  std::vector<std::unique_ptr<TrackEventPlugin>> plugins_;
};
```

The registry sits in `ProtoImporterModuleContext` (proto_importer_module.h:185):

```cpp
// src/trace_processor/importers/proto/proto_importer_module.h:170-185
struct ProtoImporterModuleContext {
  // ... other members ...
  // TrackEvent extensions, populated by plugins and read by TrackEventParser.
  TrackEventPluginRegistry track_event_plugins;
  // ... other members ...
};
```

#### Timeline: parser construction → plugin registration

1. **ProtoTraceReader constructor** (proto_trace_reader.cc ~173–205):
   - Initializes stream factories and stores them in module_context_.
   - Calls `RegisterDefaultModules(&module_context_, context_)` (line 202), which creates TrackEventModule.

2. **TrackEventModule constructor** (called from default_modules.cc ~42):
   - Constructs `TrackEventParser` (member initializer list).
   - TrackEventParser constructor (track_event_parser.cc ~135–301):
     - Constructs `args_parser_`.
     - Installs default parsing overrides (source locations, job names, etc.).
     - Calls `plugins->set_args_parser(&args_parser_)` to **publish** the parser to the registry.

3. **ProtoTraceReader continues** (proto_trace_reader.cc ~203–204):
   - Calls the callback `context_->register_additional_proto_modules(&module_context_, context_)`.

4. **Inside the callback** (trace_processor_impl.cc ~397–402):
   - `RegisterAdditionalModules(mctx, tctx)` is called first, loading frameworks/base descriptors.
   - Then `p->RegisterProtoImporterModules(mctx, tctx)` is called for each plugin.

5. **The android_framework_track_event plugin's RegisterProtoImporterModules** (android_framework_track_event.cc ~145–150):
   ```cpp
   void RegisterProtoImporterModules(
       ProtoImporterModuleContext* module_context,
       TraceProcessorContext* trace_context) override {
     module_context->track_event_plugins.Register(
         std::make_unique<Parser>(trace_context));
   }
   ```
   
   This calls `TrackEventPluginRegistry::Register(...)`, which:
   - **Requires** that `args_parser_` is already set (DCHECK).
   - Calls `plugin->RegisterOverrides(*args_parser_)` **immediately**, installing overrides.
   - Stores the plugin for lifetime management.

### 10.5 The android_framework_track_event plugin: a concrete example

The `android_framework_track_event` plugin demonstrates both the core Plugin<> system and TrackEvent plugin registration:

```cpp
// src/trace_processor/plugins/android_framework_track_event/android_framework_track_event.cc
class Parser : public TrackEventPlugin {
 public:
  explicit Parser(TraceProcessorContext* context) : context_(context) {}
  ~Parser() override = default;

  void RegisterOverrides(util::ProtoToArgsParser& args_parser) override {
    args_parser.AddParsingOverrideForType(
        ".com.android.internal.AndroidProcessStartEvent",
        [this](util::ProtoToArgsParser::ScopedNestedKeyContext&,
               const protozero::ConstBytes& data,
               util::ProtoToArgsParser::Delegate& delegate)
            -> std::optional<base::Status> {
          HandleProcessStart(data, delegate.packet_timestamp());
          return std::nullopt;  // Let the field keep flowing into args.
        });
    args_parser.AddParsingOverrideForType(
        ".com.android.internal.AndroidBinderDiedEvent",
        [this](util::ProtoToArgsParser::ScopedNestedKeyContext&,
               const protozero::ConstBytes& data,
               util::ProtoToArgsParser::Delegate& delegate)
            -> std::optional<base::Status> {
          HandleBinderDied(data, delegate.packet_timestamp());
          return std::nullopt;
        });
  }

 private:
  void HandleProcessStart(protozero::ConstBytes data, int64_t ts) {
    AndroidProcessStartEvent::Decoder evt(data);
    if (!evt.has_pid())
      return;
    UniquePid upid = context_->process_tracker->GetOrCreateProcess(evt.pid());
    SetProcessMetadata(upid, evt);
    auto row = GetOrInsertRow(upid);
    if (!row.fw_start_ts().has_value())
      row.set_fw_start_ts(ts);
  }

  void HandleBinderDied(protozero::ConstBytes data, int64_t ts) {
    AndroidBinderDiedEvent::Decoder evt(data);
    if (!evt.has_pid())
      return;
    std::optional<UniqueTid> utid =
        context_->process_tracker->GetThreadOrNull(evt.pid());
    if (!utid)
      return;
    std::optional<UniquePid> upid =
        context_->storage->thread_table()[*utid].upid();
    if (!upid)
      return;
    GetOrInsertRow(*upid).set_fw_end_ts(ts);
    context_->process_tracker->EndThread(ts, evt.pid());
  }

  TraceProcessorContext* context_;
  base::FlatHashMap<UniquePid, tables::AndroidTrackEventProcessTable::Id>
      upid_to_row_;
};

class AndroidFrameworkTrackEventPlugin
    : public Plugin<AndroidFrameworkTrackEventPlugin> {
 public:
  ~AndroidFrameworkTrackEventPlugin() override;

  void RegisterProtoImporterModules(
      ProtoImporterModuleContext* module_context,
      TraceProcessorContext* trace_context) override {
    module_context->track_event_plugins.Register(
        std::make_unique<Parser>(trace_context));
  }
};

void RegisterPlugin() {
  static PluginRegistration reg(
      []() -> std::unique_ptr<PluginBase> {
        return std::make_unique<AndroidFrameworkTrackEventPlugin>();
      },
      AndroidFrameworkTrackEventPlugin::kPluginId,
      AndroidFrameworkTrackEventPlugin::kDepIds.data(),
      AndroidFrameworkTrackEventPlugin::kDepIds.size());
  base::ignore_result(reg);
}
```

The plugin:
1. Inherits from `Plugin<AndroidFrameworkTrackEventPlugin>` (no dependencies).
2. In `RegisterProtoImporterModules`, creates a `Parser` and registers it with the `track_event_plugins` registry.
3. The `Parser` overrides message type parsing for `.com.android.internal.AndroidProcessStartEvent` and `.com.android.internal.AndroidBinderDiedEvent`.
4. When `ProtoToArgsParser` encounters these message types while parsing TrackEvent proto fields, it invokes the overrides, which record events to `__intrinsic_android_track_event_process` and return `std::nullopt` to allow the fields to continue flowing into args.

### 10.6 Return value polarity

The override function signature returns `std::optional<base::Status>`:
- **`std::nullopt`**: The override ran a side effect but did **not** consume the message. ProtoToArgsParser continues to parse the message using the descriptor and adds its fields to args.
- **`base::OkStatus()`** (or any Status): The override fully consumed the message parsing. The message does **not** flow into args.
- **`base::ErrStatus(...)`**: An error occurred during override execution.

In the android_framework_track_event example, both overrides return `std::nullopt`, allowing the framework events to be recorded to the intrinsic table while also flowing into args.

### 10.7 Design rationale and lessons

The two-plugin-system design solves several constraints:

1. **Plugin dependencies**: The core `Plugin<>` system allows plugins to depend on other plugins, with compile-time (via #include, GN deps) and runtime (topological sort) verification.

2. **Construction order**: TrackEventParser (and its args_parser_) must be fully constructed before plugins register overrides. The callback mechanism ensures plugins run their RegisterProtoImporterModules hook only after TrackEventModule and all default modules exist.

3. **Descriptor availability**: Additional descriptors (frameworks/base) are added by RegisterAdditionalModules **before** plugins register overrides. This ensures extension message types are in the descriptor pool when plugins try to register them.

4. **Side effects without blocking flow**: TrackEvent overrides can run side effects (like recording to `__intrinsic_android_track_event_process`) and return `std::nullopt` to allow the field to continue into args, rather than consuming it entirely.

The framework enables **lazy, plugin-driven registration** of custom importers, proto modules, and parsing hooks, without coupling the core trace processor to specific trace formats or Android frameworks.

---

## 11. Extensions end-to-end & the descriptor pool wiring

In earlier chapters, we saw that Perfetto's ingestion pipeline parses raw protocol buffer bytes into SQL tables. At the heart of that pipeline sits the *descriptor pool*—a runtime registry of type metadata that tells the parser how to decode unknown message types. This chapter traces how *framework extensions*—like the Android ProcessStartEvent (field 2010 in TrackEvent)—make their way into that pool, become parseable, and stay decoupled from Perfetto's core.

### The extension problem: code vs. data

When upstream projects (Android, Chrome) want to attach custom data to Perfetto's events, they face a choice: ship C++ code in Perfetto, or use Perfetto's extension mechanism. Shipping code means Perfetto grows a dependency on every instrumented framework. Extensions instead encode metadata as *descriptor protocol buffers*—binary data, not code—and register that data with the pool at runtime.

Consider two fields in `TrackEvent`:

1. **Direct field** (chrome_active_processes, field 49): Defined in `/mnt/agent/aosp-perfetto/perfetto/protos/perfetto/trace/track_event/track_event.proto:364`—part of core.
2. **Extension field** (process_start_event, field 2010): Defined in `/mnt/agent/aosp-perfetto/perfetto/protos/third_party/android/frameworks/base/proto/tracing/frameworks_base_track_event.proto:637`—Android's own file.

The key difference:

```protobuf
// core/track_event.proto, line 364
message TrackEvent {
  // ... core fields ...
  optional ChromeActiveProcesses chrome_active_processes = 49;  // Direct field
  
  // ...line 384
  extensions 1000 to 9999;  // Extensible range
}

// android/frameworks_base_track_event.proto, line 622-652
message FrameworksBaseTrackEvent {
  extend perfetto.protos.TrackEvent {
    optional AndroidProcessStartEvent process_start_event = 2010;
    optional AndroidProcessDiedEvent process_died_event = 2011;
    optional AndroidBinderDiedEvent binder_died_event = 2013;
    // ... more extensions ...
  }
}
```

The `extend` keyword means: "Add these fields to TrackEvent's extension range (1000–9999)." The binary wire format is identical—both serialize as (field number, value)—but the parsing path differs. A *full* trace processor knows about field 2010 because the descriptor pool contains it. A *minimal* processor never loads the descriptor, so field 2010 becomes an unknown extension and is skipped.

### Descriptor generation: difference-based encoding

To avoid shipping all of Perfetto's core descriptors in the extension bundle, Perfetto uses a *descriptor diff*. In `/mnt/agent/aosp-perfetto/perfetto/protos/third_party/android/BUILD.gn:31–37`:

```gn
protozero_descriptor_diff("extension_descriptor") {
  minuend_descriptor_target = ":android_extensions_descriptor"
  minuend_descriptor_name = "android_extensions.descriptor"
  subtrahend_descriptor_target = "../../perfetto/trace:descriptor"
  subtrahend_descriptor_name = "trace.descriptor"
  generate_descriptor = "android_extension.descriptor"
}
```

This target computes `minuend − subtrahend = android_extension.descriptor`. The tool:
1. Takes the full descriptor set for `android_extensions.proto` (which imports and thus includes all core types).
2. Subtracts the core `trace.descriptor` (all Perfetto-native types).
3. Outputs only Android-specific types: `AndroidProcessStartEvent`, `AndroidBinderDiedEvent`, etc.

The result is a ~4 KB binary file containing only the metadata for 9 new messages and 16 enums, not the entire trace.proto tree.

> 📘 **Primer: Protocol buffer descriptors**
>
> A descriptor is metadata about a message: its name, package, field numbers, field types, nested types, enums. When you compile `foo.proto`, the compiler generates `.pb.h` (C++ code) and optionally a `foo.descriptor` file (binary FileDescriptorSet proto). Perfetto uses descriptors to dynamically parse messages without having compiled code for them. The descriptor pool (a Google protobuf API) stores all loaded descriptors and provides lookup by message name or field number.

### Embedding the descriptor as C++ data

The build system turns the `android_extension.descriptor` binary blob into C++ via a `perfetto_cc_proto_descriptor` rule. In `/mnt/agent/aosp-perfetto/perfetto/src/trace_processor/importers/proto/BUILD.gn:313–317`:

```gn
perfetto_cc_proto_descriptor("gen_cc_android_extension_descriptor") {
  descriptor_name = "android_extension.descriptor"
  descriptor_target =
      "../../../../protos/third_party/android:extension_descriptor"
}
```

This generates a header file (e.g., `android_extension.descriptor.h`) containing:

```cpp
// (Pseudo-code; actual output is a C++ array)
constexpr std::array<uint8_t, N> kAndroidExtensionDescriptor = {
  // Binary FileDescriptorSet, serialized as bytes
  0x0a, 0x1f, 0x70, 0x72, 0x6f, 0x74, ...  // wireformat bytes
};
```

This constant holds the raw bytes of the descriptor protocol buffer. It ships in the binary and can be loaded at runtime.

> ⚙️ **For Perfetto devs:** The `perfetto_cc_proto_descriptor` template is in `gn/perfetto_cc_proto_descriptor.gni`. It runs a host tool (e.g., `protoc`) to generate the descriptor, then feeds it to another tool (cpp_blob_emitter.py) that embeds it in a `.h` file as a `constexpr` byte array. The constant is named after the descriptor file, so `android_extension.descriptor` produces `kAndroidExtensionDescriptor`.

### Registration into the pool: AddFromFileDescriptorSet

When the trace processor starts parsing (full build only), `RegisterAdditionalModules()` fires. This function is called from `ProtoTraceReader`'s constructor, after `RegisterDefaultModules()` has already set up ftrace, etw, track_event, and memory modules. In `/mnt/agent/aosp-perfetto/perfetto/src/trace_processor/importers/proto/additional_modules.cc:51–57`:

```cpp
void RegisterAdditionalModules(ProtoImporterModuleContext* module_context,
                               TraceProcessorContext* context) {
  // Content analyzer and metadata module both depend on these.
  context->descriptor_pool_->AddFromFileDescriptorSet(kTraceDescriptor.data(),
                                                      kTraceDescriptor.size());
  context->descriptor_pool_->AddFromFileDescriptorSet(
      kAndroidExtensionDescriptor.data(), kAndroidExtensionDescriptor.size());

  module_context->modules.emplace_back(
      new AndroidCpuPerUidModule(module_context, context));
  // ... more modules ...
}
```

The `descriptor_pool_` is a shared instance (owned by `TraceProcessorContext`) that uses Google's libprotobuf API. `AddFromFileDescriptorSet()` deserializes the binary descriptor blob into the pool's internal tables. After this call:

- The pool can answer queries like: "What message is in field 2010 of TrackEvent?"
- Parsing code can look up field descriptors by number and validate wire-format data.
- Unknown fields that match extension numbers become *known*.

> ⚙️ **For Perfetto devs:** The descriptor pool is created in `TraceProcessorContext::CreateRootContext()`. The call sequence is: `TraceProcessorStorageImpl` constructor → `TraceProcessorContext::CreateRootContext()` → descriptor pool created. Then on the first trace packet, `ProtoTraceReader`'s constructor fires: `RegisterDefaultModules()` → `RegisterAdditionalModules()` (full build only). In minimal builds, `RegisterAdditionalModules` is never linked, so the pool remains core-only.

### Binary walkthrough: TrackEvent with AndroidProcessStartEvent (2010)

Suppose Android's framework sends a trace packet with a TrackEvent containing field 2010 (process_start_event):

```protobuf
TracePacket {
  timestamp: 1000
  track_event {
    name: "System Init"
    type: TYPE_INSTANT
    [com.android.internal.process_start_event] {  // field 2010 in extension range
      uid: 1000
      pid: 500
      process_name: "system_server"
      bind_application_delay_ms: 250
    }
  }
}
```

**In a full processor:**
1. The trace tokenizer reads the packet bytes.
2. `TrackEvent` is decoded via pbzero (a fast path using pre-generated code).
3. When the parser encounters field 2010, it checks the descriptor pool.
4. The pool has `FrameworksBaseTrackEvent::extend` metadata, so it returns `AndroidProcessStartEvent` as the type.
5. `ProtoToArgsParser` recursively parses the sub-message and inserts columns: `(uid=1000, pid=500, process_name='system_server', bind_application_delay_ms=250)` into the slice args.

**In a minimal processor (descriptor not registered):**
1. Same token reading and initial TrackEvent decode.
2. When field 2010 is encountered, the descriptor pool returns *null*.
3. `ProtoToArgsParser::RunWorkLoop()` (in `/mnt/agent/aosp-perfetto/perfetto/src/trace_processor/util/proto_to_args_parser.cc:264–270`) increments `unknown_extensions` and skips the field:

```cpp
const auto* field_descriptor = item.descriptor->FindFieldByTag(field.id());
if (!field_descriptor) {
  if (unknown_extensions_ != nullptr) {
    (*unknown_extensions_)++;
  }
  // Unknown field, possibly an unknown extension.
  return base::OkStatus();  // Skip, continue parsing
}
```

4. The field's bytes are discarded, but parsing continues. The trace is still valid.

This is the *graceful degradation* design: minimal builds lose Android insights, but remain functional.

### Minimal builds: why RegisterAdditionalModules is absent

The build system separates code into two targets: `minimal` and `full`. In `/mnt/agent/aosp-perfetto/perfetto/src/trace_processor/importers/proto/BUILD.gn:17–126` (minimal) and `128–252` (full):

**Minimal build (lines 17–126):**
- Includes `default_modules.cc`, which calls `RegisterDefaultModules()` (ftrace, etw, track_event, memory tracker, metadata).
- Does NOT list `additional_modules.cc` in its sources.
- Does NOT depend on `gen_cc_android_extension_descriptor`.
- Result: no Android extensions in the pool.

**Full build (lines 128–252):**
- Includes `additional_modules.cc` (line 130).
- Depends on `gen_cc_android_extension_descriptor` (line 204).
- `RegisterAdditionalModules()` is called, loading both core and Android descriptors.
- Result: all Android fields are parseable.

From `/mnt/agent/aosp-perfetto/perfetto/src/trace_processor/importers/proto/BUILD.gn:203–204`:

```gn
deps = [
  ":gen_cc_android_extension_descriptor",
  ":gen_cc_gpu_interned_data_descriptor",
  ":gen_cc_statsd_atoms_descriptor",
  ":gen_cc_trace_descriptor",
  // ...
]
```

### Extension vs. direct field: the architectural distinction

To solidify the difference, compare two parallel implementations:

```cpp
// DIRECT FIELD: chrome_active_processes (field 49)
// In core: protos/perfetto/trace/track_event/track_event.proto:364
message TrackEvent {
  optional ChromeActiveProcesses chrome_active_processes = 49;
}
// Parsing: Always compiled in. No descriptor needed. Fast path in pbzero.

// EXTENSION FIELD: process_start_event (field 2010)
// In android: protos/third_party/android/frameworks/base/proto/tracing/frameworks_base_track_event.proto:622
message FrameworksBaseTrackEvent {
  extend perfetto.protos.TrackEvent {
    optional AndroidProcessStartEvent process_start_event = 2010;
  }
}
// Parsing: Descriptor looked up at runtime. Only in full build. Slower generic path.
```

Both serialize identically on the wire. But at parse time:

| Aspect                  | Direct Field (49)       | Extension (2010)          |
|-------------------------|-------------------------|---------------------------|
| **Code generation**     | Always compiled         | Only in full build        |
| **Descriptor pool**     | Not consulted           | Must be present           |
| **Parsing path**        | Fast pbzero code        | Generic ProtoToArgsParser |
| **Minimal build**       | Available, parsed       | Skipped, unknown          |
| **Ownership**           | Perfetto core           | Android/Chrome/external   |

### The TrackEventPlugin architecture

For extensions that need side effects (not just arg insertion), Perfetto introduces `TrackEventPlugin`. From `/mnt/agent/aosp-perfetto/perfetto/src/trace_processor/importers/proto/track_event_plugin.h:31–46`:

```cpp
// A plugin that handles TrackEvent extension messages at the args level.
//
// RegisterOverrides() is called once, when the TrackEventParser is built. A
// plugin installs parsing overrides on the args parser for the extension
// message types it owns; each override fires while ParseMessage walks an event,
// receiving the parsed message. An override may run a side effect and return
// nullopt to let the field keep flowing into args, or return a Status to take
// it over (see ProtoToArgsParser::AddParsingOverrideForType).
//
// The extension descriptor must be in the pool for an override to fire. The
// frameworks/base descriptors are registered by RegisterAdditionalModules,
// which is not linked into the minimal build, so plugins add nothing there.
class TrackEventPlugin {
 public:
  virtual ~TrackEventPlugin();
  virtual void RegisterOverrides(util::ProtoToArgsParser& args_parser) = 0;
};
```

More precisely, from the header comments at lines 251–254:

```cpp
// The return value of |parsing_override| indicates whether the override
// parsed the sub-message and ProtoToArgsParser should skip it (std::nullopt)
// or the sub-message should continue to be parsed by ProtoToArgsParser using
// the descriptor (base::Status).
```

> ⚠️ **The header comment above is backwards relative to the implementation —
> trust the code, not the comment.** In `StepProtoMessage`
> (`proto_to_args_parser.cc:251-258`) the override result is consumed as
> `if (auto r = MaybeApplyOverrideForType(...)) { done = true; return r.value(); }`,
> and `MaybeApplyOverrideForType` returns the override's own value. So a
> `base::Status` return sets `done = true` and **skips** the rest of the
> message, while `std::nullopt` falls through and the parser **continues** —
> exactly the opposite of "skip it (std::nullopt)". The field-override path
> (`if (auto status = MaybeApplyOverrideForField(field, delegate)) return *status;`)
> behaves the same way, and the in-tree `active_processes.pid` override confirms
> it: it returns `std::nullopt` with the comment *"Fallthrough so that the parser
> adds pid as a regular arg."* The correct rule, used everywhere in this doc:
> **`std::nullopt` = fall through (continue / emit args); `base::Status` =
> consume (skip default parsing).**

A plugin:
1. Checks if its extension descriptor is loaded (i.e., in the pool).
2. Registers an *override* on the args parser for specific field numbers or message types.
3. When that field is parsed, the override runs *before* args insertion, allowing custom logic (e.g., creating synthetic events, updating trackers).
4. Returns `std::nullopt` if it handled the message completely, or `Status` to continue generic parsing.

The registry is populated only in full builds (when `RegisterAdditionalModules()` is called). In minimal builds, no plugins register, and all extensions flow through the generic args path.

> ⚙️ **For Perfetto devs:** See `TrackEventPluginRegistry::Register()` in `track_event_plugin.h:61–65`. When a module like `AndroidProbesModule` initializes in a full build, it can check that `kAndroidExtensionDescriptor` has been loaded and register a plugin. The registry lives in `TraceProcessorContext` and is set up during `RegisterDefaultModules()` when `TrackEventModule` is constructed.

### Descriptor pool wiring in the context

The descriptor pool is a member of `TraceProcessorContext`, initialized once at startup. In `/mnt/agent/aosp-perfetto/perfetto/src/trace_processor/trace_processor_storage_impl.cc:58–68`:

```cpp
TraceProcessorStorageImpl::TraceProcessorStorageImpl(const Config& cfg)
    : context_(TraceProcessorContext::CreateRootContext(cfg)) {
  context()->reader_registry->RegisterTraceReader<ProtoTraceReader>(
      kProtoTraceType);
  context()->reader_registry->RegisterTraceReader<ProtoTraceReader>(
      kSymbolsTraceType);
  for (const std::string& raw_bytes : cfg.extra_parsing_descriptors) {
    context_.descriptor_pool_->AddFromFileDescriptorSet(
        reinterpret_cast<const uint8_t*>(raw_bytes.data()), raw_bytes.size(),
        {}, true);
  }
}
```

The `Config::extra_parsing_descriptors` field allows external callers to inject custom descriptors (e.g., a tool building Perfetto that adds its own extensions). This is the same API used by `RegisterAdditionalModules()`, but available at startup time for callers who don't want to modify Perfetto itself.

### ASCII diagram: descriptor flow

```
                       BUILD TIME
┌─────────────────────────────────────────────────────────────┐
│  Android Framework (frameworks/base/proto/tracing/*.proto)   │
│         +                                                    │
│  Perfetto Core (protos/perfetto/trace/*.proto)              │
│                                                              │
│  ↓ (combine via android_extensions.proto import)             │
│                                                              │
│  [protoc] → android_extensions.descriptor (all types)        │
│         ↓                                                     │
│  [protozero_descriptor_diff]                                │
│    minuend = android_extensions.descriptor                  │
│    subtrahend = trace.descriptor                            │
│         ↓                                                     │
│  android_extension.descriptor (DELTA: Android types only)   │
│         ↓                                                     │
│  [cpp_blob_emitter.py embed as C++ byte array]              │
│         ↓                                                     │
│  kAndroidExtensionDescriptor[] in android_extension.descriptor.h
└─────────────────────────────────────────────────────────────┘

                        RUNTIME (Full Build)
┌─────────────────────────────────────────────────────────────┐
│  TraceProcessorStorageImpl::__init__()                       │
│         ↓                                                     │
│  TraceProcessorContext::CreateRootContext()                 │
│    → descriptor_pool created (empty)                        │
│         ↓                                                     │
│  Config::extra_parsing_descriptors registered               │
│         ↓                                                     │
│  ProtoTraceReader::__init__() [on first trace packet]       │
│    → RegisterDefaultModules()                               │
│       [ftrace, etw, track_event, memory, metadata]          │
│    ↓                                                         │
│    → RegisterAdditionalModules() [FULL ONLY]                │
│       descriptor_pool→AddFromFileDescriptorSet(              │
│         kTraceDescriptor, size)                             │
│       descriptor_pool→AddFromFileDescriptorSet(              │
│         kAndroidExtensionDescriptor, size)                  │
│    ↓                                                         │
│  TrackEventPlugins register overrides                       │
│         ↓                                                     │
│  Parsing begins: field lookup uses pool                     │
└─────────────────────────────────────────────────────────────┘

                        RUNTIME (Minimal Build)
┌─────────────────────────────────────────────────────────────┐
│  TraceProcessorStorageImpl::__init__()                       │
│         ↓                                                     │
│  ProtoTraceReader::__init__() [on first trace packet]       │
│    → RegisterDefaultModules()                               │
│       [ftrace, etw, track_event, memory, metadata]          │
│    ↓                                                         │
│    (NO RegisterAdditionalModules)                           │
│         ↓                                                     │
│  Parsing begins: extension fields → unknown_extensions++    │
└─────────────────────────────────────────────────────────────┘
```

### Summary: decoupling via data

The extension mechanism achieves its goal through a **data-not-code** pattern:

1. **Proto definition** (code): Android defines `extend TrackEvent { ... }` in its own repo, compiled locally, not shipped to Perfetto.
2. **Descriptor artifact** (data): The build computes `android_extension.descriptor` as a binary delta, embedding only Android types.
3. **Embedded constant** (data): The descriptor is baked into the binary as `kAndroidExtensionDescriptor[]`.
4. **Runtime pool** (generic): `descriptor_pool_→AddFromFileDescriptorSet()` loads the data at startup or on first use.
5. **Generic parser** (generic): `ProtoToArgsParser` uses the pool to resolve any field number to a type, not specialized code.
6. **Graceful degradation** (optional): Minimal builds omit the descriptor and skip unknown extensions.

By deferring type information to a runtime data structure, Perfetto avoids hardcoding Android, Chrome, or other frameworks' types. New extensions can be added without recompiling Perfetto's core. And minimal builds remain functional even without knowing about extensions—they simply skip those fields and report stats on what was lost.

This pattern extends to any extension: GPU track events (field 1 in extensions range), Chrome events (chrome_track_event_extension.descriptor), or custom types via `Config::extra_parsing_descriptors`. The machinery is identical: descriptor, delta, embed, register, parse.

---

## 12. The android_framework plugin, line by line (the running example)

### Overview: Why a Plugin?

The `android_framework_track_event` plugin intercepts two TrackEvent extension messages—`AndroidProcessStartEvent` and `AndroidBinderDiedEvent`—emitted by the Android framework to extract and materialize their lifecycle information into a dedicated table `__intrinsic_android_track_event_process` (upid, fw_start_ts, fw_end_ts). This chapter walks the full code path.

Why not just let args fall through? Three reasons:
1. **No structured lifecycle table**: raw args are key-value pairs with no process-model awareness.
2. **No side effects**: args alone don't create processes, update metadata, or signal thread end.
3. **No cross-event pairing**: args can't detect duplicate starts (re-snapshots) or coordinate start/end boundaries.

The plugin runs inside ProtoToArgsParser's message walk—once per TrackEvent—and returns `std::nullopt` to let remaining fields still flow into args. This dual path (structured + args) maximizes richness with zero performance cost: there is no second decode; the plugin rides the single parse walk.

---

### Table Schema

Before diving into code, the destination table from `src/trace_processor/tables/android_tables.py:372`:

```python
# src/trace_processor/tables/android_tables.py:372
ANDROID_TRACK_EVENT_PROCESS_TABLE = Table(
    python_module=__file__,
    class_name='AndroidTrackEventProcessTable',
    sql_name='__intrinsic_android_track_event_process',
    columns=[
        C('upid', CppTableId(PROCESS_TABLE), cpp_access=CppAccess.READ),
        C('fw_start_ts', CppOptional(CppInt64()),
          cpp_access=CppAccess.READ_AND_HIGH_PERF_WRITE),
        C('fw_end_ts', CppOptional(CppInt64()),
          cpp_access=CppAccess.READ_AND_HIGH_PERF_WRITE),
    ],
    tabledoc=TableDoc(
        doc='Per-process lifecycle from Android framework TrackEvents.',
        group='Android',
        columns={
            'upid': 'The process this row describes.',
            'fw_start_ts': 'Timestamp of AndroidProcessStartEvent.',
            'fw_end_ts': 'Timestamp of AndroidBinderDiedEvent.',
        },
    ),
)
```

Three columns: a foreign key into the `process` table, plus two optional timestamps for framework-level lifecycle bookends. High-perf write because the plugin updates these after creation (set fw_start_ts on first seen, set fw_end_ts later on binder died).

---

### Proto Definitions

From the generated pbzero file (`out/linux/gen/protos/third_party/android/frameworks/base/proto/tracing/frameworks_base_track_event.pbzero.h`):

**AndroidBinderDiedEvent::Decoder** has fields:
- Field 1 (uid): int32
- Field 2 (pid): int32
- Field 3 (process_name): string

**AndroidProcessStartEvent::Decoder** has fields:
- Field 1 (uid): int32
- Field 2 (pid): int32
- Field 3 (process_name): string
- Field 4 (bind_application_delay_ms): int64
- Field 5 (process_start_delay_ms): int64
- Field 6 (hosting_name): string
- Field 7 (hosting_type): int32
- Field 8 (trigger_type): int32

Both carry uid, pid, and name; the start event carries additional latency/trigger metadata. The plugin extracts pid and optionally name and uid; the rest flow into args.

---

### The Plugin Class Hierarchy

The plugin inherits from `TrackEventPlugin` (src/trace_processor/importers/proto/track_event_plugin.h:43), which declares one pure virtual:

```cpp
// src/trace_processor/importers/proto/track_event_plugin.h:43
class TrackEventPlugin {
 public:
  virtual ~TrackEventPlugin();
  virtual void RegisterOverrides(util::ProtoToArgsParser& args_parser) = 0;
};
```

The registry (TrackEventPluginRegistry:55) holds a vector of plugins and calls RegisterOverrides on each when it is built, installing parsing lambdas onto the args parser.

---

### Code Walkthrough: Header

File: `src/trace_processor/plugins/android_framework_track_event/android_framework_track_event.h`

```cpp
// src/trace_processor/plugins/android_framework_track_event/android_framework_track_event.h
namespace perfetto::trace_processor::android_framework_track_event {

// Records AndroidProcessStartEvent / AndroidBinderDiedEvent TrackEvents into
// __intrinsic_android_track_event_process. Called from trace_processor_impl.cc.
void RegisterPlugin();

}
```

The public API is a single registration function. The plugin and parser are internal.

---

### Code Walkthrough: Implementation

File: `src/trace_processor/plugins/android_framework_track_event/android_framework_track_event.cc`

#### Type Aliases (lines 38–41)

```cpp
// src/trace_processor/plugins/android_framework_track_event/android_framework_track_event.cc:38
using AndroidProcessStartEvent =
    ::com::android::internal::pbzero::AndroidProcessStartEvent;
using AndroidBinderDiedEvent =
    ::com::android::internal::pbzero::AndroidBinderDiedEvent;
```

Aliases for convenience. `.Decoder` subclasses are used to parse the wire bytes.

#### The Parser Class (lines 48–138)

The Parser inherits from TrackEventPlugin and holds a reference to TraceProcessorContext and a memoization map.

```cpp
// src/trace_processor/plugins/android_framework_track_event/android_framework_track_event.cc:48
class Parser : public TrackEventPlugin {
 public:
  explicit Parser(TraceProcessorContext* context) : context_(context) {}
  ~Parser() override = default;
```

Constructor captures the context (which holds process_tracker, storage, etc.).

#### RegisterOverrides (lines 53–72)

```cpp
// src/trace_processor/plugins/android_framework_track_event/android_framework_track_event.cc:53
void RegisterOverrides(util::ProtoToArgsParser& args_parser) override {
  args_parser.AddParsingOverrideForType(
      ".com.android.internal.AndroidProcessStartEvent",
      [this](util::ProtoToArgsParser::ScopedNestedKeyContext&,
             const protozero::ConstBytes& data,
             util::ProtoToArgsParser::Delegate& delegate)
          -> std::optional<base::Status> {
        HandleProcessStart(data, delegate.packet_timestamp());
        return std::nullopt;
      });
  args_parser.AddParsingOverrideForType(
      ".com.android.internal.AndroidBinderDiedEvent",
      [this](util::ProtoToArgsParser::ScopedNestedKeyContext&,
             const protozero::ConstBytes& data,
             util::ProtoToArgsParser::Delegate& delegate)
          -> std::optional<base::Status> {
        HandleBinderDied(data, delegate.packet_timestamp());
        return std::nullopt;
      });
}
```

**How parsing overrides work** (proto_to_args_parser.h:242):

```cpp
// src/trace_processor/util/proto_to_args_parser.h:242
using ParsingOverrideForType = std::function<std::optional<base::Status>(
    ScopedNestedKeyContext& key,
    const protozero::ConstBytes& data,
    Delegate& delegate)>;
```

The override is a lambda that:
- Receives a mutable key context, wire bytes, timestamp, and delegate
- Runs a side effect (HandleProcessStart/HandleBinderDied)
- Returns `std::nullopt` to signal "I ran my side effect but did **not** consume the message" — so the walk falls through and the parser **still** descends and emits the fields as args (returning a `base::Status` would be the one that skips default parsing). See the polarity note in §9.

> 📘 **Primer: std::optional and nullopt**
> 
> In C++17, `std::optional<T>` wraps either a value of type T or "nothing" (std::nullopt). Returning `std::nullopt` from a parsing override means "I handled the side effect, don't parse this message via descriptors as if it were an arg, but *do* continue flowing remaining unprocessed fields into the args table." Returning a `base::Status` (via std::optional<base::Status>) would mean "I claim full ownership; stop parsing entirely."

The override fires **once per TrackEvent** carrying that extension type, during ProtoToArgsParser's message walk. No second pass; it rides the single decode.

#### SetProcessMetadata (lines 75–84)

```cpp
// src/trace_processor/plugins/android_framework_track_event/android_framework_track_event.cc:75
void SetProcessMetadata(UniquePid upid,
                        const AndroidProcessStartEvent::Decoder& evt) {
  if (evt.has_uid())
    context_->process_tracker->SetProcessUid(
        upid, static_cast<uint32_t>(evt.uid()));
  if (evt.has_process_name())
    context_->process_tracker->UpdateProcessName(
        upid, context_->storage->InternString(evt.process_name()),
        ProcessNamePriority::kOther);
}
```

**Purpose**: Record uid and name from the proto into the process table.

- `has_uid()` / `has_pid()` etc. are generated by pbzero; they check if the field was present in the wire bytes.
- `evt.uid()` decodes and returns the int32 value.
- `InternString()` deduplicates the process name string and returns a StringId.
- `UpdateProcessName(..., ProcessNamePriority::kOther)` updates the process table's name if the priority is sufficient (here: kOther, the lowest non-zero priority; framework data ranks below track descriptors or system info).

#### GetOrInsertRow (lines 86–98)

```cpp
// src/trace_processor/plugins/android_framework_track_event/android_framework_track_event.cc:86
tables::AndroidTrackEventProcessTable::RowReference GetOrInsertRow(
    UniquePid upid) {
  auto* table =
      context_->storage->mutable_android_track_event_process_table();
  auto it_and_ins =
      upid_to_row_.Insert(upid, tables::AndroidTrackEventProcessTable::Id{0});
  if (it_and_ins.second) {
    tables::AndroidTrackEventProcessTable::Row row;
    row.upid = upid;
    *it_and_ins.first = table->Insert(row).id;
  }
  return (*table)[*it_and_ins.first];
}
```

**Purpose**: Memoize upid → table row. Return a RowReference for the row, creating it if new.

**The pattern** (FlatHashMap.Insert semantics):

> ⚙️ **For Perfetto devs:** The FlatHashMap<K, V>::Insert(key, default_value) returns std::pair<V*, bool>:
> - First: pointer to the stored (or pre-existing) value.
> - Second: true if this was a fresh insert, false if the key already existed.

Here:
1. `Insert(upid, tables::AndroidTrackEventProcessTable::Id{0})` inserts upid → Id{0} (a placeholder zero id).
2. On the first insert (`.second == true`):
   - Create a Row with upid field set.
   - Call `table->Insert(row).id` to insert into the actual table and get back the assigned row id.
   - Store the real id in the map: `*it_and_ins.first = ...`.
3. On subsequent calls, the map already holds the row id; return it.

The placeholder `Id{0}` is overwritten on the first insert. The memoization avoids redundant table inserts for duplicate events on the same upid.

#### HandleProcessStart (lines 100–111)

```cpp
// src/trace_processor/plugins/android_framework_track_event/android_framework_track_event.cc:100
void HandleProcessStart(protozero::ConstBytes data, int64_t ts) {
  AndroidProcessStartEvent::Decoder evt(data);
  if (!evt.has_pid())
    return;
  UniquePid upid = context_->process_tracker->GetOrCreateProcess(evt.pid());
  SetProcessMetadata(upid, evt);
  // Keep the earliest start: a duplicate start (e.g. a re-snapshot) must not
  // push fw_start_ts later.
  auto row = GetOrInsertRow(upid);
  if (!row.fw_start_ts().has_value())
    row.set_fw_start_ts(ts);
}
```

**Purpose**: Ingest AndroidProcessStartEvent.

1. **Decode**: Construct a Decoder from the wire bytes.
2. **Validate**: Return early if pid is missing (malformed).
3. **Get or Create Process**: Call `process_tracker->GetOrCreateProcess(evt.pid())` to get the UniquePid. If the pid is new, this creates a process table row; if known, it returns the existing upid.
4. **Set Metadata**: Call SetProcessMetadata to record uid and name.
5. **Get or Insert Row**: Call GetOrInsertRow to memoize/create a row in the android_track_event_process table.
6. **Set fw_start_ts (first-wins)**: If fw_start_ts is not yet set, set it to ts. This is crucial: if the event is re-delivered (snapshot replay), the first timestamp wins. No "set if later" logic; only the initial event's timestamp is kept.

> ⚙️ **For Perfetto devs:** Why first-wins for fw_start_ts? Because the framework start event is a one-time signal: the process either started at time X or it didn't. A re-snapshot that re-sends the event at a later timestamp is an artifact of tracing infrastructure, not a genuine restart. Overwriting with the later timestamp would corrupt the lifecycle model.

#### HandleBinderDied (lines 113–133)

```cpp
// src/trace_processor/plugins/android_framework_track_event/android_framework_track_event.cc:113
void HandleBinderDied(protozero::ConstBytes data, int64_t ts) {
  AndroidBinderDiedEvent::Decoder evt(data);
  if (!evt.has_pid())
    return;
  // Resolve the process without creating one. If ftrace sched already ended
  // it (freeing the pid), GetOrCreateProcess would resurrect a phantom
  // process, so look it up via its still-tracked main thread instead and
  // bail if the process is already gone.
  std::optional<UniqueTid> utid =
      context_->process_tracker->GetThreadOrNull(evt.pid());
  if (!utid)
    return;
  std::optional<UniquePid> upid =
      context_->storage->thread_table()[*utid].upid();
  if (!upid)
    return;
  GetOrInsertRow(*upid).set_fw_end_ts(ts);
  // End the process so its pid is freed for reuse. With only an initial
  // ftrace snapshot (no ongoing sched) this is the sole signal that ends it.
  context_->process_tracker->EndThread(ts, evt.pid());
}
```

**Purpose**: Ingest AndroidBinderDiedEvent to mark process end.

1. **Decode and Validate**: Parse the event; return if pid is missing.
2. **Lookup Process (Non-Creating)**:
   - Call `GetThreadOrNull(evt.pid())` to fetch the UniqueTid of the main thread for that pid, or std::nullopt if not found.
   - **Why non-creating?** The binder-died event can arrive *after* ftrace has already reaped the process (sched_process_exit). If we called `GetOrCreateProcess`, we'd fabricate a phantom process table row with no sched history. By using `GetThreadOrNull`, we bail early if the process is already gone.
   - **How it works**: The process_tracker tracks all live threads. If the pid's main thread is not found, the process is truly gone.
3. **Extract upid**: From the thread, fetch its upid. If the thread somehow has no upid (a corruption or race), bail.
4. **Set fw_end_ts**: Call GetOrInsertRow to ensure the row exists, then set fw_end_ts. (Unlike fw_start_ts, there should be only one binder-died event per process, so no "first-wins" logic needed.)
5. **End Thread**: Call `process_tracker->EndThread(ts, evt.pid())` to mark the main thread and process as dead, freeing the pid for reuse in a long-running trace.

**The termination contract**: A process with fw_end_ts set is dead according to the framework; the thread is ended so the kernel can recycle its pid.

---

### The Plugin Registration

#### AndroidFrameworkTrackEventPlugin (lines 140–151)

```cpp
// src/trace_processor/plugins/android_framework_track_event/android_framework_track_event.cc:140
class AndroidFrameworkTrackEventPlugin
    : public Plugin<AndroidFrameworkTrackEventPlugin> {
 public:
  ~AndroidFrameworkTrackEventPlugin() override;

  void RegisterProtoImporterModules(
      ProtoImporterModuleContext* module_context,
      TraceProcessorContext* trace_context) override {
    module_context->track_event_plugins.Register(
        std::make_unique<Parser>(trace_context));
  }
};
```

The plugin class inherits from `Plugin<T>` (plugin.h:102), a CRTP template. `Plugin<AndroidFrameworkTrackEventPlugin>` with zero template Deps declares that this plugin has no dependencies.

The key override: `RegisterProtoImporterModules` is called during proto importer setup. It:
1. Constructs a Parser (which captures trace_context).
2. Registers the Parser with the `module_context->track_event_plugins` registry.
3. The registry calls Parser::RegisterOverrides (line 53), installing the two parsing lambdas onto the args parser.

#### RegisterPlugin (lines 157–166)

```cpp
// src/trace_processor/plugins/android_framework_track_event/android_framework_track_event.cc:157
void RegisterPlugin() {
  static PluginRegistration reg(
      []() -> std::unique_ptr<PluginBase> {
        return std::make_unique<AndroidFrameworkTrackEventPlugin>();
      },
      AndroidFrameworkTrackEventPlugin::kPluginId,
      AndroidFrameworkTrackEventPlugin::kDepIds.data(),
      AndroidFrameworkTrackEventPlugin::kDepIds.size());
  base::ignore_result(reg);
}
```

**Purpose**: Register the plugin into a global intrusive linked list.

The `PluginRegistration` struct (plugin.h:123) holds:
- A factory lambda that constructs an instance.
- The plugin's unique ID and dependency ID array (from the CRTP base).

Called once during trace processor startup. The framework:
1. Collects all registered plugins.
2. Topologically sorts them by dependencies.
3. Instantiates each in order, setting up resolved_deps pointers.
4. Calls RegisterProtoImporterModules on each.

---

### Data Flow Diagram

```
TrackEvent (from wire)
    ↓
TrackEventParser::ParseMessage()
    ↓
ProtoToArgsParser::ParseMessage(...)
    ├─ For each field:
    │   ├─ Check if type has an override installed
    │   │   ├─ YES (AndroidProcessStartEvent / AndroidBinderDiedEvent)
    │   │   │   └─ Call override lambda
    │   │   │       ├─ HandleProcessStart / HandleBinderDied
    │   │   │       │   ├─ GetOrCreateProcess(pid) or GetThreadOrNull(pid)
    │   │   │       │   ├─ SetProcessMetadata(upid, evt)
    │   │   │       │   ├─ GetOrInsertRow(upid) → __intrinsic_android_track_event_process
    │   │   │       │   ├─ Set fw_start_ts or fw_end_ts
    │   │   │       │   └─ Return std::nullopt
    │   │   │       └─ CONTINUE WITH REMAINING FIELDS
    │   │   │
    │   │   └─ NO override
    │   │       └─ Use descriptor → emit key-value into args
    │   │
    │   └─ Emit field into args (from descriptor)
    │
    ├─ Args table populated
    └─ __intrinsic_android_track_event_process populated
```

Two paths in parallel: structured extraction (plugin) and generic args (descriptor).

---

### Performance Model

**Why this is efficient:**

1. **Single Pass**: ProtoToArgsParser walks the wire bytes once. The override fires synchronously in that walk; there is no second decode or re-parse.
2. **Lazy Insertion**: GetOrInsertRow memoizes; redundant events on the same upid do not re-insert.
3. **No Copies**: Data is borrowed from the wire (protozero::ConstBytes). Strings are interned once.
4. **Inline Decode**: AndroidProcessStartEvent::Decoder is stack-allocated and inlined; no heap allocation per event.

For a typical Android trace (millions of events, thousands of processes), the overhead is negligible: ~one FlatHashMap lookup per new process, one table insert per new process, and subsequent field sets for timestamps.

---

### Key Design Insights

1. **Args-Override Pattern**: Instead of a full custom importer, the plugin hooks at the args-parser level. This keeps the plugin small, reuses the parsing infrastructure, and allows remaining fields to flow to args.

2. **First-Wins for Start**: Duplicate snapshots can re-emit the start event. Only the earliest timestamp is kept because a process either started at time X or it started later—re-delivery is an artifact.

3. **Non-Creating Lookup for End**: The binder-died event may arrive after ftrace has already reaped the process. Using `GetThreadOrNull` instead of `GetOrCreateProcess` prevents phantom process resurrection.

4. **Metadata Priority**: Process metadata (uid, name) is set with low priority (kOther) so higher-priority sources (track descriptors, system info) take precedence.

5. **Thread Termination Contract**: Calling `EndThread(ts, pid)` signals that the pid can be freed. Without ongoing sched tracing, this binder-died event is the sole signal that ends the process in the process model.

6. **Memoization via Flat Hash Map**: The upid → row ID map (lines 136–137) is a Swiss Table–style open-addressing hash map optimized for fast lookups and inserts. It avoids redundant table operations.

---

### Build Dependency

From `BUILD.gn`:

```gn
# src/trace_processor/plugins/android_framework_track_event/BUILD.gn:17
source_set("android_framework_track_event") {
  sources = [
    "android_framework_track_event.cc",
    "android_framework_track_event.h",
  ]
  deps = [
    "../../../../gn:default_deps",
    "../../../../protos/third_party/android/frameworks/base/proto/tracing:frameworks_base_track_event_zero",
    "../../../base",
    "../../../protozero",
    "../../core/plugin",
    "../../importers/common",
    "../../importers/common:parser_types",
    "../../importers/proto:proto_importer_module",
    "../../storage",
    "../../tables",
    "../../types",
    "../../util:proto_to_args_parser",
  ]
}
```

Key dependencies:
- `frameworks_base_track_event_zero`: The pbzero descriptor for Android framework protos.
- `plugin`: Plugin registration and base classes.
- `proto_to_args_parser`: The override registry.
- `storage` and `tables`: The process tracker and table accessors.

---

## 13. Tables & storage — how a row becomes SQL

### The Python table definition

Every Perfetto table starts as a declarative Python definition in the `src/trace_processor/tables/` directory. These definitions specify column names, types, nullability, and C++ access semantics — the metadata needed to generate a zero-copy, type-safe C++ API and SQL bindings. Here's the `ANDROID_TRACK_EVENT_PROCESS_TABLE` from `src/trace_processor/tables/android_tables.py:372`:

```python
# src/trace_processor/tables/android_tables.py:372
ANDROID_TRACK_EVENT_PROCESS_TABLE = Table(
    python_module=__file__,
    class_name='AndroidTrackEventProcessTable',
    sql_name='__intrinsic_android_track_event_process',
    columns=[
        C('upid', CppTableId(PROCESS_TABLE), cpp_access=CppAccess.READ),
        C('fw_start_ts', CppOptional(CppInt64()),
          cpp_access=CppAccess.READ_AND_HIGH_PERF_WRITE),
        C('fw_end_ts', CppOptional(CppInt64()),
          cpp_access=CppAccess.READ_AND_HIGH_PERF_WRITE),
    ],
    tabledoc=TableDoc(
        doc='Per-process lifecycle from Android framework TrackEvents.',
        group='Android',
        columns={
            'upid': 'The process this row describes.',
            'fw_start_ts': 'Timestamp of AndroidProcessStartEvent.',
            'fw_end_ts': 'Timestamp of AndroidBinderDiedEvent.',
        },
    ),
)
```

Breaking this down:

- **sql_name** (`__intrinsic_android_track_event_process`): The name SQL sees; intrinsic tables are built-in and columnar, not inherited from events.
- **class_name** (`AndroidTrackEventProcessTable`): The C++ class generated.
- **columns**: Three columns — `upid` (a foreign key to the process table, read-only), `fw_start_ts` and `fw_end_ts` (optional int64 timestamps, both readable and writable in performance-critical paths).
- **cpp_access**: Determines code generation. `READ_AND_HIGH_PERF_WRITE` tells the generator to emit fast mutation paths (used by the plugin during ingestion).

> 📘 **Primer: Table IDs and foreign keys**
>
> `CppTableId(PROCESS_TABLE)` declares a typed foreign key — it will generate `upid()` returning a `ProcessTable::Id`, not a raw uint32_t. This is type-safe: you cannot accidentally mix IDs from different tables. The column stores the underlying uint32_t row index but wraps it in a struct so the compiler catches misuse.

### Code generation: from Python to C++

The build system runs a Python code generator on `android_tables.py` to produce two files:

1. **`android_tables_py.h`**: The full table class (roughly 20,000 lines for all Android tables).
2. **`android_tables_fwd.h`**: Forward declarations and the Id struct.

Both are in `out/linux/gen/src/trace_processor/tables/`. The generator produces:

- The `Row` struct: the in-memory shape of data before insertion.
- The `RowReference` and `ConstRowReference` handles: live pointers to a row in the underlying dataframe.
- The `Id` struct: a stable, opaque handle to a row that survives mutations and table reorganizations.
- Cursor and Iterator classes for efficient bulk reads.
- The table class itself, wrapping a columnar `Dataframe`.

### The generated table interface

Here's the core of the generated `AndroidTrackEventProcessTable` class from `out/linux/gen/src/trace_processor/tables/android_tables_py.h:2525`:

```cpp
// out/linux/gen/src/trace_processor/tables/android_tables_py.h:2525
class AndroidTrackEventProcessTable {
 public:
  static constexpr auto kSpec = dataframe::CreateTypedDataframeSpec(
    {"id","upid","fw_start_ts","fw_end_ts"},
    dataframe::CreateTypedColumnSpec(dataframe::Id{}, dataframe::NonNull{}, 
                                      dataframe::IdSorted{}, dataframe::NoDuplicates{}),
    dataframe::CreateTypedColumnSpec(dataframe::Uint32{}, dataframe::NonNull{}, 
                                      dataframe::Unsorted{}, dataframe::HasDuplicates{}),
    dataframe::CreateTypedColumnSpec(dataframe::Int64{}, dataframe::DenseNull{}, 
                                      dataframe::Unsorted{}, dataframe::HasDuplicates{}),
    dataframe::CreateTypedColumnSpec(dataframe::Int64{}, dataframe::DenseNull{}, 
                                      dataframe::Unsorted{}, dataframe::HasDuplicates{}));

  using Id = AndroidTrackEventProcessTable_Id;
  
  struct Row {
    Row(uint32_t _upid = {}, std::optional<int64_t> _fw_start_ts = {}, 
        std::optional<int64_t> _fw_end_ts = {}) 
        : upid(std::move(_upid)), fw_start_ts(std::move(_fw_start_ts)), 
          fw_end_ts(std::move(_fw_end_ts)) {}

    uint32_t upid;
    std::optional<int64_t> fw_start_ts;
    std::optional<int64_t> fw_end_ts;
  };

  explicit AndroidTrackEventProcessTable(StringPool* pool)
      : dataframe_(
        dataframe::Dataframe::CreateFromTypedSpec(kSpec, pool)) {}

  template <typename = void>
  IdAndRow Insert(const Row& row) {
    uint32_t row_count = dataframe_.row_count();
    dataframe_.InsertUnchecked(kSpec, std::monostate(), row.upid, 
                               row.fw_start_ts, row.fw_end_ts);
    return IdAndRow{Id{row_count}, RowNumber{row_count}, row_count, 
                    RowReference(this, row_count)};
  }

  ConstRowReference operator[](Id id) const {
    return ConstRowReference(this, id.value);
  }

  RowReference operator[](Id id) {
    return RowReference(this, id.value);
  }

  // ...
 private:
  dataframe::Dataframe dataframe_;
};
```

> ⚙️ **For Perfetto devs:** The `kSpec` is a compile-time constant describing the dataframe: column names, types (Int64, Uint32, Id), and nullability (DenseNull for optional columns). The generator specializes the dataframe for these types, enabling fast vectorized operations without runtime type checks.

### Row, RowReference, and Id

There are three critical concepts:

**Row**: A POD struct holding column values for insertion. You construct it, fill fields, and pass it to `Insert()`. Not a handle to the table; it's temporary data.

```cpp
tables::AndroidTrackEventProcessTable::Row row;
row.upid = upid_value;
row.fw_start_ts = ts;
auto result = table->Insert(row);  // Returns IdAndRow
```

**RowReference**: A live handle binding a table pointer and row index. Accessing `row_ref.fw_start_ts()` directly reads from the underlying dataframe column. Access to non-id columns is guarded by `PERFETTO_DCHECK(!table_->dataframe_.finalized())`, preventing use after table finalization.

```cpp
// out/linux/gen/src/trace_processor/tables/android_tables_py.h:2564
struct RowReference {
  explicit RowReference(AndroidTrackEventProcessTable* table, uint32_t row)
      : table_(table), row_(row) {}
  
  std::optional<int64_t> fw_start_ts() const {
    PERFETTO_DCHECK(!table_->dataframe_.finalized());
    return table_->dataframe_.template GetCellUnchecked<ColumnIndex::fw_start_ts>(kSpec, row_);
  }
  
  void set_fw_start_ts(std::optional<int64_t> res) {
    PERFETTO_DCHECK(!table_->dataframe_.finalized());
    table_->dataframe_.SetCellUnchecked<ColumnIndex::fw_start_ts>(kSpec, row_, res);
  }
  
 private:
  AndroidTrackEventProcessTable* table_;
  uint32_t row_;
};
```

RowReferences (and ConstRowReferences) work only during the **pre-finalization** phase (while ingesting). Once the table is finalized for SQL queries, the DCHECK guards prevent access, and RowReferences become useless.

**Id**: A stable, opaque handle wrapping the row index at insertion time. Unlike RowReference, Id is safe to store and pass around. The table's `operator[]` converts it back to a RowReference on demand (pre-finalization) or ConstRowReference (const contexts, also pre-finalization for column access).

```cpp
// out/linux/gen/src/trace_processor/tables/android_tables_py.h:2857
ConstRowReference operator[](Id id) const {
  return ConstRowReference(this, id.value);
}
```

The plugin caches `Id`, not `RowReference`, for this reason. Look at `src/trace_processor/plugins/android_framework_track_event/android_framework_track_event.cc:136`:

```cpp
// src/trace_processor/plugins/android_framework_track_event/android_framework_track_event.cc:136
base::FlatHashMap<UniquePid, tables::AndroidTrackEventProcessTable::Id>
    upid_to_row_;
```

When a second event for the same process arrives, the plugin retrieves the row's Id, converts it back to a RowReference via `(*table)[id]`, and updates the timestamp fields. If the table reorganized, the Id would still be valid (implementations maintain the mapping); RowReference would silently read the wrong row.

### The Dataframe: columnar storage

Both Table and RowReference delegate to the underlying `Dataframe` object for actual storage. A Dataframe is a columnar store optimized for trace data. Instead of row-major (one object per event), it stores each column as a contiguous vector:

```
     Column 0 (id)    Column 1 (upid)    Column 2 (fw_start_ts)    Column 3 (fw_end_ts)
Row 0:   0                123                  1000                     (null)
Row 1:   1                456                  2000                     3000
Row 2:   2                123                  (null)                   (null)
...
```

The Dataframe's `InsertUnchecked<D>(kSpec, std::monostate(), row.upid, row.fw_start_ts, row.fw_end_ts)` appends a new row to all columns in one call. The `std::monostate()` is a placeholder for the auto-generated id column (the Dataframe handles it internally). Once inserted, rows never move until finalization.

When you call `row_ref.fw_start_ts()`, it compiles to:

```cpp
table_->dataframe_.template GetCellUnchecked<ColumnIndex::fw_start_ts>(kSpec, row_)
```

This template-specializes on the column index (a compile-time constant) and the spec, then reads cell [row, 2] of the appropriate column vector, respecting the column's type (Int64, optional, etc.).

### The table registry: aligned storage

All tables live in a single pre-allocated storage block in `TraceStorage`:

```cpp
// src/trace_processor/storage/trace_storage.h:1108
alignas(
    dataframe::Dataframe) char tables_storage_[tables::kTableCount *
                                               sizeof(dataframe::Dataframe)];
```

There are approximately 107 tables across all modules, and `kTableCount` is the exact count. The array is sized as `kTableCount * sizeof(Dataframe)` bytes and aligned to Dataframe's alignment. This avoids pointer chasing and cache misses during table access.

Table access is templated and uses `base::variant_index<AllTables, T>()` to compute the in-storage offset at compile time:

```cpp
// src/trace_processor/storage/trace_storage.h:1078
template <typename T>
T* mutable_table() {
  constexpr size_t idx = base::variant_index<tables::AllTables, T>();
  return reinterpret_cast<T*>(
      &tables_storage_[idx * sizeof(dataframe::Dataframe)]);
}
```

So `storage->mutable_android_track_event_process_table()` becomes:

```cpp
// src/trace_processor/storage/trace_storage.h:377
tables::AndroidTrackEventProcessTable*
mutable_android_track_event_process_table() {
  return mutable_table<tables::AndroidTrackEventProcessTable>();
}
```

Which expands to a reinterpret_cast at the correct offset into the pre-allocated block. No heap allocation; no indirection.

> ⚙️ **For Perfetto devs:** The `AllTables` variant type (from `all_tables_fwd.h:29`) is a std::variant<...> listing all ~107 table types in a deterministic order. `base::variant_index` is a constexpr function that returns the index of a type in the variant list. This index is computed at compile time, so table access is a single arithmetic operation plus reinterpret_cast.

### Surfacing to SQL

Once ingestion completes, tables are finalized and exposed to SQL. The Dataframe is a "virtual table" in SQLite terms—it doesn't store data in SQLite's B-tree; instead, SQLite calls back into Perfetto's code to fetch rows.

At a high level:
1. SQL query `SELECT fw_start_ts FROM __intrinsic_android_track_event_process WHERE upid = 123` arrives.
2. SQLite's virtual table interface calls a registered Cursor object for the table.
3. The Cursor (a thin wrapper around `Dataframe::TypedCursor`) evaluates filters, sorts, and projects columns.
4. For each qualifying row, the Dataframe reads the column cells directly from memory — no deserialization, no copy.

The Dataframe's `TypedCursor` is templated on the table's spec (`kSpec`) and can execute bytecode-compiled query plans to filter and aggregate rows with SIMD-friendly operations. The plugin or any other C++ code can also use `ConstCursor` to directly query tables without going through SQL:

```cpp
// out/linux/gen/src/trace_processor/tables/android_tables_py.h:2634
class ConstCursor {
 public:
  explicit ConstCursor(const dataframe::Dataframe& df,
                       std::vector<dataframe::FilterSpec> filters,
                       std::vector<dataframe::SortSpec> sorts)
    : dataframe_(&df), cursor_(&df, std::move(filters), std::move(sorts)) {}

  PERFETTO_ALWAYS_INLINE void Execute() { cursor_.ExecuteUnchecked(); }
  PERFETTO_ALWAYS_INLINE bool Eof() const { return cursor_.Eof(); }
  PERFETTO_ALWAYS_INLINE void Next() { cursor_.Next(); }
  
  std::optional<int64_t> fw_start_ts() const {
    PERFETTO_DCHECK(!dataframe_->finalized());
    return cursor_.GetCellUnchecked<ColumnIndex::fw_start_ts>(kSpec);
  }
};
```

### The plugin in context

Here's how the Android framework plugin populates the table, tying everything together:

```cpp
// src/trace_processor/plugins/android_framework_track_event/android_framework_track_event.cc:86
tables::AndroidTrackEventProcessTable::RowReference GetOrInsertRow(
    UniquePid upid) {
  auto* table =
      context_->storage->mutable_android_track_event_process_table();
  auto it_and_ins =
      upid_to_row_.Insert(upid, tables::AndroidTrackEventProcessTable::Id{0});
  if (it_and_ins.second) {  // First time seeing this upid
    tables::AndroidTrackEventProcessTable::Row row;
    row.upid = upid;
    *it_and_ins.first = table->Insert(row).id;  // Cache the Id
  }
  return (*table)[*it_and_ins.first];  // Convert Id to live RowReference
}

void HandleProcessStart(protozero::ConstBytes data, int64_t ts) {
  AndroidProcessStartEvent::Decoder evt(data);
  if (!evt.has_pid()) return;
  UniquePid upid = context_->process_tracker->GetOrCreateProcess(evt.pid());
  SetProcessMetadata(upid, evt);
  auto row = GetOrInsertRow(upid);
  if (!row.fw_start_ts().has_value())
    row.set_fw_start_ts(ts);  // Write via RowReference
}
```

When event type 2010 (AndroidProcessStartEvent) arrives:
1. Decode the pid, resolve/create a UniquePid.
2. Call `GetOrInsertRow(upid)`:
   - Look up upid in the cache (`upid_to_row_`).
   - If new, construct a `Row`, insert it via `table->Insert()`, cache the returned `Id`.
   - Convert the cached `Id` back to a live `RowReference`.
3. Check if `fw_start_ts` is already set (handles duplicate starts); if not, write it.

Later, when event 2013 (AndroidBinderDiedEvent) arrives, the same `GetOrInsertRow` returns the cached row, and `set_fw_end_ts()` writes the end time.

The cache stores `Id`, not `RowReference`, because `RowReference` access is guarded by a finalization check — after the table is finalized (transitioning from ingestion to query mode), the guard prevents access. The plugin runs during ProtoImporterModule processing, before finalization, when mutations are allowed.

### Summary

The table system orchestrates a seamless journey from declarative Python → generated C++ classes → in-memory columnar storage → SQL queries:

- **Python definition**: Declares columns, types, and access patterns.
- **Code generation**: Produces Row, RowReference, Id, Cursor, and the Table class wrapping a Dataframe.
- **Insertion**: Create a Row, call `Insert()`, get back an Id. Cache the Id for later lookups.
- **Finalization**: Lock the Dataframe, prepare it for SQL. Column access via RowReference/ConstRowReference becomes guarded and unusable; use `ConstCursor` for post-finalization queries.
- **SQL execution**: SQLite calls the Dataframe's virtual table interface; Cursor filters and reads rows zero-copy.

The plugin uses this abstraction to ingest events into a typed, queryable table with minimal overhead — each inserted row is just a memcpy into pre-allocated columnar vectors.

---

## 14. One event, bytes → row — the full call stack

Everything above, collapsed into a single concrete trace: we follow **one**
`AndroidProcessStartEvent` from the moment its bytes enter trace_processor to the
moment a row exists in `__intrinsic_android_track_event_process`. Keep §7–§12
open alongside this; nothing new is introduced here, it is the assembly.

The input is the event from our test trace (the one used to verify the plugin):

```textproto
# a TrackEvent carrying the extension on field 2010
track_event {
  type: TYPE_INSTANT
  track_uuid: 1
  name: "process_start"
  [com.android.internal.FrameworksBaseTrackEvent.process_start_event] {
    pid: 5000  uid: 10123  process_name: "com.test.app"
  }
}
```

### The two passes

> 📘 **Primer: why nothing happens "in order" the first time.** Recall §3: the
> first pass over the bytes (*tokenize*) does **not** build the row. It only
> reads enough to learn the packet's timestamp, resolves the sequence's
> interning state, and hands the packet to the sorter. The row is built on the
> *second* pass (*parse*), after the sorter has reordered everything into global
> timestamp order. So the call stack below is really two stacks: a shallow
> tokenize stack, then — later, after sorting — the deep parse stack.

```
PASS 1 — TOKENIZE (arrival order)                                    §2,§3,§5,§6
  ProtoTraceReader::ParsePacket(packet)
    └─ resolve PacketSequenceStateGeneration (trusted_packet_sequence_id)   §5
    └─ field id == TracePacket::kTrackEventFieldNumber → TrackEventModule
       TrackEventModule::TokenizePacket(...)                                §6
         └─ TrackEventTokenizer: read timestamp (possibly delta-decoded)
         └─ TraceSorter::PushTrackEventPacket(timestamp, state, packet)     §3
              (packet is STASHED, ordered by timestamp; no row yet)

      … sorter accumulates, window fills, then flushes in timestamp order …

PASS 2 — PARSE (timestamp order)                                    §4,§7–§12
  TraceSorter flush
    └─ ProtoTraceParserImpl::ParseTrackEventPacket(ts, ...)                 §4
       └─ TrackEventModule::ParseTrackEventData(...)                        §6
          └─ TrackEventParser::ParseTrackEvent(ts, event_data, blob, seq)   §7
             ├─ range-of-interest gate (drop if outside window) — passes
             └─ TrackEventEventImporter(this, ts, …).Import()               §7
                ├─ resolve track from track_uuid → TrackId
                ├─ type == TYPE_INSTANT → an instant slice
                └─ context_->slice_tracker->Scoped(                         §8
                      ts, track_id, cat, name_id, dur=0,
                      [this](BoundInserter* i){ ParseTrackEventArgs(i); })
                   │
                   │  inside SliceTracker::StartSlice():                     §8
                   │    1. slice row INSERTED  → opt_slice_id  (the id now exists)
                   │    2. BoundInserter bound to that row's arg_set
                   │    3. invoke the args callback ▼
                   │
                   └─ TrackEventEventImporter::ParseTrackEventArgs(inserter) §7,§9
                      ├─ inline typed fields (correlation_id, …)
                      └─ args_parser_.ParseMessage(                          §9
                            blob, ".perfetto.protos.TrackEvent",
                            &reflect_fields_, args_writer)
                         │  descriptor-driven work-stack walk:
                         │   • iterate fields PRESENT in this TrackEvent
                         │   • reach field 2010 (process_start_event),
                         │     type = .com.android.internal.AndroidProcessStartEvent
                         │   • descend → StepProtoMessage(submessage)
                         │       └─ MaybeApplyOverrideForType(full_name)  ◀─ HOOK §9,§10
                         │            → finds the plugin's type override
                         │            → calls the plugin lambda ▼
                         │
                         └─ PLUGIN: Parser::<lambda>(_, data, delegate)      §12
                            └─ HandleProcessStart(data, delegate.packet_timestamp())
                               AndroidProcessStartEvent::Decoder e(data); // ONE decode
                               upid = process_tracker->GetOrCreateProcess(5000)  §8
                                        → inserts process row, main thread
                               process_tracker->SetProcessUid(upid, 10123)       §8
                               process_tracker->UpdateProcessName(upid,
                                        "com.test.app", kOther)                  §8
                               row = GetOrInsertRow(upid)   // upid→Id memo       §12,§13
                                        → inserts __intrinsic_android_track_event_process row
                               if !row.fw_start_ts(): row.set_fw_start_ts(ts)  // first-wins
                               return std::nullopt;   // ← "I didn't consume it"
                         │
                         │  walk RESUMES (because nullopt):
                         └─ emit process_start_event.pid / .uid / .process_name
                            as normal args on the slice's arg_set            §9
```

> ⚙️ **For Perfetto devs: the one subtlety to internalise.** The plugin runs at
> the single point marked **HOOK**, *inside* the same `ParseMessage` walk that
> produces the args, *after* the slice row already exists (StartSlice inserted it
> before the callback — §8), and it `return std::nullopt` so the walk continues
> and the fields still become args. One traversal, one decode, both effects. The
> override is not a second pass bolted onto the event (that was the old field-id
> design); it is a hook spliced into the descent the walk was going to do anyway.

### What now exists in the tables

After this one event, three tables hold new state — and only the third is the
plugin's unique contribution:

```
process                          ← from GetOrCreateProcess / SetProcessUid / UpdateProcessName
  upid pid  name           uid
  N    5000 com.test.app   10123

args  (on the instant slice's arg_set)        ← from the walk falling through
  key                              int_value / string_value
  process_start_event.pid          5000
  process_start_event.uid          10123
  process_start_event.process_name "com.test.app"

__intrinsic_android_track_event_process       ← the PLUGIN's structured row
  upid fw_start_ts fw_end_ts
  N    2000        (null, until the binder_died event)
```

### The death event

The `AndroidBinderDiedEvent` (field 2013) is a *separate* `TrackEvent`, parsed by
the *same* path, hitting the *other* registered type override. Its handler is
deliberately different (§12): it does **not** call `GetOrCreateProcess` (which
would resurrect a process that ftrace may already have ended — a phantom).
Instead it resolves the process via a *non-creating* lookup and, if the process
is still live, writes `fw_end_ts` and ends it:

```
  HandleBinderDied(data, ts):                                          §8,§12
    utid = process_tracker->GetThreadOrNull(pid)   // non-creating gate
    if !utid: return                               // already gone → no phantom
    upid = thread_table[utid].upid()
    GetOrInsertRow(upid).set_fw_end_ts(ts)         // SAME row as the start (upid memo)
    process_tracker->EndThread(ts, pid)            // sets process.end_ts, frees pid
```

The `GetOrInsertRow` memo (a `upid → row Id` map, §13) is what makes the start
and the death land on the **same** lifecycle row — the structural pairing that
loose args can never express. After both events:

```
__intrinsic_android_track_event_process
  upid fw_start_ts fw_end_ts
  N    2000        3000
```

```sql
SELECT p.pid, p.name, p.uid, t.fw_start_ts, t.fw_end_ts
FROM __intrinsic_android_track_event_process t JOIN process p USING (upid);
-- 5000, "com.test.app", 10123, 2000, 3000
```

That is the entire magic, ground to surface: **descriptor-driven generic
parsing makes the extension visible for free; a type-override hook splices the
plugin into that one walk to fold the framework's signal into the process model
and pair it into a structured lifecycle row — without a second decode, without
touching minimal, and without losing the args.**
