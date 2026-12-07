# Wire specification of xblick 0.6

This page fixes every byte that a program of xblick 0.6 sends and reads. A Python and a C++ implementation that
follow it exchange data with each other and with ROS 2 Lyrical on `rmw_zenoh_cpp`. The decision behind it is
[One wire format](one-wire-format.md).

Read this page as a contract. Each rule has a number, so that a test and a review can name it. A rule marked
**choice of the spec** settles a detail that the design note leaves open. It follows the code of 0.5 where it can.
Each question of the first draft is decided. A decision is marked with its date.

Statements about `rmw_zenoh_cpp` quote its source at the tag
[0.10.8](https://github.com/ros2/rmw_zenoh/tree/0.10.8/rmw_zenoh_cpp/src/detail), as `file:line`. All files are
in `rmw_zenoh_cpp/src/detail/`. The requirement on the ROS side is `rmw_zenoh_cpp` 0.10.6 or newer.

## 1. Terms

| Term | Meaning |
| --- | --- |
| topic | a fully qualified ROS name, such as `/test/camera/color/image_raw` |
| key | the Zenoh key of a topic or a service ([section 3](#3-keys)) |
| address | a key with a suffix below it, for buffer types ([section 6](#6-buffer-types-and-their-addresses)) |
| stock node | a ROS 2 node on `rmw_zenoh_cpp` that is no program of ours |
| program of ours | a Zenoh session that declares a program record ([section 11](#11-what-stays-on-our-own-keys)) |
| PC id | the boot id of the Linux kernel, the content of `/proc/sys/kernel/random/boot_id` without the line end, as `host_id()` in `cpp/src/ring.cpp` reads it (36 characters, lowercase hex and `-`) |
| CDR | XCDR1 little endian with the 4-byte encapsulation header `00 01 00 00`, as in 0.5 |

## 2. Names and the domain

1. A topic name starts with `/` and does not end with `/`. Each part matches `[A-Za-z_][A-Za-z0-9_]*`. No part is
   empty. This is `ros.check_ros_name` and `xblick::ros::check_ros_name` of today.
2. A topic name has at most 247 characters. **Choice of the spec:** this is the limit `RMW_TOPIC_MAX_NAME_LENGTH`
   of `rmw`, which [ROS 2 by default](ros-roadmap.md#characters) states for Jazzy. Today's code does not check it.
   A program refuses a longer name when it declares the entity.
3. A stream base of ours, such as `test/camera/color`, names the topics below `/<base>`. A name with a leading `/`
   in our API is a topic. **Choice of the spec:** the API keeps this difference of 0.5.
4. The domain is the value of `--ros-domain`, else of `ROS_DOMAIN_ID`, else 0. It is an integer of 0 or more. Any
   other value ends the program with one line. This is `ros.domain_from` of today.
5. A node name is one part by rule 1. A namespace is `/` or a topic name by rule 1.

## 3. Keys

1. The key of a topic is `<domain>/<topic without the leading />/<DDS type>/<type hash>`
   (`liveliness_utils.cpp:90-96`).
2. The DDS type of `pkg/msg/Name` is `pkg::msg::dds_::Name_`. The DDS type of a service `pkg/srv/Name` is
   `pkg::srv::dds_::Name_`. This is `ros.dds_type`.
3. The type hash is `RIHS01_` and 64 lowercase hex digits ([section 8](#8-type-hashes)).
4. The key of a service is built as in rule 1, with the service's name, its DDS type and the hash of the service
   type.
5. Example: domain 0, topic `/test/camera/color/image_raw`, type `sensor_msgs/msg/Image`:
   `0/test/camera/color/image_raw/sensor_msgs::msg::dds_::Image_/RIHS01_d31d41a9a4c4bc8eae9be757b0beed306564f7526c88ea6a4588fb9582527d47`.
6. A reader of a topic subscribes to the key with `*` in place of the hash ([section 12](#12-a-different-type-hash)).
   A service, a client and a transient-local reader use the exact key. **Choice of the spec:** a transient-local
   reader is zenoh-ext's advanced subscriber, and its history queries go to the key it names. Only `/tf_static` and
   the rays of a cloud are transient local.
7. A sample's Zenoh encoding is Zenoh's default (`zenoh/bytes`). A reader ignores the encoding. The type is in the
   key. **Choice of the spec:** `rmw_zenoh` sets no encoding (`rmw_publisher_data.cpp:598-605`), and our ROS
   publishers of 0.5 set none either. The schema strings `application/cdr;<type>` and `<type>@<version>` of 0.5
   are gone from the wire.

## 4. Liveliness tokens

All parts are joined by `/`. Inside a part, every `/` of a name is written as `%` (`liveliness_utils.cpp:197`,
`ros.mangle`). The name `/` alone is written `%`.

1. Node token, 9 parts:
   `@ros2_lv/<domain>/<zid>/<node id>/<node id>/NN/<enclave>/<namespace>/<node name>`.
2. Entity token, 13 parts, or 14 with backends:
   `@ros2_lv/<domain>/<zid>/<node id>/<entity id>/<kind>/<enclave>/<namespace>/<node name>/<topic>/<DDS type>/<type hash>/<QoS>[/<backends>]`
   (`liveliness_utils.cpp:162-178`, `:517-576`).
3. `<zid>` is the session's Zenoh id in Zenoh's text form: `str(session.info.zid())` in Python,
   `zenoh::Id::to_string()` in C++ (`liveliness_utils.cpp:619`).
4. `<kind>` is `MP` (publisher), `MS` (subscription), `SS` (service) or `SC` (client).
5. `<enclave>` is `/`, so the part is `%`.
6. Ids are decimal integers. Each session has one counter that starts at 0. The first node takes 0. Every further
   node and every entity takes the next value. An entity's `<node id>` is the id of its node. This is
   `Ros.next_id` of today.
7. `<QoS>` is [section 13](#13-qos).
8. `<backends>` is `backends:` and then `<name>:<metadata>` pairs, sorted by name and joined by `;`. In each name
   and each metadata, `%` becomes `%25`, `;` becomes `%3B`, `:` becomes `%3A` and `/` becomes `%2F`
   (`liveliness_utils.cpp:102-126`, `:538-559`). A token has the 14th part only for a volatile entity of a buffer type
   ([section 6](#6-buffer-types-and-their-addresses)), as `rmw_zenoh` (`rmw_publisher_data.cpp:98-99`, `:151`).
9. The gid of an entity is XXH3-128 of its whole token key, the 14th part included. Its 16 bytes are the low 64
   bits, then the high 64 bits, each little endian (`liveliness_utils.cpp:578-585`). This is `ros.gid` and
   `cpp/include/xblick/ros_gid.hpp`.
10. A program declares its program record ([section 11](#11-what-stays-on-our-own-keys)) before its node token. Our
    readers rely on this order to tell our programs from stock nodes (`ros.Graph`).
11. An entity declares its Zenoh publisher, subscribers or queryable first and its token after them. It removes its
    token first and its Zenoh entities after it. This is `_Entity._announce` and `_Entity.close` of today.

## 5. The attachment

Every sample, every service request and every reply on a key of [section 3](#3-keys) carries an attachment. It is
ROS's 33 bytes, and on some samples our JSON object after them.

### 5.1 ROS's 33 bytes

1. Bytes 0 to 7: the sequence number, int64 little endian.
2. Bytes 8 to 15: the source time, int64 little endian, ns since the epoch (system clock).
3. Byte 16: the value 16, the length of the gid in zenoh-ext's serialisation.
4. Bytes 17 to 32: the gid, 16 bytes.
5. This is `ros.encode_attachment` and `AttachmentData::serialize_to_zbytes` (`attachment_helpers.cpp:67-73`).

What the fields hold:

6. On a sample, the gid is the gid of the publisher entity.
7. The sequence number counts the messages of one publisher entity. It starts at 1 (`rmw_publisher_data.cpp:266`).
   **Choice of the spec:** one publish call of the entity is one message. It takes the next number when it sends
   on at least one address. Every address that this call sends to gets the same number. A call that sends nowhere
   takes no number. Our frame number does not go here. `rmw_zenoh` counts every put of a buffer-aware publisher,
   so it gives two addresses of one message two numbers (`rmw_publisher_data.cpp:353-354`, `:452-453`). A reader
   on one address then sees gaps. Ours avoids them.
8. The source time is read from the clock right before the put of this sample. On a sample with our JSON object it
   is the same value as the object's `publish_ns`. **Choice of the spec:** each address takes its own reading, as
   each transport of 0.5 takes its own `publish_ns` (`FrameAttachment.now`).
9. A request carries the client's own sequence number and gid. Each request takes the next number.
10. A reply carries the request's sequence number and the request's client gid, with the reply's own time. This is
    `RosService.reply` of today. `rmw_zenoh` reads both with the same parser (`rmw_service_data.cpp:333`,
    `rmw_client_data.cpp:319`).

### 5.2 Our JSON object after the 33 bytes

1. The object starts at byte 33. It is compact JSON in UTF-8, one object, nothing after it.
2. On a sample of a topic, the object is the attachment of 0.5, unchanged. Its fields:
   - `v`, the integer 1;
   - `seq`, the frame number, the same on every topic of one frame;
   - `publish_ns`;
   - `source`, a string, empty for detections;
   - `publish_called_ns`, where 0.5 has it;
   - `zid`, on diagnostics.

   **Choice of the spec:** `v` stays 1, because the object does not change. `protocol.hpp` keeps
   `kAttachmentVersion = 1`.
3. A sample carries the object where its 0.5 sample on our key carried our attachment. These are images,
   compressed images, camera_info, clouds and their ring notes, detections and diagnostics. They are also every
   topic of a `CountedPublisher` and every sample of `xblick play` (source `play`). Other samples carry the 33
   bytes only: `/tf_static`, the rays and `/parameter_events`.
4. On a service request, the object is the query attachment of a command of 0.5:
   `{"xblick_command":1,"node":"<zid>","deadline_ns":<ns>}`. **Decided 2026-11-29:** a read of our client, such
   as `list_parameters` or `describe_parameters`, carries `{"xblick_command":1}`, without node and deadline. A
   server then knows that the reader is ours and answers `describe_parameters` with the real read-only flags. A
   request without the bytes `"xblick_command"` after the 33 bytes is a stock client's (rule 5.3.6).
5. On a reply, the object is the reply attachment of 0.5:
   `{"xblick_command":1,"zid":"<zid>","clock_ns":<ns>,"checked":[...]}`. Every rule of
   [the protocol](../concepts/protocol.md#a-commands-node-and-deadline) on these objects applies to the bytes
   after byte 33. An error reply carries no attachment, as in 0.5.
6. One function per language writes every attachment: `ros.encode_attachment(seq, source_ns, gid, tail=None)` in
   Python and `xblick::ros::encode_attachment` in C++. **Choice of the spec:** both names exist today without the
   tail.

### 5.3 What a reader does with an attachment

1. No attachment: the reader drops the sample. It writes one warning line per topic.
2. Fewer than 33 bytes, or byte 16 is not 16: the reader drops the sample. It writes one warning line per topic.
   A stock reader aborts on such a sample ([A longer attachment](ros-roadmap.md#a-longer-attachment)). Our
   publishers never send one.
3. Exactly 33 bytes: the sample is valid. It has no fields of ours. Its frame has no `seq`, no `source` and no
   publish time, as a ROS sample in 0.5.
4. More than 33 bytes, and the rest is a JSON object with `v` equal to 1: the reader takes the fields that it
   knows. It ignores the others.
5. More than 33 bytes, and the rest is no such object: **choice of the spec:** the reader keeps the sample as in
   rule 3. It writes one warning line per publisher gid. A stock reader also keeps such a sample, because it reads
   the 33 bytes only and ignores the rest (`attachment_helpers.cpp:75-81`).
6. A service applies the command rules of 5.2 rule 5 to the rest of a request. A rest without the bytes
   `"xblick_command"` belongs to another program, and the service ignores it.

## 6. Buffer types and their addresses

The rules of this section's own level are numbered 6.4 to 6.6, so that no rule shares a number with the sections
6.1 to 6.3.

4. A buffer type is a message type with an unbounded `uint8[]` field, its own or one of a type that it uses
   (`ros.BUFFER_FIELDS`). Among ROS's types these are `sensor_msgs/msg/Image`, `CompressedImage` and
   `PointCloud2`. **Choice of the spec:** our types follow the same rule. `xblick_msgs/msg/CompressedPointCloud2`
   and `xblick_msgs/msg/Rays` are buffer types. The ring notes travel on the addresses of a topic and have no key of
   their own. A transient-local entity of a buffer type uses `K` only. `rmw_zenoh` does the same
   (`rmw_publisher_data.cpp:96-99`, `rmw_subscription_data.cpp:103`). The other rules of this section hold for
   volatile entities.

With `K` the key of a topic:

| Address | Content | Who listens |
| --- | --- | --- |
| `K` | a full message | every stock reader, and our byte readers |
| `K/_buf_cpu` | a full message, CDR, the same bytes as on `K` | stock readers whose token says `backends:cpu:`, our byte readers, plain Zenoh tools |
| `K/_buf_xblick_shm/<PC id>` | a ring note for a host ring of that PC ([section 7](#7-ring-notes)) | our host ring readers on that PC |
| `K/_buf_xblick_cuda/<PC id>` | a ring note for a GPU ring of that PC | our GPU ring readers on that PC |
| `K/_buf/<gid>` | a full message, or NVIDIA's CUDA descriptor, for one reader | the reader with that gid |

`<gid>` is the reader's gid as 32 lowercase hex digits, in byte order (`buffer_endpoint_helpers.hpp:36-44`,
`:73-78`).

5. **Choice of the spec:** `<PC id>` in a ring address is the PC id of the ring's PC (section 1), the same as in the
   publisher token's `xblick:<PC id>`. It is one key chunk: `%`, `;`, `:`, `/`, `*`, `$`, `#` and `?` are written as
   `%25`, `%3B`, `%3A`, `%2F`, `%2A`, `%24`, `%23` and `%3F`. The first four are rule 4.8's escapes, so the chunk
   equals the token's metadata for every PC id without the last four characters. A boot id stays as it is. This is
   `ros.pc_chunk` and `ros::pc_chunk`. `ros.ring_address` and `ros::address_key` make the address, and an address
   without a PC id is refused.
6. **Decided 2026-11-29:** the ring addresses carry the PC id: `K/_buf_xblick_shm/<PC id>` and
   `K/_buf_xblick_cuda/<PC id>`. A publisher declares and puts on the ring addresses of its own PC only. A ring
   reader subscribes to the ring address of its own PC only. So a publisher sees only the ring readers of its PC
   (rule 6.1.6), and a reader on another PC never makes it write a ring. A relay's ring is under the relay's PC id.

### 6.1 Rules for a publisher of ours

1. It never puts on `K`.
2. It puts on an address only while Zenoh's matching status of that address says that a subscriber exists.
   **Choice of the spec:** any Zenoh subscriber counts, also one on `**`, as on our keys of 0.5. The check of 0.5
   for a subscription token (`ros.Readers`) goes away.
3. It puts bytes on `K/_buf_cpu`.
4. A discovered reader whose token's backend names are not exactly {cpu} listens only on `K` and on
   `K/_buf/<its gid>`, never on `K/_buf_cpu`. An example is a stock reader with `acceptable_buffer_backends` set,
   whose token says `backends:cuda:`. The publisher puts on `K/_buf/<gid>` for each such reader. It sends NVIDIA's
   CUDA descriptor when every condition of
   [GPU frames for ROS readers](../integrations/ros2.md#gpu-frames-for-ros-readers) holds (same PC, user and GPU),
   else the bytes (probe of 2026-11-29). A publisher decides "exactly {cpu}" by the set of names in the part, as `rmw_zenoh`
   does (`buffer_endpoint_helpers.hpp:114-118`), not by its text. A reader of the publisher's own session is no
   exception (**choice of the spec**, as C++ does).
5. Its token's 14th part is `backends:cpu:;xblick:<PC id>`, with the PC id escaped by rule 4.8. A probe of
   2026-11-29 confirmed that stock readers accept this part.
6. It writes a ring and puts a ring note only while its ring address, the one of its own PC (rule 6.6), has a
   subscriber (rule 2). This is the rule of 0.5 for the ring keys.
7. A reader whose token has no 14th part (13 parts, as Jazzy's) gets no data of a buffer type from our publishers,
   because they never put on `K`. **Decided by David.**

### 6.2 Rules for a reader of ours

1. It selects one form before it subscribes ([section 7.3](#73-how-a-reader-selects-a-form)).
2. A byte reader subscribes to `K*` and `K*/_buf_cpu`, where `K*` is the key pattern of rule 3.6. A stock
   publisher puts on `K` while it has not discovered every matched reader (`rmw_publisher_data.cpp:500-512`).
3. A host ring reader subscribes to `K*/_buf_xblick_shm/<its PC id>` only. A GPU ring reader subscribes to
   `K*/_buf_xblick_cuda/<its PC id>` only (rule 6.6).
4. A reader that takes NVIDIA's CUDA descriptors from a stock publisher subscribes to `K*` and to
   `K*/_buf/<its own gid>`. Its token's 14th part is `backends:cuda:`. This is `ros.CUDA_BACKENDS` and
   `ros_cuda.GpuReceiver` of today.
5. Every other reader of a buffer type has the 14th part `backends:cpu:`, backend names exactly {cpu}, whatever
   form it selected. A ring reader has no part of its own. A reader token of ours never names `xblick`: a stock publisher with NVIDIA's
   `cuda_buffer_backend` 0.1.2 sends a CUDA descriptor to every reader whose backends are not exactly `cpu` (probe of
   2026-11-29). A stock publisher sends a ring reader bytes on `K/_buf_cpu`
   (`rmw_publisher_data.cpp:786`, `:834-836`), which it does not read. This costs nothing on the network.
6. A reader of a type that is no buffer type has no 14th part and subscribes to `K*` only.
7. A ring reader drops a note whose `host` is not its own PC id ([section 7](#7-ring-notes)). It drops it as it
   arrives, before the note can take the place of a note of its own PC. By rule 6.6 such a note is no normal case:
   it comes from a publisher that puts it on the wrong address. The reader counts these notes (`other_pc_notes` in
   Python, `other_pc_notes()` in C++) and writes one warning line.

### 6.3 What a stock publisher does

These facts decide the rules above. They are not ours to change.

1. A stock buffer-type publisher with no discovered subscriber puts nothing (`rmw_publisher_data.cpp:295-298`).
2. It discovers subscribers by topic name, whatever their type and hash (`graph_cache.cpp:217-229`).
3. It puts on `K/_buf_cpu` for a subscriber whose backends are exactly `{cpu}`, and on `K/_buf/<gid>` for any other
   (`buffer_endpoint_helpers.hpp:114-118`, `rmw_publisher_data.cpp:834-836`).
4. While it counts more matched subscribers than it discovered, it puts the plain message on `K`
   (`rmw_publisher_data.cpp:500-512`). It counts matched subscribers by topic name and type name, with a QoS check
   (`graph_cache.cpp:867-898`).
5. Its own token always names `cpu` (`rmw_publisher_data.cpp:116-119`).
6. A plain Zenoh subscriber without a token therefore gets nothing from a stock publisher of a buffer type. From our
   publishers it gets the bytes on `K/_buf_cpu`.
7. Its sequence number counts its puts and starts at 1 at the first put (probe of 2026-11-29).


## 7. Ring notes

### 7.1 The payload

A ring note is the ring descriptor of 0.5 in CDR, unchanged. The address states its type.

| Address of a topic of type | `_buf_xblick_shm/<PC id>` | `_buf_xblick_cuda/<PC id>` |
| --- | --- | --- |
| `sensor_msgs/msg/Image` | `xblick_msgs/msg/ShmImage` | `xblick_msgs/msg/CudaImage` |
| `sensor_msgs/msg/PointCloud2` | `xblick_msgs/msg/ShmPointCloud2` | `xblick_msgs/msg/CudaPointCloud2` |

The fields, in this order (`msg.py`, `ros2_cdr_msgs.hpp`):

```
# xblick_msgs/msg/ShmImage
std_msgs/Header header
uint32 height
uint32 width
string encoding
uint8 is_bigendian
uint32 step
string host          # the PC id of the ring's PC
string segment       # the POSIX shared memory name of the host ring, /xblick-<16 hex digits>
uint32 slot          # the slot that holds the frame
uint64 seq           # the slot's sequence number after the write (ring.hpp)

# xblick_msgs/msg/CudaImage
std_msgs/Header header
uint32 height
uint32 width
string encoding
uint8 is_bigendian
uint32 step
string host
string endpoint      # the abstract Unix socket of the GPU ring, xblick-<16 hex digits>
string device_uuid   # the UUID of the ring's GPU, 32 lowercase hex digits
uint32 slot
uint64 seq

# xblick_msgs/msg/ShmPointCloud2
std_msgs/Header header
uint32 height
uint32 width
sensor_msgs/PointField[] fields
bool is_bigendian
uint32 point_step
uint32 row_step
bool is_dense
string host
string segment
uint32 slot
uint64 seq

# xblick_msgs/msg/CudaPointCloud2
std_msgs/Header header
uint32 height
uint32 width
sensor_msgs/PointField[] fields
bool is_bigendian
uint32 point_step
uint32 row_step
bool is_dense
string host
string endpoint
string device_uuid
uint32 slot
uint64 seq
```

1. The header, the size and the encoding or the fields are those of the frame.
2. The ring layouts and their handshake stay as in 0.5 (`ring.hpp`, `cuda_ring.hpp`). Their own versions stay.
3. A note has the attachment of [section 5](#5-the-attachment): ROS's 33 bytes with the publisher entity's gid
   and our JSON object. Its `seq` is the frame number.
4. One note goes out per frame and per ring address, for all ring readers of the publisher's PC together. A
   publisher with a GPU ring puts one note for its one GPU. The reader compares `device_uuid` with its own GPU.

### 7.2 Host rings and GPU rings

1. A host ring note says where the frame is in `/dev/shm`: `segment`, `slot` and `seq`.
2. A GPU ring note says where the frame is in GPU memory: `endpoint`, `device_uuid`, `slot` and `seq`.
3. A publisher writes a host ring while `K/_buf_xblick_shm/<its PC id>` has a subscriber. It writes a GPU ring
   while `K/_buf_xblick_cuda/<its PC id>` has a subscriber and it has a `cuda_device`.
4. Compressed images and the compressed clouds have no rings. They go as bytes.

### 7.3 How a reader selects a form

This restates `Subscription._choice` and `_local_choice` of `camera.py` and `Subscription::choose` of
`cpp/src/stream.cpp`. The reader takes the publishers of its topic from the publishers' tokens and the stream's info
records ([section 11](#11-what-stays-on-our-own-keys)).

1. A publisher is ours when its session declares a program record (rule 4.10). It is on this PC when its token's
   `xblick` metadata equals this reader's PC id.
2. Every info record must have the reader's kind (`image` or `points`). Else the reader stops with `ProtocolError`.
3. No publisher of ours is on this PC: the reader takes its `remote` form, `compressed` or `raw`. It stops with
   `ProtocolError` when a publisher that is no relay does not offer that form.
4. A publisher of ours is on this PC: the reader takes a ring by its `local` setting.
   - `shm`: the host ring.
   - `cuda`: the GPU ring when every such publisher offers one, else the host ring.
   - `auto` without a device: the host ring.
   - `auto` with a device: the host ring when a publisher offers no GPU ring, or when this process has no CUDA
     device. The GPU ring when every ring is on the reader's GPU, by UUID. The GPU ring, copied from GPU to GPU,
     when every ring is on a GPU that this process sees. Else the host ring.
5. Only stock publishers exist: an image reader takes `/T`, else `/T/compressed`, else `/T/compressedDepth`, the
   first that a publisher offers. A reader with a device takes NVIDIA's descriptors under the conditions of
   [GPU frames from ROS publishers](../integrations/ros2.md#gpu-frames-from-ros-publishers). A cloud reader takes
   the bytes.
6. A publisher of ours has priority over a stock publisher. The reader moves to it when it appears.
7. The reader selects again whenever a publisher comes or goes. While it moves, it reads the old and the new form
   for at most 2 s (`HANDOVER_S`).
8. A reader with `auto` holds the token `<base>/want/<PC id>/<id>` while the stream has no ring of a source on this
   PC, as in 0.5.

## 8. Type hashes

1. A type hash is RIHS01 of REP 2011: the SHA-256 of the type's description in rosidl's fixed JSON form. This is
   `ros.message_hash` and `ros.service_hash`.
2. ROS's types take ROS's hashes, those of `ros.TYPE_HASHES`. A test in the release gate compares the table with a
   Lyrical install. **Choice of the spec:** the table holds Jazzy's values today. A Lyrical install has the same
   hash for `sensor_msgs/msg/Image`. Where Lyrical differs, Lyrical's value wins.
3. Our types are in the package `xblick_msgs`. Their hash is `ros.message_hash` or `ros.service_hash` over the
   `.msg` and `.srv` texts below. A used type takes its ROS text: `std_msgs/Header`, `builtin_interfaces/Time`,
   `sensor_msgs/PointField`, and for services `service_msgs/ServiceEventInfo`. The texts of the ring notes are in
   [section 7.1](#71-the-payload).
4. **Choice of the spec:** the texts below are the definitions of 0.5 as `msg.py` reads and writes the fields. The
   version `@1` of 0.5 goes away. The hash takes its place.
5. C++ holds the hashes as constants beside `hash_of`. A test computes them in Python from the texts and compares.
   **Choice of the spec:** C++ has no implementation of RIHS01 today, and it needs none.
6. A new field of our types goes only at the end of the outermost message ([design](one-wire-format.md)). It
   changes the hash.

```
# xblick_msgs/msg/CompressedPointCloud2
std_msgs/Header header
uint32 height
uint32 width
sensor_msgs/PointField[] fields
uint32 point_step
bool is_dense
string rays
float64 range_step
string range_format
uint8[] range
string color_format
uint8[] color

# xblick_msgs/msg/Rays
string id
uint32 height
uint32 width
uint8[] directions

# xblick_msgs/srv/TorqueStep
string joint
float64 torque
float64 duration
---
bool ok
string message

# xblick_msgs/srv/CreateController
string name
string type
string config
---
bool ok
string message

# xblick_msgs/srv/GetControllerConfig
string name
---
bool ok
string message
string config

# xblick_msgs/srv/GetConfigFile
string type
string name
---
bool ok
string message
string config
```

The hashes of these texts, computed with `ros.message_hash` and `ros.service_hash` of this branch. The same
functions give ROS's hashes of `sensor_msgs/msg/PointCloud2` and `rcl_interfaces/srv/ListParameters` with ROS's
texts. Both implementations must give these values.

| Type | RIHS01 hash |
| --- | --- |
| `xblick_msgs/msg/ShmImage` | `RIHS01_1bb0d18e6867c519bba51bbdcb6c37aa98b4b73d8040e2cf95e30fa315796b1e` |
| `xblick_msgs/msg/CudaImage` | `RIHS01_f3bb3377002180bbe17396199728a4cf519b140ce721067c35b0f8b1c69563f6` |
| `xblick_msgs/msg/ShmPointCloud2` | `RIHS01_7416bea9a82942ee441c5bd24374104387c2ba9e85ac11cd69d567b934677ba2` |
| `xblick_msgs/msg/CudaPointCloud2` | `RIHS01_93413df7997edec69a7b4c292ca88af30e38381f9fb30cfb5e887e59c2b78654` |
| `xblick_msgs/msg/CompressedPointCloud2` | `RIHS01_4bf028eda97b77d5ecfa61321c5552fb02a6eb3bcf1845998d9227c5748007b1` |
| `xblick_msgs/msg/Rays` | `RIHS01_fb27c0a96089442b3cf85289402b194a7a3bd300800eca6ba0be0c8dcf904ddb` |
| `xblick_msgs/srv/TorqueStep` | `RIHS01_bec2df1879558c3293f3c801ee3a4b743a51e70f408a9daa9045092616248908` |
| `xblick_msgs/srv/CreateController` | `RIHS01_a35cb2f8fc1e2892a653c74e83be36d9995ff9cc54adba79c87271f518cfbd27` |
| `xblick_msgs/srv/GetControllerConfig` | `RIHS01_5e93a401067be8f1b67f6bffaba5189d62a727933f619978e2973ea3e3bbf8f1` |
| `xblick_msgs/srv/GetConfigFile` | `RIHS01_f72d342dc0d297c924ad249fc0dee0315aab43b39c09ef0fd91cf626e9a8eb7e` |

The ring notes need no hash on the wire, because they have no key. Their hashes are for recordings and for a later
ROS package.

Two ROS packages that a base install of ROS does not have:

- `moveit_msgs/msg/RobotState`, a controller's command. `ros.message_hash` over its text in `msgdefs.py` gives
  `RIHS01_7c516dc15713e545cb2836c5ca745fbdcfcc10de4855a41c83e6b4bf1afc3f83`. That text is moveit_msgs' branch
  `ros2`.
- `controller_manager_msgs/srv/ListControllers`, `SwitchController` and `UnloadController`.

7. **Decided 2026-11-29:** the hashes of `moveit_msgs` and `controller_manager_msgs` are computed with
   `ros.message_hash` and `ros.service_hash` from our definitions of these types (`msgdefs.py`,
   `controller_manager.py`). A container test compares them with a Lyrical install where that install has the
   package. No program of ours needs ROS at run time.

## 9. Every form of 0.5 and its place in 0.6

`<base>` is a stream base, `<camera>` a camera, `<robot>` a robot, `<world>` a simulated world, `<ctl>` a
controller `<robot>/controller/<instance>`. `K(T)` is the key of topic `T` with its type. "Own key" means a key of
[section 11](#11-what-stays-on-our-own-keys). Every key of 0.5 that this table does not name is removed.

### 9.1 Camera stream

| Key of 0.5 | Topic of 0.6 | Type | Address |
| --- | --- | --- | --- |
| `<base>/image_raw` | `/<base>/image_raw` | `sensor_msgs/msg/Image` | `K/_buf_cpu` |
| `<base>/image_raw/compressed`, JPEG or PNG | `/<base>/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` | `K/_buf_cpu` |
| `<base>/image_raw/compressed`, RVL | `/<base>/image_raw/compressedDepth` | `sensor_msgs/msg/CompressedImage` | `K/_buf_cpu` |
| `<base>/image_raw/shm/<host>` | none: a note below `/<base>/image_raw` | `xblick_msgs/msg/ShmImage` | `K(/<base>/image_raw)/_buf_xblick_shm/<PC id>` |
| `<base>/image_raw/cuda/<host>/<gpu>` | none: a note below `/<base>/image_raw` | `xblick_msgs/msg/CudaImage` | `K(/<base>/image_raw)/_buf_xblick_cuda/<PC id>` |
| `<base>/camera_info` | `/<base>/camera_info` | `sensor_msgs/msg/CameraInfo` | `K` |
| `<base>/info`, queryable | own key `<base>/info` | JSON | own key |
| `<base>/info/<host>/<id>`, token | own key `<base>/info/<host>/<id>` | token | own key |
| `<base>/want/<host>/<id>`, token | own key `<base>/want/<host>/<id>` | token | own key |

**Choice of the spec:** the stream's info record and its token stay, as the design note keeps the stream's kind
in a record of ours. The record's `v` becomes 5, because `transports` changes:

- `transports` names `compressed_depth` in place of `compressed` for a stream whose compressed form is RVL.
- A reader with `remote="compressed"` takes `compressed_depth` when the record offers no `compressed`.

### 9.2 Point cloud stream

| Key of 0.5 | Topic of 0.6 | Type | Address |
| --- | --- | --- | --- |
| `<base>/cloud` | `/<base>/cloud` | `sensor_msgs/msg/PointCloud2` | `K/_buf_cpu` |
| `<base>/cloud/compressed` | `/<base>/cloud/compressed` | `xblick_msgs/msg/CompressedPointCloud2` | `K/_buf_cpu` |
| `<base>/cloud/rays`, queryable | `/<base>/cloud/rays`, transient local | `xblick_msgs/msg/Rays` | `K` |
| `<base>/cloud/shm/<host>` | none: a note below `/<base>/cloud` | `xblick_msgs/msg/ShmPointCloud2` | `K(/<base>/cloud)/_buf_xblick_shm/<PC id>` |
| `<base>/cloud/cuda/<host>/<gpu>` | none: a note below `/<base>/cloud` | `xblick_msgs/msg/CudaPointCloud2` | `K(/<base>/cloud)/_buf_xblick_cuda/<PC id>` |
| `<base>/info` | own key `<base>/info` | JSON, kind `points` | own key |

**Choice of the spec:** the rays become a transient-local topic with a cache of 1 message. A reader gets the
current table at its start and every new table later. A reader compares the cloud's `rays` with the table's `id`,
as in 0.5. A ROS service would need a request type of its own.

### 9.3 Camera

| Key of 0.5 | Topic of 0.6 | Type |
| --- | --- | --- |
| `<camera>/tf_static` | `/tf_static`, transient local | `tf2_msgs/msg/TFMessage` |
| `<camera>/tf_static/@adv/pub/<zid>/**`, queryable | removed: the advanced publisher of `/tf_static` answers | |
| `<camera>/tf` | `/tf` | `tf2_msgs/msg/TFMessage` |
| `<camera>/imu` | `/<camera>/imu` | `sensor_msgs/msg/Imu` |
| `<camera>/diagnostics` | `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` |

**Choice of the spec:** on `/diagnostics` each `DiagnosticStatus` carries the camera's name in `hardware_id`. The
status's `name` stays the node's name. A reader of one camera's diagnostics keeps the statuses of that
`hardware_id`. The attachment's `zid` stays.

**Decided 2026-11-29:** a reader of transforms (`TransformSubscriber`, `StaticTransformSubscriber`, the pairing of
depth and colour) reads the global `/tf` and `/tf_static` and keeps every transform, as a ROS tf buffer does. Its
`camera` argument names no topic any more.

### 9.4 Node results

| Key of 0.5 | Topic of 0.6 | Type |
| --- | --- | --- |
| `<camera>/<node>/<name>` | `/<camera>/<node>/<name>` | `vision_msgs/msg/Detection2DArray`, `Detection3DArray` or `Classification` |
| `<camera>/<node>/<name>/info`, queryable | own key `<camera>/<node>/<name>/info` | JSON |
| `<camera>/<node>/overlay` | an image stream with base `<camera>/<node>/overlay` | as 9.1 |

### 9.5 Parameters

| Key of 0.5 | Topic or service of 0.6 | Type |
| --- | --- | --- |
| `<node>/<service>` for the six services, queryables | `/<node>/<service>`, a ROS service | `rcl_interfaces/srv/<Service>` |
| `parameter_events` | `/parameter_events` | `rcl_interfaces/msg/ParameterEvent` |
| `<node>/parameters`, token | removed: the `SS` tokens of the six services | |

A client of ours addresses a node by its fully qualified ROS name, `ParameterClient(session, "test/camera/yolox")`
the node `/test/camera/yolox`. A program whose node was given another name with `--ros-node` serves its parameters
under that name only. **Decided 2026-11-29.**

A service is a queryable declared complete on the service's key. A client queries with the target `ALL_COMPLETE`.
This is `RosService` and `RosClient` of today. Our caller counts the nodes of a name by the replies to
`list_parameters`, as in 0.5.

### 9.6 Robot state and simulated world

| Key of 0.5 | Topic of 0.6 | Type |
| --- | --- | --- |
| `<robot>/joint_states` | `/<robot>/joint_states` | `sensor_msgs/msg/JointState` |
| `<robot>/tf` | `/tf` | `tf2_msgs/msg/TFMessage` |
| `<robot>/odom` | `/<robot>/odom` | `nav_msgs/msg/Odometry` |
| `<robot>/wrench/<sensor>` | `/<robot>/wrench/<sensor>` | `geometry_msgs/msg/WrenchStamped` |
| `<world>/tf` | `/tf` | `tf2_msgs/msg/TFMessage` |
| `<world>/clock` | `/<world>/clock` | `rosgraph_msgs/msg/Clock` |
| `<world>/events` | own key `<world>/events` | JSON |
| `<robot>/command/joints` | `/<robot>/commanded/joints` (rule 9.10.11) | `sensor_msgs/msg/JointState` |
| `<robot>/command/tf` | `/<robot>/commanded/tf` (rule 9.10.11) | `tf2_msgs/msg/TFMessage` |

**Decided 2026-11-29:** the clock stays a topic per world, `/<world>/clock`. `--ros-clock KEY` stays. A program
with `--ros-clock <world>/clock` also sends that clock on ROS's global `/clock`, with the same payload and its own
publisher entity.

### 9.7 Controller and controller manager

| Key of 0.5 | Topic or service of 0.6 | Type |
| --- | --- | --- |
| `<ctl>/command` | `/<ctl>/command`, strict (section 9.9) | `moveit_msgs/msg/RobotState` |
| `<ctl>/status` | `/<ctl>/status` | `diagnostic_msgs/msg/DiagnosticArray` |
| `<ctl>/joint_states` | `/<ctl>/joint_states` | `sensor_msgs/msg/JointState` |
| `<ctl>/tf` | `/<ctl>/tf` | `tf2_msgs/msg/TFMessage` |
| `<ctl>/wrench/<arm>` | `/<ctl>/wrench/<arm>` | `geometry_msgs/msg/WrenchStamped` |
| `<ctl>/record` | `/<ctl>/record` | `std_msgs/msg/Float64MultiArray` |
| `<ctl>/diagnostics` | `/diagnostics`, `hardware_id` = `<ctl>` | `diagnostic_msgs/msg/DiagnosticArray` |
| `<ctl>/hands/joint_states` | `/<ctl>/hands/joint_states` | `sensor_msgs/msg/JointState` |
| `<ctl>/torque_step`, queryable | `/<ctl>/torque_step`, a ROS service (section 9.9) | `xblick_msgs/srv/TorqueStep` |
| `<robot>/controller_manager/<service>`, queryables | `/<robot>/controller_manager/<service>`, ROS services (section 9.9) | `controller_manager_msgs/srv/*`, `xblick_msgs/srv/*` |

**Choice of the spec:** `<ctl>/tf` stays a topic of its own. Its frames `<tcp>/measured`, `<tcp>/reference` and
`<tcp>/target` describe one control cycle, and on `/tf` they would clash with the robot's frames.

### 9.9 Command and control topics

**Decided 2026-11-29:** command and control topics and services that have a message type are ROS topics and
services in the format of section 3, as every other topic. The rule of 0.5 that a command key never goes to ROS
(`test_command_keys_never_go_to_ros`) ends. These are `/<ctl>/command`, the service `/<ctl>/torque_step` and the
services `/<robot>/controller_manager/<service>`. A simulated robot's echoes `/<robot>/commanded/joints` and
`/<robot>/commanded/tf` are no command topics (rule 9.10.11).

1. A reader of a command topic refuses the samples of a publisher with another type hash (rule 12.8).
2. The checks of 0.5 on a command stay as they are. A command service reads node and deadline from our object after
   the 33 bytes (rule 5.2.4) and replies with the reply object (rule 5.2.5). **Decided 2026-12-03** (review 57, m3):
   the controller manager of xblick-armarx's bridge refuses a switch, unload or create as expired when less than
   100 ms are left before its deadline right before the effect, the margin its reply needs to reach the caller in
   time. It starts no effect that it cannot answer.
3. A command sample or request without our object after the 33 bytes, as a stock node or `ros2 topic pub` sends it,
   is refused with one line. A command sample's object is that of section 9.10, which also names the cases of
   refusal. For a command service (torque step, controller manager, a node's own command services), the refusal is
   an error reply. **Decided 2026-11-29:** `CommandQuery` is a command service's by default in both languages:
   `ros_head` and `command` on, in this order, keyword-only in Python (`CommandQuery(query, zid, what, *,
   ros_head=True, command=True)`, C++ `CommandQuery(query, zid, what, ros_head = true, command = true)`). With
   `ros_head`, a request without ROS's attachment (also one with none) is refused as invalid in both languages. A
   server that executes requests without our object must say so with `command=False` (the plain mode). A queryable
   on a key of ours says `ros_head=False`. **Decided 2026-11-29:** a parameter set of a stock client is refused as
   ROS's parameter services refuse a set: a reply whose results are all unsuccessful with the reason
   `ROS_SETS_OFF`, so that `ros2 param set` shows it. The server writes one line. An option to accept such commands
   is [issue #52](https://github.com/xblick/xblick/issues/52). One function decides it in each language
   (`ros.accepts_plain_command` in Python, `ros::accepts_plain_command` in C++).
4. JSON keys without a message type, such as statuses and the control of playback, stay on our own keys
   (section 11).

### 9.10 The command object on a topic

**Decided 2026-11-29:** a sample of a command topic (rule 12.8) carries a command object, as a command service's
request does.

1. After the 33 bytes comes one JSON object that is both the object of rule 5.2.2 and a command object:
   `{"v":1,"seq":<n>,"publish_ns":<ns>,"source":"","xblick_command":1,"node":"<zid>","deadline_ns":<ns>,
   "count":<n>,"start":"<16 hex digits>","zid":"<zid>"}`. Its fields:
   - `node`: the Zenoh id of the reader's session that the command is meant for;
   - `deadline_ns`: the last moment of the command's effect, on that reader's `CLOCK_BOOTTIME`;
   - `count`: an integer of 1 or more, which counts the commands of one publisher entity (the gid in the 33 bytes)
     since its `start`, one more per command put;
   - `start`: 64 random bits that the sender draws once when it starts, as exactly 16 lowercase hex digits
     (`[0-9a-f]{16}`). **Decided 2026-11-29** (N8 of the second review): a sender started again with the same gid
     (a Zenoh configuration with a fixed `id`, and a token that the reader never saw go) has a new start, so its
     counts from 1 are taken;
   - `zid`: the Zenoh id of the sending session.

   **Choice of the spec:** the field names, types and limits are those of the service command
   ([protocol](../concepts/protocol.md#a-commands-node-and-deadline)): 64 KiB, depth 16, integers within int64,
   `true` and `1.0` no integer. `zid` has the meaning of the reply object's: the session that wrote the object.
   `count` and `start` are the new fields. `seq` holds the count too.
2. One parser reads every command object: `session.parse_command_bytes` and `parse_command_object` in C++. On a
   topic it reads the whole object with the rules of rule 1, also where the bytes `"xblick_command"` are missing.
3. A reader of a command topic refuses a sample in each of these cases, in this order. Each case has a name, which the
   refusal's reason and the one line per publisher and case carry. Every refused sample is counted (`refused` and
   `on_refused` in Python, `Subscriber::refused()` and `Subscriber::on_refused` in C++, `CommandReader::refused()`).

   - `hash`: from a publisher of another type hash (rule 12.8);
   - `stopped`: the reader takes no more commands, because its callback or application failed (rule 5);
   - `plain`: ROS's 33 bytes only, or a rest that is no object with the integer `v` 1 from its first byte;
   - `no_command`: an object without `xblick_command`, such as `{"v":1}`;
   - `malformed`: a command object that the parser refuses, of another version, or without a non-empty `node` and
     `zid`, a `deadline_ns` of 0 or more, a `count` of 1 or more and a `start` of 16 lowercase hex digits;
   - `not_target`: meant for another session's reader (`node`);
   - `unknown_publisher`: a gid that no publisher token of the topic in ROS's graph names, or an object whose `zid`
     is not that token's session;
   - `expired`: a deadline at or before the reader's clock;
   - `ahead`: a deadline more than the reader's limit ahead, 1 s by default (`max_ahead`,
     `Subscriber::max_ahead_ns`);
   - `count`: a count that is not above the last count taken from the same chain, the publisher gid and `start`, or
     one more than 2^20 above it (`MAX_COUNT_STEP`, `kTopicMaxCountStep`);
   - `busy`: the reader holds another publisher (below), checked before the count, and again right before the
     effect (rule 5).

   **Decided 2026-11-29** (C2 of the fourth review): a reader takes the commands of one publisher at a time. A
   command of any other publisher than the one that holds the reader is refused `busy`: counted, said in one line
   per publisher, and in the reader's status values as `refused/<gid>`, so that the refused sender reads it (rule 8).
   **Decided 2026-12-02** (55a): the publisher of the first command that passes every check holds the reader, the
   checks right before the effect among them (rules 4 and 5). The command reader gives the hold right before the
   effect (`RosSubscriber.hold`, `Subscriber::hold`), after `late` and `age`, and checks `busy` there once more. A
   publisher whose commands are all refused by the reader holds nothing; a command that the application refuses after
   the hold (`note_refused`) holds it all the same. A plain subscriber of the topic holds nothing unless its
   program calls `hold` before it acts. Before, the hold was given on receipt, so a command refused `late` or `age`
   held the reader; control's link gives it after its own checks too. **Decided 2026-12-03** (review 57, m1): a
   command whose publisher's token went between its receipt and `hold` is refused `unknown_publisher` there and takes
   no effect, since another publisher may hold the reader by then. **Decided 2026-12-03** (review 57, M1): control's
   link checks `busy` before its controller's call and gives the hold only when the controller accepts the command. A
   command that the controller rejects is refused `rejected` with the controller's reason, in the sender's
   `refused/<gid>`. Control's link adds these cases to those of this rule: `held`, `sim_time`, `frame`, `tcp`,
   `pose`, `joints` and `rejected`; a sender reports them as any other case. The hold ends when the holder's publisher
   token goes, or when no command of the holder took effect for 3 s (`session.COMMAND_HOLD_NS`, `kCommandHoldNs`,
   on the reader's `CLOCK_BOOTTIME`). The bound is the time a sender keeps a reader's clock fresh, 2 s (rule 7), plus the
   longest lead, 1 s: a sender that keeps sending, even across a pause of its reader's status, keeps its hold. A
   publisher that comes after a hold ended holds the reader, said in one line, and the old holder's commands are
   then refused `busy`. Two users who start the same sending program, or an old instance left running, therefore
   never have their commands interleaved. TODO(David): whether a reader option permits several named senders at
   once.

   **Choice of the spec:** the reader keeps, per publisher gid, the last count of each chain (gid, `start`) from its
   first command on; the first count of a chain is taken as it is, since a reader may start long after its sender.
   It keeps at most four chains per gid (`MAX_STARTS`, `kMaxStarts`), and drops the one taken from least recently.
   Everything it keeps of a publisher (chains, refusals, the lines said once) goes with the publisher's token. A
   count is taken only when the sample passes every case, and the token is looked at again under the same lock. The
   publisher check uses the reader's own liveliness subscriber of the topic's publisher tokens, which runs in Zenoh's
   thread, so that a token is known when it comes. A publisher declares its token before its first command (rule
   4.11).

   **Decided 2026-11-29** (N3 of the second review): the bound of 2^20 per sample taken. A sender sends only while
   it has a fresh clock of its reader, so its count runs ahead of what the reader took only by the samples dropped
   within 2 s: 2^20 is above any sender's rate times that window (500 kHz). A forged sample with a count far ahead,
   the review's 2^63-1 among them, is refused, so it cannot block the real sender for good. A forged count within
   the bound still blocks the real sender until it passes that count; rule 10 says what remains.

   **Decided 2026-11-29** (N8): an old command cannot come back through a new `start`, since its deadline has passed:
   a deadline lies at most the reader's limit ahead (`ahead`), and a sender's lead is at most 1 s.

   **Rules, not changed** (minor findings of the second review):
   - The count is used up when the sample passes the cases of this rule and its payload is then refused (rule 4), as
     the check of the payload comes after. With honest senders this changes nothing.
   - A rename of the sender's node changes its gid. Commands in flight, and commands sent before the new token
     arrives, are refused `unknown_publisher`. This fails safe; the sender learns it from the reader's status (rule 6).
   - The "said once" sets of a reader hold at most 256 entries (`MAX_SAID`, `kMaxSaid`); later publishers and cases
     are counted without a line, which is said once.
4. The payload's stamp checks of 0.5 stay as a second check: a stamp that does not advance per publisher, a
   wall-clock stamp more than `max_age` off the reader's clock. **Decided 2026-11-29** (B7 of the third review): both
   reader classes make the same checks on receipt and give each sample the same case. Python's `CommandSubscriber`
   is the reference, and C++'s `ros::CommandReader` follows it. They check in this order:
   - `payload`: the payload does not decode as `moveit_msgs/msg/RobotState`, or it holds two stamps, a joint without
     its position, a joint or frame twice, or poses without their frame. The reader goes on;
   - `age`: a stamp on the wall clock (after 2001) more than `max_age` (0.25 s) off the reader's wall clock;
   - `stale`: a stamp that is not above the last one taken from the same publisher gid. That stamp goes with the
     publisher's token.

   The decode happens in the reader, before the command reaches the application, so a payload that does not decode
   never stops the reader. Each refusal's reason names its case and publisher, `(<case>, publisher <8 hex digits>)`.
5. The deadline is checked again right before the effect: Python's `CommandSubscriber` before each callback, C++'s
   `ros::CommandReader` when the application takes the command (`take()`, `execute()`); a C++ program on a plain
   `ros::Subscriber` calls `ros::command_late(received)` before it acts. **Decided 2026-11-29** (N4 of the second
   review): a callback that raises (Python), or an application that throws in `CommandReader::execute` (C++), stops
   the reader for good, visibly. `check()` raises the error; the commands still waiting and every later one are
   refused `stopped` and counted; nothing is queued any more; the reader's status values say `commands_stopped` with
   the error (rule 6). The subscription stays, so the sender stays matched and reads the refusals of its gid. A new
   reader takes commands again.

   **Decided 2026-11-29** (B7, m1, m2 of the third review), the same in both languages:
   - Right before the effect, the deadline and the stamp's age are checked again: `late` for a deadline that has
     passed or lies too far ahead then, `age` as on receipt. Then the hold is given, or the command is refused
     `busy` (rule 3).
   - Only the application's own code stops a reader: its callback (Python) or its `run` in `execute()` (C++). The
     commands refused `stopped` are counted and in the publisher's refusals, and `on_refused` does not get them.
   - An exception of `on_refused` is caught, counted (`on_refused_errors`) and said in one line; the reader goes on.
   - At most `depth` commands wait for the application (64 by default, `COMMAND_QUEUE_DEPTH`,
     `kCommandQueueDepth`). A command that finds the queue full drops the oldest waiting command, which is refused
     `overrun`, and waits itself. A controller then acts on the newest target, never on a stale one while newer ones
     are refused.
   - Closing (Python `close()`) or destroying (C++) a reader refuses the commands still waiting as `closed`: counted,
     one line, not given to `on_refused`. No callback runs after the C++ destructor; a refusal that runs in Zenoh's
     thread meanwhile finds the subscriber cleared under a lock, and the subscriber is freed after that.
   - One executor at a time: C++ `execute()` from two threads runs one command after the other, in arrival order;
     `run` must not call `execute()` (refused with `RosError`). A program that takes with `take()` runs the command
     itself and takes from one thread.

   **Decided 2026-11-29** (m-a of the fourth review): one command reader of a topic per session. Two in one session
   would both take every command, since they share the session that the commands name. A second reader of the topic
   is refused when it is made (`RosError`, one line) while the first takes commands; a reader that stopped and was
   not closed does not count (`Ros.check_command_reader`, `Ros::enter_command_reader`). The rule is that of the
   command reader classes, Python's `CommandSubscriber` and C++'s `ros::CommandReader`; a plain subscriber of the
   topic, such as a tap that looks at the commands, does not count.
6. A sample of a command topic that passes reaches the callback with its command object (`Sample.command` in
   Python, `Received::command` in C++). **Decided 2026-11-29** (N3): the reader's values in its controller's status,
   besides the clock of rule 7: per publisher gid that it refused, `refused/<gid as 32 lowercase hex digits>` with
   the value `<count> <last case>`, and `commands_stopped` with the error once it stopped. Only a publisher that a
   token of the command topic announces gets an entry, 16 at most: first those with a command taken within the last
   2 s (`RECENT_TAKEN_S`, `kRecentTaken`), then those refused last. The refusals of gids that no token names are one
   total, `refused/unannounced` with the value `<count> <last case>` (review 3, m3 and m5). Python's
   `ControllerPublisher.status` adds the values of the session's command readers of its command topic
   (`Ros.command_status`); C++ takes them from `CommandReader::status_values()`. While one reader of the topic in a
   session takes commands, only the readers that take them give values. A reader that stopped and was not closed
   then adds nothing, and only when every reader stopped do their values go into the status (m4). A sender keeps the
   values per reader session. It reports those of the reader it is bound to (rule 8): its own gid's value
   (`refused_by_reader`: `<count> <case> (reader session <zid>)`, one warning line per reader and case)
   and `refused/unannounced` (`refused_unannounced`). A `not_target` of another reader is that
   reader's normal case, and the sender says no line for it (review 3, B2).

   **Decided 2026-12-07** (decision 123): the reader's values also name the publishers it knows,
   `command_publishers` with the gids of the topic's publisher tokens it has, as 32 lowercase hex digits each,
   space-separated, the last announced first, 16 at most (`""` for none). A sender's `ready()` waits until a command
   can go out (rule 8) and its own gid is in that value of the reader it would send to, so that its first command is
   not refused `unknown_publisher`. This is one wait at the start; the commands themselves stay without an
   acknowledgement. A sender reports it as `known_by_reader` (`True`, `False`, or `None` when the reader's status has
   no `command_publishers`). Against such a reader `ready()` is true once a command can go out, as before, with one
   warning line per reader session. When 16 or more other publishers were announced after the sender and are still
   there, the sender is not in the value and `ready()` times out although the reader knows it; this fails safe. A
   sender forgets a session's value when a subscription token of that session comes or goes, so a reader made again
   in the same session is not taken for the old one. Tokens and statuses come on separate paths: a status of the old
   reader still on its way when the new reader's token came counts again, so a first command may then still be
   refused `unknown_publisher` (fails safe, as before decision 123). **Decided 2026-12-07** (decision 131): every
   reader gives the value in the same form and place, after the `refused/<gid>` values and before
   `refused/unannounced`: Python's (`RosSubscriber.status_values`), C++'s (`Subscriber::status_values()`, so
   `CommandReader::status_values()`) and control's link (`CommandReader::statusValues`). Both senders wait for it:
   Python's `CommandSender.ready()` and C++'s `CommandSender::ready()`, which reports it as `known_by_reader()`
   (none for a reader without the value). A reader without it is one of an older version.
7. The sender learns the reader's clock from the controller's status. **Choice of the spec:** a command reader's
   program puts two values into each status on `/<X>/status`, the status topic of the command topic
   `/<X>/command`: `zid`, the reader's session, and `clock_ns`, its `CLOCK_BOOTTIME` when the status is put
   (`ros.clock_values`, `ros::clock_values`). Python's `ControllerPublisher.status` adds them only while a command
   reader of its command topic in its session takes commands (`Ros.takes_commands`); C++ adds them with
   `CommandReader::status_values()`, also only while the reader takes commands (review 3, B1). A stopped reader
   therefore gives no clock: no sender sends to it, and it does not count among several readers' clocks (rule 8),
   so a stopped simulation's controller beside a working robot's leaves one clock. **Decided 2026-12-02** (56a): a
   status without `zid` and `clock_ns` from an announced publisher of the status topic still tells the senders
   about the reader of that publisher's token session: `commands_stopped`, and each sender's own `refused/<gid>`. A
   program that holds back every command for a while leaves out the clock (control's link while another node's
   status is on the key, case `held`), and its senders learn the refusal at once. They take no clock from such a
   status, so they send nothing once their last clock is 2 s old. A sender keeps, per
   reader session, the offsets `clock_ns` minus its own `CLOCK_BOOTTIME` when the status came, for 2 s
   (`CLOCK_FRESH_S`, `kClockFresh`), and makes the deadline with the largest of them: `now + lead + offset`. Each
   offset is at most the true offset, because the status was stamped before it came, so the deadline is early,
   never late, but for the clocks' rate difference over 2 s (1 ms at 0.05 %). The default lead is 0.25 s
   (`MAX_COMMAND_AGE`). A clock of which no status came for 2 s is forgotten. **Decided 2026-11-29** (m-c of the
   fourth review): the 2 s are measured on `CLOCK_BOOTTIME`, the deadline's clock, which goes on during a suspend, so
   that a status from before a suspend is no fresh clock after it.

   **Decided 2026-11-29** (N2 of the second review): a sender takes a clock only from a status whose publisher is
   announced in ROS's graph on that status topic with the session that the status names: the gid of the sample's
   33 bytes is named by a publisher token of the status topic, and that token's zid equals the status's `zid`. Any
   other status (a raw put, `xblick play` of a recorded status, a publisher of another session that names a zid
   not its own) is ignored, counted (`ignored_statuses`) and said in one line per publisher. **Rule, not changed:**
   the status must therefore come from the command reader's own session. A bridge that publishes the status from
   another process gives a clock of its own session, and every command is refused `not_target`; this fails safe.
8. A sender does not send, counts the command in `unsent` and writes one warning line at most every 5 s
   (`UNSENT_LINE_S`, `kUnsentLine`) with the number of commands not sent, in each of these cases:
   - no subscriber is matched (Zenoh's matching status). The reason says what the session knows (m-d of the fourth
     review): connected to no router and no peer (its link or its router is down), else no reader on its ROS domain
     reachable (the controller is not up, or another `ROS_DOMAIN_ID`);
   - no reader's clock came within 2 s;
   - the clocks of more than one reader came and the sender names none (`node`, `target`);
   - the sender names no reader, is bound to none, and has seen the clocks of two readers fresh at once: it never
     binds by itself, also when one of them goes later (below);
   - its binding ended (below): the bound reader's subscription token went, its status said `commands_stopped`, or
     it refused this sender's commands as `busy`;
   - the target reader's status says `commands_stopped`: the sender forgets that reader's clock at once and names
     the reader's reason (review 3, B2);
   - the target's session announces no subscription to the command topic in ROS's graph: no subscription token of
     the topic has the zid of the target's clock (`CommandSender.reader()` in Python, `CommandSender::target()` in
     C++). Zenoh's matching counts any subscriber, a recorder, a tap or `ros2 topic echo` among them, so it alone is
     no reader. When the reader's token goes, the next command is not sent (review 3, B1);
   - the deadline is out of range (below 0 or above int64);
   - the put found no subscriber in that instant.

   `send()` and `put()` do not raise for these. **Decided 2026-11-29** (N2): they say
   it: Python's `CommandPublisher.send()` returns None in place of the stamp, `CommandSender.put()` and C++'s
   `CommandSender::put()` return false, and the sender's status names the reason of the last unsent command
   (`last_unsent`). `sent` counts only the commands that went to a subscriber. **Decided 2026-11-29:** with two
   readers' clocks and no named one, nothing is sent.

   **Decided 2026-11-29** (C1 of the fourth review): a sender is bound to one reader session, as a playback pins
   its reader (section 15.1 rule 2). A sender that names a reader (`node`, `target`) is bound to it from the start;
   one that names none is bound to the reader its first command went to, the one whose clock was fresh then. It
   never moves to another session by itself. Once its first command went out, the binding ends for good when that
   reader's subscription token goes (the reader closed, or its program ended or restarted), when the reader's status
   says `commands_stopped`, or when the reader refuses this sender's commands as `busy` (rule 3). Each ending is said
   in one line, and every later command is not sent, with a reason that names the bound session and its node and
   says how to go on: a new sender that names the reader meant, or `rebind(node)` (Python `CommandSender.rebind`,
   `CommandPublisher.rebind`; C++ `CommandSender::rebind`), which the application calls on purpose. A clock that is
   not fresh holds the commands back only while it lasts: the reader's token is still there, so it is the same
   reader. The sender reports the binding: `bound`, `bound_node`, `binding_ended` in Python's `status()`, and
   `bound()`, `bound_node()`, `binding_ended()` in C++. Before the first command, the rule above holds: two readers'
   clocks and no node named send nothing. A sender that names no reader and has seen two readers' clocks fresh at once
   never binds by itself, also when one of them goes later: a simulation that ends beside the robot's controller then
   does not hand the stream to the robot. TODO(David): whether a softer rule is added, by which a sender moves to a
   reader of the same fully qualified node name after the old one's token went, with a warning line. The code has
   one place for it (`CommandSender._successor`, `CommandSender::State::successor`).
9. Delivery stays as in 0.5: the newest value, dropped when the network is full (keep last 1, congestion control
   drop). One warning line names the readers' nodes when more than one reader announces a subscription to the
   command topic (their tokens), once per set of readers. The sender's status (`CommandPublisher.status()`,
   `CommandSender`) gives `matched`, the readers, `sent`, `unsent`, the last reason, its `start`,
   `ignored_statuses` and `refused_by_reader`. Two threads may send at once: the count and the put of one command go
   together under one lock, so the counts go out in order.
10. The object gives no authentication. Any program on the network can read a sender's samples, copy its gid,
    session id and start, and put commands that a reader takes, with a count above the sender's, at most 2^20 above
    it. Such a count also makes the real sender's later commands fail the `count` case until it passes that count;
    the reader's status says so and the sender sees it (`refused_by_reader`). A forged sample with another start is
    taken as a chain of its own and blocks nobody. A forged status can likewise give a second clock, which stops the
    sender while it names no reader, or a fake one, which makes deadlines up to the reader's limit later. The object
    stops what is stale, repeated, meant for another reader, or not announced in ROS's graph.
11. **Decided 2026-12-05** (decision 29 (a)): a simulation publishes what it told its own controller on
    `/<robot>/commanded/joints` and `/<robot>/commanded/tf` (`topics.commanded`, C++ `protocol::kCommanded`), without
    a command object. These names have no part `command`, so they are no command topics: plain data that every
    reader takes and that `xblick play` plays unasked (section 15.1 rule 2). The core has no special case for
    them. In 0.5 they were `<robot>/command/joints` and `<robot>/command/tf`; `xblick play` plays a 0.5 recording's
    channels of those names on the new topics (section 15.1).
12. A recording holds the payloads of a command topic, not their objects. **Decided 2026-11-30:** `xblick play`
    plays a confirmed command channel as every other channel, the recorded payload as a plain sample without a
    command object (section 15.1 rule 2). A stock ROS reader takes it, and a command reader of ours refuses it
    (`no_command`). A recorded `/<X>/status` plays as it was recorded, with `zid` and `clock_ns`. A sender ignores it
    by rule 7, because the player's session publishes it and the status names another session. An intended replay to
    a controller of ours is not part of 0.6 (GitHub issue #55).

## 10. RVL depth

1. A 16-bit depth stream with the codec RVL publishes its compressed frames on `/<base>/image_raw/compressedDepth`,
   image_transport's topic of the `compressedDepth` plugin.
2. The type is `sensor_msgs/msg/CompressedImage`. The `format` is `<encoding>; compressedDepth rvl`, such as
   `16UC1; compressedDepth rvl`.
3. The `data` is the plugin's 12-byte ConfigHeader (int32 format 0, float32 depthParam 0 and 0), then uint32 width
   and height, then the RVL words (`cpp/include/xblick/rvl.hpp:6-12`).
4. These are the bytes of 0.5. Only the topic changes. A probe of 2026-11-29 compared them with a stock
   `compressedDepth rvl` message: the bytes after the header and the sizes are equal. Only `depthParam[0]` differs
   (stock -1.104, ours 0), and a reader ignores it for `16UC1`.
5. A stream with the codec PNG for 16-bit images stays on `/<base>/image_raw/compressed`.

6. **Decided 2026-11-29:** the design note's size comparison does not take place. The RVL message of 0.5 is
   already the plugin's message, byte for byte, so nothing differs but the topic.

## 11. What stays on our own keys

1. **Decided 2026-11-29:** every key of ours starts with `xblick/<domain>/`, `<domain>` as in rule 2.4. Two setups
   on two ROS domains then do not see each other's records and statuses. A key of 0.5 that starts with `xblick/`
   takes `xblick/<domain>/` in place of `xblick/`. Every other key of ours of 0.5 takes `xblick/<domain>/` before it.
2. Our own keys have no type hash. A program reads and writes them as in 0.5, the prefix aside.
3. JSON keys without a message type, such as statuses and the control of playback, are keys of this section.

| Key | Kind | Content |
| --- | --- | --- |
| `xblick/<domain>/sessions/<zid>/program` | liveliness token and queryable | the program record, JSON, `v` 1 ([protocol](../concepts/protocol.md#every-program-declares-itself)) |
| `xblick/<domain>/<base>/info` | queryable | the stream's info record, JSON, `v` 5 (section 9.1) |
| `xblick/<domain>/<base>/info/<PC id>/<id>` | liveliness token | a stream publisher, `<id>` 16 hex digits |
| `xblick/<domain>/<base>/want/<PC id>/<id>` | liveliness token | a reader that wants a ring on that PC |
| `xblick/<domain>/<camera>/<node>/<name>/info` | queryable | the detections' info record, JSON |
| `xblick/<domain>/<topic without the leading />/sent/<gid>` | queryable | a blocking publisher entity's count, JSON, `v` 1 |
| `xblick/<domain>/<name>/sent` | queryable | a blocking publisher's count on a key of ours (JSON samples), JSON, `v` 1 |
| `xblick/<domain>/<world>/events` | samples | task events, JSON, `v` 1 |
| `xblick/<domain>/<name>/control` | samples and queryable | the record and play node's commands, text or JSON |
| `xblick/<domain>/<name>/status` | samples and queryable | its status, JSON |

A blocking publisher answers its count per publisher entity, as several publishers share one topic (a robot's
transforms, a world's bodies and a camera's pose on `/tf`). `<gid>` is the entity's gid as 32 lowercase hex digits in
byte order, as in `K/_buf/<gid>` (section 6), and the gid that the entity's samples carry in ROS's 33 bytes. The record
is `{"v":1,"key":"<topic without the leading />","gid":"<gid>","sent":<samples put>,"seq":<our seq of the last
one>,"matched":<a reader is known>}`. A publisher on a key of ours has no gid: its record has no `gid` and its key ends
in `/sent`. A recorder asks `xblick/<domain>/<pattern>/sent/**` and checks each publisher's samples, told apart by the
gid in their attachment, against that publisher's count. A rename of the node changes its entities' gids, and the
count's key and record follow it. **Choice of the spec:** `v` stays 1, because the key changed and no reader of 0.5
asks it.

In the tables of sections 9 and 15.1, "own key `X`" is the key `xblick/<domain>/X` of this section.

The rings keep their names of 0.5 (`random_name` in `cpp/src/ring.cpp`). A host ring's segment in `/dev/shm` is
`/xblick-<16 hex digits>`. A GPU ring's endpoint, an abstract Unix socket, is `xblick-<16 hex digits>`.

## 12. A different type hash

1. A reader of a topic subscribes with `*` in place of the hash (rule 3.6). It also subscribes to its addresses
   below that pattern.
2. A reader takes the publisher's hash from the key of each sample. It is the chunk right after the DDS type, which
   is the only chunk that contains `::`.
3. Equal hash: the reader takes the sample.
4. A different hash, not strict: the reader writes one warning line per publisher gid. The line names the topic,
   both hashes and the publisher's node, if its token is known. The reader decodes the sample.
5. A sample of a different hash that does not decode stops the reader. `latest()` raises an error that names the
   topic and both hashes. **Choice of the spec:** a decoding error of a sample with the equal hash keeps the
   behaviour of 0.5: one line, and the reader goes on.
6. Strict: the reader drops the first sample of a different hash and stops. `latest()` raises `ProtocolError` with
   the topic and both hashes.
7. The strict option: `strict_hash=True` on every subscriber in Python, `SubscriberOptions::strict_hash` in C++,
   and `--strict-hash` on the command line, which sets it for every reader of the program. The option does
   not change a command reader (rule 8). Such a reader refuses the samples of a publisher of another hash and does
   not stop.
8. A reader of a command topic refuses every sample of a publisher with a different hash, with one line per
   publisher, and counts them (`refused` and `on_refused` of the Python readers, `Subscriber::refused()` in C++). It
   goes on with the samples of the publishers with the equal hash: a stray publisher cannot switch off a robot's
   command intake. A command topic has a part `command` (`ros.commanding`): `/<ctl>/command` (section 9.9); a
   simulated robot's echoes below a part `commanded` are none (rule 9.10.11). **Decided 2026-11-29.** The refusals
   of the command object (section 9.10) are counted per publisher in the same way, and a refused publisher never
   stops the reader. The refusals of a publisher of another hash are case `hash` in the reader's status values (rule
   9.10.6). Only a failed callback or application stops a reader's command intake (rule 9.10.5).
9. Services and clients use the exact key. A different hash reaches nothing. This holds for every service,
   among them the commands `set_parameters`, `set_parameters_atomically`, `torque_step`, `switch_controller`,
   `unload_controller` and `create_controller`.
10. A stock subscriber subscribes to the exact key. It gets nothing from a publisher with another hash.

## 13. QoS

### 13.1 The QoS part of a token

The QoS part is `<reliability>:<durability>:<history>,<depth>:<deadline sec>,<deadline nsec>:<lifespan sec>,<lifespan nsec>:<liveliness>,<lease sec>,<lease nsec>`
(`liveliness_utils.cpp:358-419`). A field is empty when it equals `rmw_zenoh`'s default: reliable (1), volatile
(2), keep last (1), depth 42, infinite durations, automatic liveliness (`qos.cpp:25-27`, `:40-46`). This is
`ros.Qos.key`.

### 13.2 Defaults by kind of data

| Endpoint | Reliability | Durability | History, depth | QoS part |
| --- | --- | --- | --- | --- |
| publishers and readers of images, compressed images, camera_info, clouds, detections, imu, diagnostics, robot state, `/clock`, and every other topic | reliable | volatile | keep last 1 | `::,1:,:,:,,` |
| `/tf`, publisher and reader | reliable | volatile | keep last 100 | `::,100:,:,:,,` |
| `/tf_static`, publisher | reliable | transient local | keep last 1 | `:1:,1:,:,:,,` |
| `/tf_static`, reader | reliable | transient local | keep last 100 | `:1:,100:,:,:,,` |
| `/<base>/cloud/rays`, publisher and reader | reliable | transient local | keep last 1 | `:1:,1:,:,:,,` |
| services, clients, `/parameter_events` | reliable | volatile | keep last 1000 | `::,1000:,:,:,,` |

These are `STREAM_QOS`, `TF_QOS`, `TF_STATIC_QOS`, `TF_STATIC_READ_QOS` and `PARAMETERS_QOS` of `ros.py`.

### 13.3 The two settings

1. Queue depth of a reader: the depth of its keep-last history. The reader keeps that many newest samples. Its token
   states the depth. The default is that of 13.2. A stream reader (images, clouds) takes it as `queue_depth`, an
   integer of 1 or more: `SubscriberOptions::queue_depth` and `CloudSubscriberOptions::queue_depth` in C++,
   `ros.stream_qos(queue_depth)` for the token and `ros.SampleQueue` for the queue in Python
   (`xblick-cpp-probe --queue-depth N`). With a depth above 1, `latest(consume=True)` hands out the queued frames
   oldest first, each once. A frame pushed out of the queue before it was taken counts as overwritten.
   `latest(consume=False)` is the newest frame. The default 1 is the behaviour of 0.5: the newest frame only.
2. Blocking: a publisher or a reader with this setting is reliable with keep-all history. Its token states history
   2 and the depth as given. A blocking publisher answers its count on the keys `sent` of section 11, one per
   publisher entity.
3. **Decided 2026-11-29:** the setting keeps its name of 0.5, `blocking`. The design note's "reliable" is this
   setting.
4. A camera's image and cloud publishers refuse the setting. A camera never waits for a slow reader.
   **Decided 2026-11-29:** the one exception is playback. `xblick play` publishes a recording's images with
   `CameraPublisher(blocking=True)` as in 0.5, so that a reader at another pace than the wall clock, such as a
   recorder, gets every frame. Its ring addresses still drop.

### 13.4 Zenoh options from the QoS

1. Reliable: Zenoh reliability `RELIABLE`. Best effort: `BEST_EFFORT`.
2. Congestion control `BLOCK` for reliable with keep all. `DROP` for everything else.
3. This is `rmw_zenoh`'s mapping (`rmw_publisher_data.cpp:943-952`) and `ros._reliability` and `ros._congestion`.
4. A transient-local publisher is zenoh-ext's advanced publisher with a cache of `depth` samples and publisher
   detection. Reliable, it also has sample-miss detection with a sporadic heartbeat of 500 ms
   (`rmw_publisher_data.cpp:925-941`).
5. A transient-local reader is zenoh-ext's advanced subscriber with history (late publishers detected, at most
   `depth` samples), subscriber detection, and for reliable the recovery by heartbeat
   (`rmw_subscription_data.cpp:374-390`).
6. Each endpoint's token states the QoS that its Zenoh entity uses.

## 14. Topics at run time

1. A program declares and removes publishers, subscribers, services and clients at any time. Each is one token
   (rules 4.2 and 4.11).
2. Every entity belongs to the program's node. A second set of parameters in one program is a node of its own, as
   in 0.5. **Choice of the spec:** the design note keeps one node per program. The rule of 0.5 for a second set of
   parameters stays, because `ros2 param` addresses parameters by node.
3. A closed session loses its tokens. The router removes them when the link closes.
4. The helper makes ROS names from values. **Choice of the spec:** its names and contract:
   - `topics.ros_part(value)` in Python, `xblick::topics::ros_part` in C++: an integer of 0 or more gives `t_`
     and its lowercase hex digits. The integer 16282 gives `t_3f9a`. A string that is a valid part (rule 2.1)
     stays as it is. In any other string, each character other than a letter, a digit or `_` becomes `_`. Then
     `t_` goes before it when it is empty or starts with a digit.
   - `topics.ros_topic(*parts)`: `/` and the parts, each through `ros_part`, joined by `/`. It checks the result by
     rules 2.1 and 2.2 and raises `RosError` (C++: `xblick::ros::RosError`) otherwise.
   - Both functions are pure. The same input gives the same name in both languages.
   - Example: `ros_topic("track", 16282, "mask")` is `/track/t_3f9a/mask`.
5. No file lists the topics. A type's hash comes from its definition (section 8).

## 15. Removed

| Removed | Place in 0.6 |
| --- | --- |
| `--no-ros`, `--ros`, `XBLICK_ROS` | none: every program is a ROS node |
| `ros_options=False` of `session.open_session`, `SessionOptions::ros` in C++ | none |
| `ros=True` of `TransformSubscriber`, `StaticTransformSubscriber`, `TransformBuffer`, `ParameterClient` | none: they always read ROS's topics |
| `--via-ros` of `xblick param` and `xblick-cpp-probe` | none |
| the transports `ros`, `ros_compressed`, `ros_compressed_depth` | **choice of the spec:** `raw`, `compressed` and `compressed_depth` name the forms of every publisher |
| every key of 0.5 that section 9 does not keep | the topics of section 9 |
| the encodings `application/cdr;<type>` and `<type>@<version>` | the type and hash in the key |
| `ros.mirror`, `ros.mirror_tf`, `ros.offered_topic`, `ros_matched`, `ros.Readers` | one publisher per topic |
| the route to ROS on DDS through `zenoh-bridge-ros2dds` | not in 0.6 ([design](one-wire-format.md)) |

`--ros-domain`, `--ros-node` and `--ros-params-writable` stay. **Choice of the spec:** their names stay as in 0.5.

### 15.1 `xblick play` with a recording of 0.5

A channel of a 0.5 recording keeps its Zenoh key and its encoding in its metadata. `xblick play` maps it by section
9 and publishes it on the topic of 0.6, with the attachment of section 5 and the source `play`.

| Channel of 0.5 (Zenoh key, encoding) | Topic of 0.6 | Type |
| --- | --- | --- |
| `<base>/image_raw/compressed`, format `<enc>; jpeg compressed ...` or `png compressed` | `/<base>/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` |
| `<base>/image_raw/compressed`, format `<enc>; compressedDepth rvl` | `/<base>/image_raw/compressedDepth` | `sensor_msgs/msg/CompressedImage` |
| `<base>/image_raw` | `/<base>/image_raw` | `sensor_msgs/msg/Image` |
| `<base>/camera_info` | `/<base>/camera_info` | `sensor_msgs/msg/CameraInfo` |
| `<base>/cloud` | `/<base>/cloud` | `sensor_msgs/msg/PointCloud2` |
| `<base>/cloud/compressed`, `xblick_msgs/msg/CompressedPointCloud2@1` | `/<base>/cloud/compressed` | `xblick_msgs/msg/CompressedPointCloud2` |
| `<camera>/tf`, `<robot>/tf`, `<world>/tf` | `/tf` | `tf2_msgs/msg/TFMessage` |
| `<camera>/tf_static` | `/tf_static` | `tf2_msgs/msg/TFMessage` |
| `<camera>/diagnostics`, `<ctl>/diagnostics` | `/diagnostics`, `hardware_id` set to `<camera>` or `<ctl>` where it is empty | `diagnostic_msgs/msg/DiagnosticArray` |
| `<world>/clock` | `/<world>/clock` | `rosgraph_msgs/msg/Clock` |
| `<world>/events`, JSON | own key `<world>/events` | JSON |
| `<robot>/command/joints`, `application/cdr;sensor_msgs/msg/JointState` | `/<robot>/commanded/joints` (rule 9.10.11; recorded name `<robot>/commanded/joints`, no command channel) | `sensor_msgs/msg/JointState` |
| `<robot>/command/tf`, `application/cdr;tf2_msgs/msg/TFMessage` | `/<robot>/commanded/tf` (likewise) | `tf2_msgs/msg/TFMessage` |
| any other key `X` with encoding `application/cdr;<type>` | `/X` | `<type>` |
| a channel without a Zenoh key (a ROS camera, `ros2 bag record`) | its topic as it is | its schema |

1. A channel whose key is no ROS name (rule 2.1) is not played. `xblick play` writes one warning line for it.
2. **Decided 2026-11-29:** `xblick play` plays every channel of a recording, ours (of 0.5 or 0.6) or a rosbag2 of
   another program, as `ros2 bag play` does. A channel of a type that `ros.TYPE_HASHES` lacks takes its hash and its
   buffer status from the definitions of its `ros2msg` schema (`ros.add_message_type`); without such a schema it is
   not played, with one line. `recording.schema_definitions` names a part `MSG: pkg/Name` `pkg/msg/Name` and keeps a
   full name `pkg/<msg|srv|action>/Name` as it is. It refuses a schema whose parts are a service's or an action's
   definition (`SRV:`, `ACTION:`), which rosbag2 writes for a service's event topic and for every topic of an
   action, also for an action's `action_msgs/msg/GoalStatusArray`. It also refuses a schema without a field of the
   type itself before its parts. Such a channel is not played, with one line that names the reason. The exception
   are the command channels, every channel that can move a robot.
   **Decided 2026-11-29 (review N1):** the test is an allow-list (`recording.plain_data`, `DATA_TYPES` and the
   tables beside it), because no list of command names and types can be complete. A channel plays unasked only when
   its type is camera or sensor data on the topic it plays on: `sensor_msgs` `Image`, `CompressedImage`,
   `CameraInfo`, `PointCloud2` and `Imu`; `rosgraph_msgs/msg/Clock`; `diagnostic_msgs/msg/DiagnosticArray` on a
   topic whose last part is not `status`; `vision_msgs` `Detection2DArray`, `Detection3DArray` and `Classification`;
   our data types of `xblick_msgs`; `tf2_msgs/msg/TFMessage` on `/tf` and `/tf_static`; `sensor_msgs/msg/JointState`
   on a topic named `joint_states`. **Decided 2026-11-29:** the list also holds `TFMessage` on `bodies`,
   `nav_msgs/msg/Odometry` on `odom`, `geometry_msgs/msg/WrenchStamped` below a part `wrench`,
   `std_msgs/msg/Float64MultiArray` on `record` and JSON channels of ours named `events` or `bodies`, the data of our
   robots and worlds. **Decided 2026-12-05** (decision 29 (a)): it also holds a simulated robot's echoes,
   `sensor_msgs/msg/JointState` on `<robot>/commanded/joints` and `TFMessage` on `<robot>/commanded/tf` (rule
   9.10.11), also those of a 0.5 recording, whose `<robot>/command/joints` and `<robot>/command/tf` take these names
   (`recording.v05_echo_name`, the table above) for the playback, `--key` and the question. Every
   other channel is a command channel, and so is a channel whose recorded name or topic (with the prefix) has a part
   `command` (`ros.commanding`), or whose type is one of commands (`recording.command_type`), whatever the list says.
   Services' and actions' topics of a bag are command channels. One rule holds for recordings of ours and for foreign
   bags:
   - On a terminal, `xblick play` lists the command channels once ("these channels are not camera or sensor data
     and can move a robot") and asks `play them too? [y/N]`. Yes plays everything, no everything except those
     channels.
   - Without a terminal (a script, the record and play node) nothing is asked. The command channels are left out
     with one line, unless `--commands` was given, or the node's checked `play` request carries `"commands": true`.
   - A pattern of `--key` names a command channel when it matches the channel and has a part `command` itself, or
     names the channel exactly. Such a pattern is the confirmation: `--key 'robot/**'` plays no command and
     `--key 'robot/command/*'` does.
   - A plain put of `play` on the node's control key that asks for command channels (by `commands` or by keys that
     can name one) is refused, as review finding I4 asks. Only a checked request plays them.
   - **Decided 2026-11-29 (B5 of the third review):** the answer binds the process. `xblick play` takes a checked
     `play` request over its control key that asks for command channels only when it was started with `--commands`
     or its question was answered yes (`Recorder(remote_commands=...)`); otherwise the request is refused. The record
     and play node `xblick recorder` has no terminal and takes such a checked request.
   - **Decided 2026-11-29 (B6):** a wrench (`geometry_msgs/msg/WrenchStamped`), joint state or tf channel whose
     recorded name or topic has a part `target`, `reference`, `desired`, `setpoint`, `goal` or `cmd` is a command
     channel (`recording.names_a_target`), whatever the tables say. A controller's status `/<X>/status` is a command
     channel too.
   - **Decided 2026-11-30:** `xblick play` behaves as `ros2 bag play`, plus the question above. Every channel that
     plays, command channels included, plays as it was recorded: the recorded payload, at the recorded pace, with
     `--loop`, `--rate`, `--prefix`, `--key`, the pace modes and seeks applying to all channels alike. A command
     channel goes out as a plain recorded sample without a command object. A stock ROS reader takes it, and a command
     reader of ours refuses it (`no_command`, rule 9.10.11). A recorded controller status plays with its `zid` and
     `clock_ns`; a live sender ignores it (rule 9.10.7). The confirmation holds for the `xblick play` process or the
     `play` request, also across a seek, a loop and a new start after the end (`position_s` set after the end). An
     intended replay of commands to a controller of ours is not part of 0.6 (GitHub issue #55).
3. The player answers `<base>/info` from the channel's info record and sets `v` to 5.
4. **Choice of the spec:** a recording of 0.6 names each typed channel by its topic, with its schema and no Zenoh
   key in the metadata. A JSON channel keeps its Zenoh key. `xblick play` tells the two versions apart by the
   metadata `zenoh_key` with an encoding `application/cdr;...`.

## 16. Work split

### 16.1 Python part

| File | Functions and classes that change |
| --- | --- |
| `src/xblick/ros.py` | `encode_attachment` and `decode_attachment` (the tail, rules 5.2 and 5.3); `Token` and `parse_token` (14th part on publishers, escaping by rule 4.8); new `escape_backend_field`; `backends_of` (publishers: `backends:cpu:;xblick:<PC id>`); `BUFFER_FIELDS` and `TYPE_HASHES` with our types; `data_key` and a new `data_pattern` (the `*` of rule 3.6); `cpu_group_key`, `buffer_key`, new `shm_group_key` and `cuda_group_key`; `RosPublisher` (put per address, matched per address, one sequence number per message); `RosSubscriber` (wildcard, hash check, strict, the tail handed to the callback); `Qos` (the two settings); remove `ENABLE_ENV`, `enabled_by_environment`, `NEEDS_ROS`, `offered_topic`, `mirror`, `mirror_tf`, `Readers` |
| `src/xblick/topics.py` | the key functions become topic functions; remove `shm`, `cuda`, `cloud_shm`, `cloud_cuda`, `ring_place`, `advanced_history`; new `ros_part` and `ros_topic` |
| `src/xblick/camera.py` | `_attachment`, `FrameAttachment`, `parse_attachment` (after byte 33); `CountedPublisher` (one ROS publisher, `blocking` as the setting of 13.3); `CameraPublisher` (addresses, ring notes); `Subscription._choice`, `_local_choice`, `_choose`, `_use` (tokens and records, section 7.3); `StaticTransformPublisher`, `StaticTransformSubscriber`, `TransformPublisher`, `TransformSubscriber` (`/tf`, `/tf_static`); remove `_declare_advanced_history`, `ROS_FORMS`, `_check_encoding`; `INFO_VERSION` 5 |
| `src/xblick/points.py` | `PointCloudPublisher` (addresses, rays as a transient-local topic); `PointCloudSubscriber` |
| `src/xblick/detections.py`, `diagnostics.py`, `robot.py`, `sim.py`, `controller.py`, `controller_manager.py` | their publishers and subscribers on ROS topics and services; `/diagnostics` with `hardware_id`; `/clock`; strict command readers |
| `src/xblick/parameters.py` | `Parameters` (the six services on ROS keys only, no `<node>/parameters` token); `ParameterClient` and `find_nodes` (ROS services and `SS` tokens) |
| `src/xblick/ros_cuda.py` | `GpuLink` (private address only for `cuda`, section 6.1 rule 4); `GpuReceiver` (wildcard address) |
| `src/xblick/session.py` | `open_session`, `open_from_args`, `default_ros_options` (no `--no-ros`, `--ros`, `XBLICK_ROS`, `ros_options`; new `--strict-hash`) |
| `src/xblick/recording.py` | the recorder (topics of 0.6, section 15.1 rule 4); `Player` (the mapping of 15.1) |
| `src/xblick/msg.py`, `src/xblick/msgdefs.py`, `tools/gen_msgdefs.py` | `ENCODING` versions removed; the `xblick_msgs` texts of sections 7.1 and 8 as MCAP schemas and as the source of the hashes |
| `src/xblick/cli.py`, `tui_graph.py`, `view.py`, `rerun_bridge.py` | `--via-ros` removed; `xblick list` and the graph from tokens and records |

### 16.2 C++ part

| File | Functions and classes that change |
| --- | --- |
| `cpp/include/xblick/protocol.hpp` | remove `kShm`, `kCuda`, `kAnyGpu`, `kCloudShm`, `kCloudCuda`, `kAdvancedPublisher`, the versions of `MessageType`; new `kBufCpu`, `kBufShm`, `kBufCuda`, `kBuf`; `kInfoVersion` 5; the comment at the top as section 9 |
| `cpp/include/xblick/ros.hpp`, `cpp/src/ros.cpp` | `Attachment`, `decode_attachment`, a new `encode_attachment` with the tail; `Token::key`, `Token::parse` (14th part, escaping); `backends_of`; `hash_of` with our hashes; `Publisher` (addresses, `matched` per address, sequence number per message); `Subscriber::declare` (wildcard, hash check, strict); `Service::reply`, `Service::request_of` (tail); remove `enabled_by_environment`, `from_environment`, `mirror_tf`, `Readers` |
| `cpp/src/stream.hpp`, `cpp/src/stream.cpp` | `key`, `ring_key`, `alive_key`, `want_key`, `attachment`, `FrameAttachment::now`, `parse_attachment`, `check_encoding` (removed); `Subscription::key_of`, `use`, `choose`, `choose_ros` |
| `cpp/src/camera.cpp` | `CameraPublisher::Impl` (addresses, ring notes); `open_session` (no `SessionOptions::ros`); `StaticTransformSubscriber`, `TransformPublisher`, `DiagnosticsPublisher`, `ImuPublisher`, `MessagePublisher`, `RobotStatePublisher`; `parse_frame_attachment`; `answer_attachment`, `target_of`, `refuse` (tail after byte 33) |
| `cpp/src/points.cpp` | `PointCloudPublisher` and its subscriber (addresses, ring notes, rays) |
| `cpp/src/parameters.cpp`, `cpp/src/command.cpp` | services on ROS keys only; the command object in the tail |
| `cpp/src/ros_cuda.cpp`, `cpp/include/xblick/ros_cuda.hpp` | `GpuLink::buf_key`, `GpuLink::plan`, `Link::add`, `Receiver` (wildcard address) |
| `cpp/src/options.cpp`, `cpp/include/xblick/options.hpp` | `add_session_options` without `--no-ros`; `--strict-hash` |
| `cpp/src/msg.cpp`, `cpp/include/xblick/ros2_cdr_msgs.hpp` | type names without versions |
| `cpp/tools/probe_tool.cpp`, `cpp/tools/camera_tool.cpp` | `--via-ros` removed; topics of 0.6 |
| `cpp/python/bindings.cpp` | `_core.protocol` constants of section 16.2 row 1 |

### 16.3 Tests

| File | Change |
| --- | --- |
| `tests/test_ros.py` | attachment rules 5.1 to 5.3; tokens with escaping; addresses; hashes of section 8; QoS parts of 13.2 |
| `tests/test_cdr.py`, `tests/test_vision_msgs.py` | `xblick_msgs` texts against the bytes of `msg.py` |
| `tests/test_camera.py`, `test_points.py`, `test_rings.py` | addresses, ring notes, section 7.3 |
| `tests/test_parameters.py`, `test_ros_parameters.py`, `test_queries.py` | services on ROS keys only, the command tail |
| `tests/test_recording.py`, `test_sim_recording.py` | the mapping of section 15.1 with a recording of 0.5 in `tests/data` |
| `tests/test_ros_session.py`, `test_session.py` | the removed options end a program with one line |
| `tests/test_ros_lyrical.py`, `tests/ros/lyrical.Dockerfile` | every form against stock Lyrical nodes (`showimage`, `ros2 topic echo`, `ros2 param`), no aborted process; the three open tests of the design note |
| `tests/test_cpp_interop.py`, `tests/test_cpp_ros.py` | the interop tests below |
| new `tests/test_topics_at_run_time.py` | many topics declared and removed while `ros2 topic list` and a reader of ours watch |

### 16.4 Interop tests

Each test captures the bytes of one side with a plain Zenoh subscriber on `**` (key, payload, attachment) and the
liveliness tokens, and the other side reads them. Both directions are tests of their own.

1. Attachment: 33 bytes alone, 33 bytes with each JSON object of section 5.2, 32 bytes, a wrong byte 16, a broken
   tail. Each side decodes the other's bytes to the same fields and applies rules 5.3.1 to 5.3.5 alike.
2. Tokens: for a fixed zid, node, topic, type, QoS and PC id, both sides write the same node token, the same
   publisher and subscriber tokens and the same gids. One PC id contains `:` and `/` to check the escaping.
3. Keys and addresses: for every row of section 9, both sides compute the same key and the same addresses.
4. Type hashes: both sides give the values of section 8.
5. Ring notes: a Python publisher's host ring and GPU ring notes are read by a C++ reader, which reads the frame;
   and in reverse. The same for clouds.
6. Bytes: a C++ camera's `image_raw`, `compressed`, `compressedDepth` and `camera_info` are read by a Python reader
   on `K/_buf_cpu` and `K`; and in reverse.
7. Form selection: on one PC, a reader of each language selects the forms of section 7.3 with a publisher of the
   other language, for each `local` setting.
8. Parameters: a Python client lists, gets and sets the parameters of a C++ node with the command tail, and the
   node checks node and deadline; and in reverse.
9. Hash: a publisher with a changed hash. A reader of the other language warns and decodes, the strict reader stops,
   and a command reader refuses that publisher's samples and takes those of the others (rule 12.8).
10. QoS: the QoS part of every endpoint of section 13.2 is the same in both languages.
11. Run time: one side declares and removes 100 topics. The other side's graph shows each one and then none.
12. Stock nodes: each form of each language reaches a stock Lyrical subscriber, and no stock process aborts.

## 17. Status and limits

- The three tests that the design note's section 4 names are answered. The probes of 2026-11-29 in rules 6.1.4 and
  6.2.5 answer the first two: a stock publisher with NVIDIA's backend sends a CUDA descriptor to every reader whose
  backends are not exactly `cpu`, and a reader that restricts its backends gets the bytes or that descriptor on its
  private address. The source of 0.10.8 answers the third one: a stock buffer-type publisher with no subscriber
  token puts nothing (section 6.3).
- The relay and the bridge to a robot's software are not part of this page.
- A container that shares the kernel shares the PC id. A reader in such a container takes the ring, and it needs
  the publisher's `/dev/shm`, as in 0.5.
