# Protocol

The protocol is the agreement between publishers and subscribers about the bytes on a topic. This page explains
which messages Durchblick sends, how it adds its own fields, and how versions protect you from misread data.

## ROS 2 messages without ROS

Images, point clouds, detections, transforms, diagnostics and parameters travel as ROS 2 messages, for example
`sensor_msgs/msg/Image` or `vision_msgs/msg/Detection3DArray`. Durchblick serialises them as CDR, the binary format
of ROS 2, in little-endian byte order with the 4-byte encapsulation header. The bytes are identical to the bytes that
ROS 2 writes.

Two other kinds of payload exist. The message types that Durchblick defines, such as the notes of the rings,
are CDR as well ([below](#one-definition-with-hashes)). Records and events are JSON. These are the info record of
a stream, the program record, the events of a simulation, the send counts of a blocking publisher and the status of
the recorder.

We chose ROS 2 messages because engineers know them and tools read them. Durchblick does not need a ROS
installation. It has its own implementation of the messages in Python and in C++.

Two tests keep this promise. `tests/test_cdr.py` compares the bytes of every message type with
[rosbags](https://gitlab.com/ternaris/rosbags), which uses the definitions of ROS 2 Lyrical. A second test compares
the C++ messages with the Python bytes.

## The attachment

A ROS 2 header has a stamp and a frame id. Durchblick needs three more fields per sample: a sequence number, the publish
time and the source. These fields travel in Zenoh's
[*attachment*](https://docs.rs/zenoh/1.10.1/zenoh/sample/struct.Sample.html), after the 33 bytes that ROS's
`rmw_zenoh` puts there ([below](#ros-2-on-rmw_zenoh)), as a small JSON object:

```json
{"v": 1, "seq": 4711, "publish_ns": 1794300000000000000, "source": "robot", "publish_called_ns": 1794299999990000000}
```

A reader takes the fields that it knows and ignores the others. A stock ROS reader reads the 33 bytes only.
[Timestamps](timestamps.md) explains each field.

## One definition, with hashes

`cpp/include/xblick/protocol.hpp` defines the topic names and the message types. The Python package reads these
values from the C++ core, so both languages always agree.

Every sample's key names its type and the type's hash (RIHS01, as ROS computes it). The types that Durchblick
defines are in the package `xblick_msgs`: the notes of the rings, compressed point clouds, their rays and the services
of the controller link. Their hash comes from their definition, so it changes whenever their layout changes. A
reader that receives another hash says it in one warning line and decodes the sample. A sample that does not decode
then stops the reader with `ProtocolError`, which names both hashes. With `strict_hash` the first sample of another
hash stops the reader. The rings and their handshake carry versions of their own.

For you this means: all publishers and subscribers of one setup speak the same protocol. The
[changelog](../../CHANGELOG.md) states which versions do.

## Every program declares itself

A Zenoh router knows which keys a session declares, and it does not know which program the session is. So every
program on Durchblick's library declares itself when it opens its session. Commands, nodes and the C++ tools do this
in `open_session` and `open_from_args`, and a node needs no code of its own for it.

| Key | Kind | Content |
| --- | --- | --- |
| `xblick/<domain>/sessions/<zid>/program` | liveliness token | alive while the session is open |
| `xblick/<domain>/sessions/<zid>/program` | queryable | the program record, JSON, answered at once |

`<zid>` is the Zenoh id of the session. The token appears and disappears with the session. A process that is killed
loses its token when its links close, which the kernel does at once for a local process. The record looks like this:

```json
{"v": 1, "kind": "program", "zid": "5a1c...", "program": "xblick-yolox", "version": "0.3.0",
 "xblick": "0.5.9", "language": "python", "names": ["test/camera/yolox"], "host": "robot-pc",
 "command": ["/usr/bin/python3", "/opt/venv/bin/xblick-yolox", "--camera", "test/camera"],
 "pid": 4711, "started_ns": 1794300000000000000}
```

| Field | Meaning |
| --- | --- |
| `program` | the name the program was started by, or the command, such as `xblick view` |
| `version` | the program's version: the package's for `xblick` and its commands, the version of the distribution that installs a node's console script, `null` when nothing names it |
| `xblick` | the version of Durchblick's core in that program |
| `names` | the camera or node names the program publishes for: a camera publisher adds its camera, `node.Reporter` adds `<camera>/<node>`, a recorder its name |
| `command` | the whole command line, the interpreter included |
| `started_ns` | the start of the process, in ns since the epoch |

The command line is visible to every program that reaches the network. It contains the paths and the arguments of
the program. It never contains the environment. Durchblick's programs take secrets from the environment, so do not
pass a secret as an argument.

`xblick router` writes the same record into its Zenoh metadata. The admin space of the router shows it under
`metadata`. A stock ROS node and any other Zenoh program declare nothing. They keep working, and the terminal
interface shows `–` as their program. Our readers tell a publisher of ours from a stock one by this record.

## A command's node and deadline

A command is a request that makes a node act: a parameter set, a controller manager's command, a torque step or a
command to the record and play node. The first three are ROS services, and the attachments below follow ROS's 33
bytes. The record and play node's commands are queries on its own key. Before a command, the caller reads the same node, and the command goes to the
node that answered. Three attachments carry what the node and the caller need for that. Each JSON object has the
field `xblick_command`, which holds the version 1.

A receiver puts this attachment on its replies, to the read and to the command:

```json
{"xblick_command": 1, "zid": "5a1c...", "clock_ns": 86400000000000, "checked": ["node", "deadline"]}
```

The caller then puts this attachment on the command's query:

```json
{"xblick_command": 1, "node": "5a1c...", "deadline_ns": 86402000000000}
```

| Field | Meaning |
| --- | --- |
| `zid` | the Zenoh id of the receiver's session |
| `clock_ns` | the receiver's `CLOCK_BOOTTIME` when it replied, in ns |
| `checked` | what the receiver checked before it executed the command. The list is empty for a read. |
| `node` | the Zenoh id of the session that the command is meant for |
| `deadline_ns` | the moment at which the caller stops waiting for the answer, on the receiver's `CLOCK_BOOTTIME` |

A receiver that takes part refuses a command with an error reply. Its encoding names the case:
`text/plain;xblick-not-target` for a command meant for another node, and `text/plain;xblick-expired` for a command
whose deadline has passed. It checks the node when the command arrives and the deadline just before the effect.

These rules decide how a receiver reads an attachment, the same in Python and C++:

- An attachment whose bytes do not contain `"xblick_command"` belongs to another program. The receiver ignores it.
- Otherwise the attachment must be a JSON object in UTF-8 of at most 64 KiB, nested at most 16 deep, with
  `xblick_command` at its top level and nothing after it. A receiver refuses anything else with
  `text/plain;xblick-invalid-command`.
- The known fields have fixed types: integers within int64 for `xblick_command`, `deadline_ns` and `clock_ns`,
  strings for `node` and `zid`, and a list of strings for `checked`. `true` is no integer, and `1.0` is none either.
- A receiver ignores unknown fields of any type. Version 1 grows by new fields. A receiver keeps answering version
  1, because a caller sends nothing to a read answer of another version.
- A deadline that is negative, or more than 24 h ahead of the receiver's clock, is refused as invalid.

A read answer without the reply attachment means only that its receiver does not take part, whatever its version.
The identity is the session's Zenoh id, which is random unless a Zenoh configuration sets `id`. Two programs given
the same id count as one node. The
[Python reference](../reference/python-api.md#node-and-deadline) explains the clocks and what the caller may claim.

## ROS 2 on rmw_zenoh

Every program is a ROS 2 node, and the format of `rmw_zenoh_cpp` 0.10.6 or newer (ROS 2 Lyrical) is the only wire
format. `src/xblick/ros.py` implements it, [the wire specification](../project/one-wire-format-spec.md) fixes every
byte, and [Durchblick and ROS 2](../integrations/ros2.md) explains what our programs add.

| Part | Format |
| --- | --- |
| key of a topic | `<domain>/<topic without the leading />/<pkg>::msg::dds_::<Name>_/RIHS01_<type hash>` |
| key of a service | the same with the service's name, `<pkg>::srv::dds_::<Name>_` and the service type's hash |
| attachment | 33 bytes: the sequence number (int64), the source time in ns (int64), the length byte 16, the gid (16 bytes); then our JSON object on our samples |
| node token | `@ros2_lv/<domain>/<zid>/<node id>/<node id>/NN/<enclave>/<namespace>/<node>` |
| entity token | `@ros2_lv/<domain>/<zid>/<node id>/<entity id>/<MP\|MS\|SS\|SC>/<enclave>/<namespace>/<node>/<topic>/<type>/RIHS01_<hash>/<qos>`, for a buffer type followed by `/backends:<name>:<meta>;...` |
| QoS in a token | `<reliability>:<durability>:<history>,<depth>:<deadline>:<lifespan>:<liveliness>`, each part empty where it is `rmw_zenoh`'s default |
| our own keys | JSON records and statuses below `xblick/<domain>/` |

Inside a token every `/` of a name is written as `%`. A ROS reader drops a sample without the attachment. A service
reply carries the request's sequence number and client gid with the reply's own time.

These rules decide how the parts work together:

- A transient-local publisher, such as one on `/tf_static`, is zenoh-ext's advanced publisher with a cache of `depth`
  samples. A reader that starts later asks it for them.
- A ROS service is a queryable declared complete. A client queries with the target `ALL_COMPLETE`, which reaches
  only complete queryables. Our own queryables are never complete, and our keys never match ROS's keys.
- A message type with a `uint8[]` field, its own or one of a type it uses, is a buffer type. Image, CompressedImage,
  PointCloud2 and our compressed clouds and rays are buffer types. Our publisher of a buffer type puts the bytes on
  `<key>/_buf_cpu` and its ring notes on `<key>/_buf_xblick_shm/<PC id>` and `<key>/_buf_xblick_cuda/<PC id>` of its
  own PC, never on the key
  itself. Its token ends in `backends:cpu:;xblick:<PC id>`. Our readers of a buffer type end their token in exactly
  `backends:cpu:`. A byte reader reads the key and `<key>/_buf_cpu`, because a stock publisher uses the key until it
  has seen every reader. A stock reader with another backends part, such as `backends:cuda:`, gets its data on
  `<key>/_buf/<its gid>`: a CUDA buffer's descriptor where the GPU link applies, else the bytes
  ([GPU frames for ROS readers](../integrations/ros2.md#gpu-frames-for-ros-readers)). [Addresses](addresses.md)
  explains these keys.

## Related pages

- [Durchblick and ROS 2](../integrations/ros2.md): what is compatible with ROS 2 and what our programs add.
- [Topic reference](../reference/topics.md): which type travels on which topic.
- [Addresses](addresses.md): the keys below a topic of a buffer type.
- [Development](../project/development.md): what you must do when you change a message.
