# Upgrade from 0.5 to 0.6

This page lists what changes for a user and for a node author between Durchblick 0.5 and 0.6. In 0.6 every program
is a ROS 2 node, and the format of ROS 2 Lyrical on `rmw_zenoh_cpp` is the only wire format. Durchblick still needs
no ROS installation. [One wire format](../project/one-wire-format.md) states the decision.

## Every program of a setup changes together

Programs of 0.5 and programs of 0.6 do not exchange data. Their keys, attachments and announcements differ. Update
every program and every node of a setup at once, also the relay and the bridge to a robot's software.

ROS 2 Jazzy is no target of 0.6. A Jazzy reader gets no images, compressed images or clouds from a program of 0.6,
because it reads only a topic's own key ([Addresses](../concepts/addresses.md#why-nothing-goes-on-k)). Other types
reach it. ROS 2 nodes on DDS, also through `zenoh-bridge-ros2dds`, do not reach our topics. A ROS 2 node on Lyrical
with `rmw_zenoh_cpp` 0.10.6 or newer reads and writes every topic.

## What a user notices

| What | 0.5 | 0.6 |
| --- | --- | --- |
| Part in ROS 2 | a second publication on ROS's keys, beside our own keys | the only publication. Every program is a ROS node. |
| Keys | our own keys, such as `test/camera/color/image_raw` | `rmw_zenoh`'s keys, such as `0/test/camera/color/image_raw/sensor_msgs::msg::dds_::Image_/RIHS01_...` |
| Names | a key without a leading `/` | the stream's name stays, such as `test/camera/color`. Its topics have a leading `/`, such as `/test/camera/color/image_raw`. |
| RVL depth | `image_raw/compressed` with the format `16UC1; compressedDepth rvl` | `image_raw/compressedDepth`, the topic of image_transport's plugin, with the same bytes |
| Transforms | `<camera>/tf`, `<camera>/tf_static`, `<robot>/tf`, `<world>/tf` | ROS's global `/tf` and `/tf_static` |
| Diagnostics | `<camera>/diagnostics`, `<ctl>/diagnostics` | ROS's `/diagnostics`, with the camera or the controller in `hardware_id` |
| A world's clock | `<world>/clock` | `/<world>/clock`. `--ros-clock` also sends it on `/clock`. |
| Parameters | our queryables `<node>/<service>` and a token `<node>/parameters`, and ROS services with `--ros` | the six ROS services of the node only, and `/parameter_events` |
| Commands | keys of ours, never on ROS | ROS topics and services, strict ([Commands](#commands)) |
| Program record | `xblick/sessions/<zid>/program` | `xblick/<domain>/sessions/<zid>/program` |
| Other own keys | `<base>/info`, `xblick/<name>/control`, `xblick/mps/<name>`, and others | the same below `xblick/<domain>/` ([Own keys](#own-keys)) |
| `xblick list` | lists our streams and, with `--ros`, ROS's camera topics | lists our streams and the camera topics of stock ROS nodes |

`<domain>` is the ROS domain: `--ros-domain`, else `ROS_DOMAIN_ID`, else 0. Two setups on two domains do not see each
other's topics or own keys.

## Removed options

Each removed option or setting ends a program with one line. Leave it out.

| Removed | What a program prints |
| --- | --- |
| `--ros` | `<program>: --ros: removed in xblick 0.6, where every program is a ROS 2 node; leave it out` |
| `--no-ros` | `<program>: --no-ros: removed in xblick 0.6, where every program is a ROS 2 node; leave it out` |
| `XBLICK_ROS` set to any value | `<program>: XBLICK_ROS='1': removed in xblick 0.6, where every program is a ROS 2 node; unset it` |
| the same in a C++ program | `--ros is gone since xblick 0.6: every program is a ROS 2 node on rmw_zenoh's keys, and there is no other wire format (docs/integrations/ros2.md); leave the option out`, and for the variable `the setting XBLICK_ROS is gone since xblick 0.6: ...; unset it` |
| `--via-ros` of `xblick param` | argparse's `unrecognized arguments: --via-ros`. Every parameter call is a ROS service call. |
| `--via-ros` of `xblick-cpp-probe` | nothing: the probe no longer reads the option, and its parameter calls are ROS service calls |
| the transports `ros`, `ros_compressed`, `ros_compressed_depth` | `transport 'ros': removed in xblick 0.6, where every publisher is on ROS's keys; raw reads the same topic`. `ros_compressed` maps to `compressed`, and `ros_compressed_depth` to `compressed_depth`. |

`--ros-domain`, `--ros-node`, `--ros-params-writable` and `--ros-clock` stay. `--strict-hash` is new: every reader of
the program, except a command reader, then stops at a sample of another type hash. Without it a reader writes one
warning line and decodes the samples ([A different type hash](../integrations/ros2.md#a-different-type-hash)).

## Images, rings and clouds

An image, a compressed image or a point cloud travels on [addresses](../concepts/addresses.md) below its topic's key
`K`. A publisher of ours never sends on `K` itself.

| Form | 0.5 | 0.6 |
| --- | --- | --- |
| raw image bytes | `<base>/image_raw` | `K(/<base>/image_raw)/_buf_cpu` |
| compressed image | `<base>/image_raw/compressed` | `K(/<base>/image_raw/compressed)/_buf_cpu`, or `.../compressedDepth` for RVL |
| host ring note | `<base>/image_raw/shm/<host>` | `K(/<base>/image_raw)/_buf_xblick_shm/<PC id>`, for the ring readers on that PC |
| CUDA ring note | `<base>/image_raw/cuda/<host>/<gpu>` | `K(/<base>/image_raw)/_buf_xblick_cuda/<PC id>`, for the ring readers on that PC |
| cloud, its rings | `<base>/cloud`, `<base>/cloud/shm/<host>`, `<base>/cloud/cuda/<host>/<gpu>` | `K(/<base>/cloud)/_buf_cpu`, `/_buf_xblick_shm/<PC id>`, `/_buf_xblick_cuda/<PC id>` |
| rays of a cloud | the queryable `<base>/cloud/rays` | the transient-local topic `/<base>/cloud/rays`, on `K` |

As in 0.5, the ring addresses name the PC: a publisher sends its notes on the addresses of its own PC, and a ring
reader listens on those of its own PC. The PC id is the boot id, written into the key as it is. A ring note names its
PC and its GPU. A reader drops a note that names another PC and writes one warning line. The rings in `/dev/shm` and
their layouts stay as they were. The notes are the descriptors of 0.5 as the types `xblick_msgs/msg/ShmImage`,
`CudaImage`, `ShmPointCloud2` and `CudaPointCloud2`.

A plain Zenoh subscriber without a token, such as `z_sub` or a script of your own, gets nothing on `K`. For images
and clouds it listens on `<key>/_buf_cpu`, or on `<key>/**`, which also gets the ring notes and makes the publisher
write its rings. A plain subscriber gets nothing from a stock Lyrical publisher of these types, because such a
publisher sends only to readers whose token it has seen.

## Own keys

JSON records and statuses without a message type stay on keys of ours, below `xblick/<domain>/`. A key of 0.5 that
started with `xblick/` takes `xblick/<domain>/` in its place. Every other key of ours takes `xblick/<domain>/` before
it.

| 0.5 | 0.6 |
| --- | --- |
| `xblick/sessions/<zid>/program` | `xblick/<domain>/sessions/<zid>/program` |
| `<base>/info`, `<base>/info/<host>/<id>`, `<base>/want/<host>/<id>` | `xblick/<domain>/<base>/info`, `.../info/<PC id>/<id>`, `.../want/<PC id>/<id>` |
| `<camera>/<node>/<name>/info` | `xblick/<domain>/<camera>/<node>/<name>/info` |
| `<key>/sent` of a blocking publisher | `xblick/<domain>/<topic without the leading />/sent/<gid>` per publisher entity of a topic, `xblick/<domain>/<key>/sent` for a key of ours |
| `<world>/events` | `xblick/<domain>/<world>/events` |
| `xblick/<name>/control`, `xblick/<name>/status` | `xblick/<domain>/<name>/control`, `xblick/<domain>/<name>/status` |
| `xblick/mps/<name>` | `xblick/<domain>/mps/<name>` |

A stream's info record has the version 5. It names `compressed_depth` among its transports for an RVL stream.

## Parameters

A node's parameters are ROS services only: `/<node>/list_parameters` and the five others, of the types
`rcl_interfaces/srv/*`. The token `<node>/parameters` and our own parameter queryables are gone.

- `ParameterClient(session, "test/camera/yolox")` calls the services of the ROS node `/test/camera/yolox`. A program
  renamed with `--ros-node` is reached under that name only.
- `parameters.find_nodes` and `xblick param --nodes` find the nodes of our programs by the tokens of their
  `list_parameters` services.
- Our own sets carry the node and the deadline after ROS's 33 bytes, and the node checks both, as in 0.5.
- A set of a stock ROS client is refused unless the node runs with `--ros-params-writable`.

## Commands

Command and control topics and services with a message type are ROS topics and services:

| What | Topic or service | Type |
| --- | --- | --- |
| a controller's command | `/<robot>/controller/<instance>/command` | `moveit_msgs/msg/RobotState` |
| a robot's joint and pose commands | `/<robot>/command/joints`, `/<robot>/command/tf` | `sensor_msgs/msg/JointState`, `tf2_msgs/msg/TFMessage` |
| a torque step | the service `/<robot>/controller/<instance>/torque_step` | `xblick_msgs/srv/TorqueStep` |
| the controller manager | the services `/<robot>/controller_manager/<service>` | `controller_manager_msgs/srv/*`, `xblick_msgs/srv/*` |

These rules apply:

- A reader of a command topic refuses the samples of a publisher of another type hash and takes the others'.
- A command sample or request without Durchblick's JSON object after ROS's 33 bytes is refused with one line. A
  stock ROS node and `ros2 topic pub` send such samples. For a service, the refusal is an error reply. An option to
  accept such commands is [issue #52](https://github.com/xblick/xblick/issues/52).
- A command sample carries a command object, as a command service's request does: the controller's session it is
  meant for, a deadline on the controller's clock, a count, the sender's random start and the sender's session. A
  sample without it, meant for another controller, from a publisher not in ROS's graph, past its deadline or with a
  count that does not advance (or jumps more than 2^20) is refused
  ([the wire specification](../project/one-wire-format-spec.md#910-the-command-object-on-a-topic)).
- The checks of 0.5 on a command stay: the node, the deadline and the stamp.
- A sender takes the controller's clock from its status, and only from a status whose publisher ROS's graph
  announces with the status's `zid`. A controller that reads commands puts `zid` and `clock_ns` into its status from
  the reader's own session, and its refusals per publisher (`ControllerPublisher.status` does it while a command
  reader of the controller takes commands; in C++ `ros::CommandReader::status_values()`). Without that status, a
  client sends nothing: it counts the commands as unsent and says it in one line every 5 s.
- A sender sends only while the reader's session announces a subscription to the command topic, and not while the
  reader's status says `commands_stopped`. A recorder or another subscriber of the topic does not count as a reader.
- `CommandPublisher.send()` returns None for a command it did not send, in place of the stamp.
- A sender is bound to one controller: the one it names (`node`), else the one its first command went to. It never
  moves to another controller by itself; when that controller's reader goes, stops, or refuses it as `busy`, its
  later commands are not sent until a new sender or `rebind(node)`. A sender that names no controller and saw two
  controllers' clocks at once never binds by itself.
- A command reader takes the commands of one sender at a time; the others are refused `busy` until the holder's
  publisher goes or it sent nothing for 3 s. A second command reader of one topic in one session is refused.
- A controller whose command callback raises takes no more commands: `check()` raises, and its status says so. An
  exception of `on_refused` is caught and counted; it does not stop the reader.
- A command reader holds at most 64 commands for its callback (`depth`). When the queue is full, the oldest waiting
  command is refused `overrun` and the newest waits, in Python and in C++. In 0.5 Python's queue had no bound.
- C++'s `ros::CommandReader` decodes and checks the payload as Python's `CommandSubscriber` does: a payload that does
  not decode is refused `payload` instead of stopping the reader in the application's `run`, and the stamp checks
  `stale` and `age` apply. `Command::message` holds the decoded `RobotState`. The case `full` is gone (`overrun`).
- `session.CommandQuery` takes `ros_head` and `command` as keywords only, and both are on by default: it refuses a
  ROS request without our command object. A server that executed such requests before, with the old defaults,
  passes `command=False`; a queryable on a key of ours passes `ros_head=False`. C++'s `xblick::CommandQuery` takes
  them in the same order (`ros_head`, then `command`), both true by default.
- An error reply to a command while another node still holds the query raises `PartlyAnswered`, not a plain error.

The robot's software, or a bridge to it, must serve the controller manager and the torque step as these ROS services.
A controller with its own copy of the protocol must:

- check the command object and keep the counts per publisher and start;
- check the payload's stamp: refuse a stamp that does not advance per publisher (`stale`) and a wall-clock stamp
  more than 0.25 s off its clock (`age`);
- hold one publisher at a time and refuse the others `busy`, until the holder's token goes or it sent nothing for
  3 s;
- keep a bounded queue that drops the oldest waiting command (`overrun`) and keeps the newest;
- put its clock and its refusals into its status, more often than every 2 s, and no clock once it stopped taking
  commands;
- stop taking commands visibly when it fails, and say `commands_stopped` in its status.

A sender of its own must bind itself to the controller of its first command (or the one it names) and never move to
another by itself. In C++, `ros::CommandReader` and `ros::CommandSender` do all of that; an application that takes
commands with `take()` calls `stop(why)` itself when its own code fails.

## Recordings

`xblick play` plays the recordings of 0.5. Each channel of such a file keeps its Zenoh key and its encoding of 0.5 in
its metadata. `play` publishes the channel on the topic of 0.6, with the source `play`.

| Channel of 0.5 | Topic of 0.6 |
| --- | --- |
| `<base>/image_raw/compressed`, JPEG or PNG | `/<base>/image_raw/compressed` |
| `<base>/image_raw/compressed`, RVL | `/<base>/image_raw/compressedDepth` |
| `<base>/image_raw`, `<base>/camera_info`, `<base>/cloud`, `<base>/cloud/compressed` | the same names with a leading `/` |
| `<camera>/tf`, `<robot>/tf`, `<world>/tf` | `/tf` |
| `<camera>/tf_static` | `/tf_static` |
| `<camera>/diagnostics`, `<ctl>/diagnostics` | `/diagnostics`, with `<camera>` or `<ctl>` in an empty `hardware_id` |
| `<world>/clock` | `/<world>/clock` |
| `<world>/events` | the own key `xblick/<domain>/<world>/events` |
| any other key `X` of a ROS type | `/X` |

A channel whose key is no ROS name is not played, and `play` writes one line for it. A recording of 0.6 names each
typed channel by its topic, as `ros2 bag record` does.

`xblick play` plays every channel of a recording, of 0.5, of 0.6 or a bag of another program, except its command
channels: every channel that is not camera or sensor data, such as a type of another program, ros2_control's
commands or a controller's status. On a terminal it lists them and asks whether to play them too. Without a terminal
it leaves them out with one line, and `--commands` plays them. A `--key` that names a command channel plays it, as in
0.5, so a script that played commands with such a pattern needs no change, unless it loops: `--loop` plays command
channels only with `--commands`. A script that played a type of another program without `--commands` names it with
`--key` or gives `--commands`. A controller's commands go out with a new command object for the live controller
([recording guide](recording.md#playback)). A channel whose topic already has a live publisher of another program
asks too, and `--key` alone does not play it. A playback of command channels waits for its controller before it
starts (`--command-wait`, 5 s), keeps its rate and allows no seek, and its command channels end when it falls behind
or its controller goes. `xblick play` without `--commands` and without a yes refuses a `play` request with commands
over its control key; a script that sent one starts it with `--commands` or uses `xblick recorder`.

## A node author

Node code that uses the API needs no change for the wire format. It changes where it uses a removed name or a key of
its own.

| 0.5 | 0.6 |
| --- | --- |
| `topics.image_raw(base)` and the other topic functions return a key such as `test/camera/color/image_raw` | they return the topic, such as `/test/camera/color/image_raw` |
| `topics.shm`, `topics.cuda`, `topics.cloud_shm`, `topics.cloud_cuda`, `topics.ring_place`, `topics.advanced_history` | removed: the ring notes travel on addresses below the topic |
| `topics.info(base)`, `alive`, `want` and the other own keys | the same functions with the domain as the first argument, such as `topics.info(domain, base)`. `topics.own(domain, name)` builds any own key, and `topics.domain_of(session)` gives the domain. |
| `topics.tf(camera)`, `tf_static(camera)`, `diagnostics(camera)` | they return `/tf`, `/tf_static` and `/diagnostics`. The argument names no topic. |
| `ros.mirror`, `ros.mirror_tf`, `ros.offered_topic`, `ros.Readers`, `ros.ENABLE_ENV` | removed: one publisher per topic |
| `open_session(ros_options=False)` | removed: `ros_options` is None or a `RosOptions` |
| `ros=True` of `TransformSubscriber`, `StaticTransformSubscriber`, `TransformBuffer`, `ParameterClient` | removed: they always read ROS's topics |
| C++ `SessionOptions::ros` as an optional | `ros::Options`, always set |
| C++ `Transport::Ros`, `RosCompressed`, `RosCompressedDepth` | removed. `Transport::CompressedDepth` is new. |
| C++ `protocol::kShm`, `kCuda`, `kAnyGpu`, `kCloudShm`, `kCloudCuda`, `kAdvancedPublisher`, `kParametersToken` | removed. `kBufCpu`, `kBufShm`, `kBufCuda`, `kBuf` and `kCompressedDepth` are new. |
| C++ `ros::mirror`, `mirror_tf`, `Readers`, `enabled_by_environment` | removed |
| `_core.protocol.TYPES` values `(schema, encoding)` | the type name. The versions `@1` of our types are gone, and the type hash takes their place. |

Rules for new code:

- Every name of a topic is a ROS name: letters, digits and `_` in each part, and no part starts with a digit.
  `topics.ros_topic(*parts)` makes one from values ([Writing nodes](writing-nodes.md#names-of-topics-and-keys)).
- A type of your own that ROS lacks gets a definition and a hash, as `xblick_msgs` has them. Add a new field only at
  the end of the outermost message.
- A key of your own with JSON goes below `topics.own(domain, name)`.

## Status and limits

- The relay and the bridge to a robot's software follow the new keys in releases of their own. A setup needs their
  versions for 0.6.
