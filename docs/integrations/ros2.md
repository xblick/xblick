# Durchblick and ROS 2

Durchblick uses the message types, the conventions and the wire format of ROS 2, and it needs no ROS installation.
Every program is a ROS 2 node on `rmw_zenoh_cpp` (ROS 2 Lyrical). This page states what is compatible, what our
programs add to ROS's format, and how you try it with ROS 2's own tools. The exact format is in the
[wire specification](../project/one-wire-format-spec.md).

## What is identical

| Aspect | State |
| --- | --- |
| Message definitions and bytes on the wire | identical. Tests compare every message type with an independent CDR implementation ([protocol](../concepts/protocol.md)). |
| Keys, attachment and announcements | `rmw_zenoh_cpp`'s: a topic's key holds the domain, the topic, the type and the type hash, and each publisher, reader and service has a liveliness token |
| Topic layout of a camera stream | `image_transport`'s: `image_raw`, `image_raw/compressed`, `image_raw/compressedDepth` (RVL), `camera_info` |
| Transforms, diagnostics, clock | ROS's `/tf`, `/tf_static` and `/diagnostics`; a world's clock on `/<world>/clock`, and on `/clock` with `--ros-clock` |
| Parameters | the six services of `rcl_interfaces` on the program's node ([parameters](../reference/parameters.md)) |
| Calibration files | the YAML format of `camera_calibration`. `CameraInfo.read_file` reads it and `write_file` writes it. |
| Recordings | MCAP files with ROS 2 schemas, which ROS 2 tools open. `ros2 bag play` of a recording feeds tf2 from its `/tf_static`, and `xblick play` plays bags of `ros2 bag record` ([recording](../guides/recording.md)). |

## Every program is a ROS node

Every command and every node is a ROS 2 node on Zenoh. The ROS side needs ROS 2 Lyrical with `rmw_zenoh_cpp`
0.10.6 or newer. Durchblick itself needs no ROS installation. A publisher sends a form only while a subscriber of its
[address](../concepts/addresses.md) exists. Any Zenoh subscriber counts, also one on `**`.

Our programs add these parts to ROS's format. A ROS node ignores them or does not see them.

| Addition | Where |
| --- | --- |
| Frame number, source, publish time | A JSON object after ROS's 33 bytes of the attachment. Stock Lyrical readers accept it. |
| Program record and a stream's info record | Our keys below `xblick/<domain>/`. |
| Ring notes of the host ring and the GPU ring | The addresses `_buf_xblick_shm/<PC id>` and `_buf_xblick_cuda/<PC id>` below an image's or a cloud's key, one pair per PC. |
| Types that ROS lacks | `xblick_msgs` on keys of ROS's format, with the hashes of our definitions. |

The keys and the attachment are `rmw_zenoh_cpp`'s format, which ROS 2 itself does not define. Nodes on another RMW,
such as one on DDS, do not use Zenoh and see nothing of it ([ROS 2 on DDS](#ros-2-on-dds)). ROS 2 Jazzy is no
target. A Jazzy node gets no images, compressed images or clouds from our publishers, because it reads only the
topic's own key ([Addresses](../concepts/addresses.md#why-nothing-goes-on-k)). Other types work.

| Option | Meaning |
| --- | --- |
| `--ros-domain ID` | the ROS domain id. The default is `ROS_DOMAIN_ID`, else 0. |
| `--ros-node NAME` | the ROS node, as `NAME` or `/namespace/NAME`. The default is described in [One node per program](#one-node-per-program). |
| `--ros-params-writable` | stock ROS clients may set the program's parameters. Without it they read them, and their sets are refused. Such a set is unchecked and uncounted: see [Parameters and services](#parameters-and-services). |
| `--ros-clock KEY` | the program's clock topic `/KEY` also goes to ROS's `/clock`: see [The clock](#the-clock). |
| `--strict-hash` | every reader of the program, except a command reader, stops at a sample of another type hash. |

`--no-ros`, `--ros` and the variable `XBLICK_ROS` are removed. Each ends a program with one line.

The options work in every `xblick` command and in every node that opens its session with `session.open_from_args`.
In C++ the options come with `Options::add_session_options()` and in the C++ programs `xblick-cpp-camera`,
`xblick-cpp-probe` and `xblick-points` ([C++ and ROS 2](#c-and-ros-2)). A node also shows them as read-only
parameters.

A name of ours becomes a ROS topic by one rule: the name with a leading `/`. `test/camera/color/image_raw` is
`/test/camera/color/image_raw`. ROS allows letters, digits and `_` in each part of a name, and a part must not start
with a digit. `topics.ros_topic` makes such names from values, for example `/track/t_3f9a/mask`.

### A different type hash

A reader subscribes with a wildcard in place of the type hash. A publisher whose type has another hash gives one
warning line, and the reader decodes its samples. A sample that does not decode then stops the reader with a
`ProtocolError` that names both hashes. With `strict_hash=True` or `--strict-hash`, the first sample of another hash
stops the reader. A command reader never stops for another hash: it refuses that publisher's samples
([Commands](#commands)). A stock ROS reader gets nothing from a publisher with another hash.

### Commands

A command topic has a part `command`, such as `/<robot>/controller/<instance>/command`. A simulated robot's
`/<robot>/commanded/joints` and `/<robot>/commanded/tf` are plain data, no command topics. A command topic's readers refuse the samples of a publisher with another type hash, with one line per
publisher, and take those of the other publishers. A command sample that lacks xblick's part of the attachment is
refused with one line. A stock ROS node and `ros2 topic pub` send such samples. An option to accept them is
[issue #52](https://github.com/xblick/xblick/issues/52). A command service, such as a parameter set, a controller
switch or a torque step, checks the node and the deadline that our caller puts after ROS's 33 bytes, as in 0.5. A
command service built on `CommandQuery` refuses a request without them, such as one of `ros2 service call`: that is
`CommandQuery`'s default. A server that executes such requests must say so with `command=False`.

A command sample carries a command object as well: the reader's session it is meant for, a deadline on that reader's
clock, a count, the sender's random start and the sender's session. The reader refuses a sample without it, one meant
for another reader, one whose publisher is not in ROS's graph, one whose deadline has passed or lies more than 1 s
ahead, and one whose count does not advance from the last one of that publisher and start, or jumps more than 2^20
ahead of it. It checks the deadline again right before the command takes effect. A controller whose callback fails
takes no more commands: its reader refuses them, and its status says so. A sender learns the reader's clock from the
controller's status, which carries the values `zid` and `clock_ns`. It takes them only from a status whose publisher
ROS's graph announces with that `zid`, so the status must come from the reader's own session. The status also
carries the reader's refusals per publisher and a total of the refusals of publishers it does not know. The sender
reads and reports those of its target. A controller of its own must put
these values into its status: in C++, `ros::CommandReader::status_values()` gives them. The
[wire specification](../project/one-wire-format-spec.md#910-the-command-object-on-a-topic) has every rule.

A command stream keeps the delivery of 0.5: the newest command goes out, and one that the network cannot take is
dropped. A sender sends only to a reader that ROS's graph shows: the session of the reader's clock must announce a
subscription to the command topic. Another subscriber, such as a recorder or `ros2 topic echo`, does not count. A
controller's status carries the clock only while a command reader of the controller takes commands. A sender sends
nothing while no such reader is there, while its reader's status says `commands_stopped`, or while two readers'
clocks are known and the sender names neither. `send()` then returns None in place of the stamp. The sender counts those
commands, says it in one warning line at most every 5 s, and goes on. It names the readers in one warning line when
more than one subscribes to its command topic, for example a simulation and a robot on one domain.

A sender is bound to one reader: the one it names, else the one its first command went to. It never moves to
another reader by itself. When that reader's subscription goes, its status says `commands_stopped`, or it refuses
the sender as `busy`, every later command is not sent, with a reason that names the reader's session and how to go
on: a new sender that names the reader meant, or `rebind(node)` on purpose. A sender that names no reader and has
seen two readers' clocks at once never binds by itself, also when one of them goes: a simulation that ends beside
the robot's controller does not hand a running stream to the robot.

A reader takes the commands of one sender at a time: the first sender whose command passes every check, those right
before the effect among them, holds it, and the commands of any other sender are refused `busy` until the holder's
publisher goes or no command of it took effect for 3 s. A sender whose commands are all refused by the reader holds
nothing. The refused sender reads the refusal in the reader's status, says so in one warning line and sends no more.
Two users who start the same sending program therefore never have their commands interleaved. One session has one
reader of a command topic: a second one is refused while the first takes commands.

Commands carry no proof of their sender, as in 0.5. The node named in a command is the target's Zenoh id, which its
tokens and replies show to every program on the network. A program that captures a request can send it again until
its deadline passes. A program that reads a command stream can put commands with the sender's gid, its session id,
its start and a count up to 2^20 higher, which the reader takes, and which make the sender's next commands look
repeated until it passes that count; the sender then reports the refusals. Keep the network of a robot closed to
programs you do not run.

### One node per program

A program is one ROS node. The node carries the program's publishers, its subscribers and the six parameter services
of its parameters. The program prints the node's name and its domain in one line at the start.

The node's name follows the first rule that applies:

1. `--ros-node`, when you give it.
2. The name of the program's parameters, such as `/test/camera/yolox` for the YOLOX node on `test/camera`. The node
   takes this name when the program declares its parameters, and the program prints a second line then.
3. The program's name in the namespace of its `--camera`, such as `/test/camera/xblick_test_camera`. A program
   without `--camera` gets the root namespace, such as `/xblick_list`.

Every character other than a letter, a digit or `_` becomes `_` in these names. A second set of parameters in one
program is a ROS node of its own, of that set's name. A program without parameters serves the six services as
well. They list no parameter and refuse every set, so `ros2 param list` answers at once.

A program warns with one line when another node of the same full name is in the ROS graph, at the start or later.
ROS's tools show both nodes and reach only one of them. Give each program a name of its own with `--ros-node`.

### What ROS 2 receives

ROS 2 receives every topic of ours as it is, because every topic is on ROS's keys. The fixed transforms on
`/tf_static` stay in their publisher's cache for readers that start later.

| Topic | ROS type |
| --- | --- |
| `/<stream>/image_raw` | `sensor_msgs/msg/Image` |
| `/<stream>/camera_info`, one per frame with the image's header | `sensor_msgs/msg/CameraInfo` |
| `/<stream>/image_raw/compressed`, JPEG or PNG | `sensor_msgs/msg/CompressedImage` |
| `/<stream>/image_raw/compressedDepth`, RVL | `sensor_msgs/msg/CompressedImage` (image_transport's `compressedDepth`) |
| `/<stream>/cloud` | `sensor_msgs/msg/PointCloud2` |
| `/<stream>/cloud/compressed`, `/<stream>/cloud/rays` | `xblick_msgs`, readable for a ROS node once a package `xblick_msgs` exists |
| `/<camera>/<node>/<name>` | `vision_msgs/msg/Detection2DArray`, `Detection3DArray`, `Classification` |
| `/diagnostics`, the camera or controller in `hardware_id` | `diagnostic_msgs/msg/DiagnosticArray` |
| `/tf`, `/tf_static` (transient local) | `tf2_msgs/msg/TFMessage` |
| a robot's `joint_states`, `odom`, `wrench/<sensor>`, a world's `clock`, a controller's `record` and `status` | their ROS types |
| the commands of a robot and of a controller | their ROS types: see [Commands](#commands) |
| `/clock` with `--ros-clock` | `rosgraph_msgs/msg/Clock` |
| a node's parameter events | `/parameter_events`, `rcl_interfaces/msg/ParameterEvent` |

The ring notes travel on addresses that stock readers never listen on. JSON keys, such as the info records, stay on
our own keys.

### What a program reads from ROS 2

Every reader reads ROS's keys. A stock ROS publisher of a topic is read as one of ours, without our fields.

| Reader | ROS topic |
| --- | --- |
| `ImageSubscriber(session, "/T")`, `xblick hz /T`, `xblick snapshot /T` | an image topic `/T` of any name, such as `/image_raw` or `/resize/image`, with `camera_info=True` also its camera_info. See [Read a ROS camera](#read-a-ros-camera). |
| `PointCloudSubscriber(session, "/T")` | a point cloud topic `/T` of any name |
| `ImageSubscriber(..., transport="raw")`, `xblick hz --transport raw` | `/<stream>/image_raw`, with `camera_info=True` also `/<stream>/camera_info` |
| `ImageSubscriber(..., transport="auto")` and every node and command that reads with `auto` | `/<stream>/image_raw` when only a stock node publishes the stream. See [Streams that only ROS publishes](#streams-that-only-ros-publishes). |
| C++: `ImageSubscriber` and `PointCloudSubscriber` with the same base, transport and camera_info, `xblick-cpp-probe --base /T` | as in Python, by the rows above. `SubscriberOptions::camera_info_topic` names another camera_info topic. |
| `DetectionSubscriber(..., ros_type=Detection3DArray)` | `/<key>` of that type |
| `TransformBuffer`, `TransformSubscriber`, `StaticTransformSubscriber` | `/tf` and `/tf_static`, every transform, as a tf buffer keeps them |
| `ParameterClient(session, "talker")`, `xblick param --node talker` | the parameter services of the ROS node `/talker`. A program renamed with `--ros-node` is reached under that name only. |

A stock ROS sample carries no object of ours after the 33 bytes. Its frames therefore have no `seq`, `source` or
publish time.

### Read a ROS camera

A name with a leading `/` is a ROS topic, as `ros2 topic list` prints it. A name without one is a stream of ours.

```python
images = db.ImageSubscriber(session, "/resize/image", transport="auto", camera_info=True)
```

```bash
xblick hz /image_raw
xblick snapshot /resize/image frame.png
```

The camera_info follows ROS's convention: the topic `camera_info` in the namespace of the image topic. `/image_raw`
has `/camera_info`, and `/resize/image` has `/resize/camera_info`. Name another topic with
`camera_info="/cam/calibration"`. Compressed frames follow image_transport's convention, the topic
`<image topic>/compressed`, and so do the frames of its `compressedDepth` plugin, `<image topic>/compressedDepth`.

In C++, `ImageSubscriber(session, "/resize/image", {.camera_info = true})` reads the same topics.
`SubscriberOptions::camera_info_topic` names another camera_info topic.

| `transport` | Image topic `/T` |
| --- | --- |
| `auto` | `/T`. Else `/T/compressed`, else `/T/compressedDepth`: the first that the publishers offer. |
| `raw` | `/T` |
| `compressed` | `/T/compressed` |
| `compressed_depth` | `/T/compressedDepth` |

A compressedDepth frame has the format `<encoding>; compressedDepth png` or `<encoding>; compressedDepth rvl`.
`<encoding>; compressedDepth` alone, as older versions of the plugin write it, is PNG. Its data is ROS's 12-byte
header, then the PNG or the RVL bytes. A `16UC1` or `mono16` image is decoded as it is. A `32FC1` image comes as
quantised inverse depth, and the reader gives back the depth in metres, NaN where the plugin had no depth. Another
codec or encoding is an error that names the format.

A reader never picks a topic in place of the one you named. After 5 s without a frame it looks at ROS's graph, and
`latest()` raises an error in two cases:

- The topic's publishers send another type. For `/T/compressed` the error names `/T` and the transport `compressed`,
  for `/T/compressedDepth` it names `/T` and `auto`.
- No topic has the name, but topics of the kind lie below it. `xblick hz /rgbd` then says `no ROS topic of this
  name, and these are below it: /rgbd/color/image_raw, /rgbd/depth/image_raw; name one of them`.

When frames come but no camera_info, the reader logs one line after 5 s with the CameraInfo topics in the graph.
In C++, `latest()` throws these errors, `ProtocolError` and `std::invalid_argument`.

### Streams that only ROS publishes

A subscriber with the transport `auto` waits for a publisher of its stream. When no program of ours answers, a ROS
node that publishes the stream's topics counts as well. The subscriber then reads `/<stream>/image_raw`, else
`/<stream>/image_raw/compressed`, else `/<stream>/image_raw/compressedDepth`, with `camera_info` beside it. A cloud's
topic is `/<stream>/cloud`. Its `transport` then says `raw`, `compressed` or `compressed_depth`. A publisher of ours
has priority: once one answers, the subscriber moves to it and takes its ring on the same PC.

A publisher belongs to a program of ours when its session declares a program ([protocol](../concepts/protocol.md)).
Such a publisher answers its stream's info record, so its stream is read in the form that `auto` selects.
Each session's ROS graph learns which sessions declare a program from their declaration tokens, which it follows as
it follows ROS's publisher tokens. A program declares itself before it declares its ROS node, so its declaration arrives
first, also under heavy load.

`xblick hz usb_cam` therefore reads a ROS camera on `/usb_cam/image_raw`. A node with `--camera lab/cam` reads
`/lab/cam/color/image_raw` when only a ROS node publishes it. `RGBDInputs` pairs a ROS camera's `/<camera>/color/image_raw` and
`/<camera>/depth/image_raw` ([pairing](../guides/pairing-streams.md)). `xblick list` shows the ROS topics of the types
Image, CompressedImage, PointCloud2 and CameraInfo after our streams, with `ros` in the transports column and the
publishing nodes. It leaves out the publishers of our programs, which it lists as streams.

### Show and record a ROS camera

The tools take a camera that exists only as ROS topics by the name of its image topic, as a subscriber does:

- an Image topic `/T`, such as `/usb_cam/image_raw` or `/resize/image`;
- `/T` when only `/T/compressed` or only `/T/compressedDepth` is published;
- a PointCloud2 topic, such as `/velodyne_points`, as a point cloud stream.

`xblick rerun /resize/image` shows the topic, and `--points /velodyne_points` a cloud. Without a selection,
`xblick rerun` shows such cameras beside our streams and marks them `(ROS)` in its lines. Each frame is decoded and
drawn at the entity of its topic, with the camera_info beside it as its pinhole. `16UC1` shows as depth in
millimetres, `32FC1` as depth in metres. A ROS camera has no transforms in the viewer, and no bodies, IMU or
diagnostics: ROS keeps its transforms on its global `/tf` and `/tf_static`.

`xblick record` records such cameras under their ROS topic names, each channel as `ros2 bag record` writes it. Of an
image topic `/T` it records one form, chosen by the image's encoding: `/T/compressedDepth` for `16UC1`, `mono16` and
`32FC1`, `/T/compressed` for 8-bit images, else `/T` itself; a form that is the only one offered is taken as it is.
image_transport offers every installed plugin for every image, and its `compressed` form of a depth image is 8-bit
JPEG. Where more than one form is offered, the recorder reads the encoding from one message of `/T` (or the format of
`/T/compressed`) first, and prints the form it chose. It records the camera_info beside it. With `--points` it
records the PointCloud2 topics too. `xblick play` plays these
channels as it plays a rosbag2: a camera on image_transport's names, `/<base>/image_raw`, its compressed or its
compressedDepth form with `/<base>/camera_info`, becomes the stream `<base>` of ours. A compressedDepth form is
decoded and compressed again as a live camera's frames are. Other topics play on their keys and their ROS topics.
A topic that is not camera or sensor data plays only when it is confirmed. It then plays as `ros2 bag play` plays
it, as a plain recorded sample. Stock ROS readers take such a replayed command, and Durchblick's command readers
refuse it ([recording guide](../guides/recording.md#playback)).

The terminal interface lists such cameras in its Rerun tab below their topics' namespace, marked `(ROS)`, without
transforms. Its Graph titles the session of a ROS node that publishes them by the node's name, marked `(ROS)`, and
lists its camera topics in the box.

### Read an Isaac ROS node's output

An Isaac ROS node on `rmw_zenoh_cpp` reaches our programs through the same router. Its output topics keep the node's
own names. Read them as ROS topics, with no remap. A `ResizeNode` of `isaac_ros_image_proc` that reads our test
camera publishes `/resize/image` and `/resize/camera_info`:

```bash
ros2 component load /container isaac_ros_image_proc nvidia::isaac_ros::image_proc::ResizeNode -n resize \
  -r image:=/test/camera/color/image_raw -r camera_info:=/test/camera/color/camera_info \
  -p output_width:=320 -p output_height:=240
xblick hz /resize/image
```

```python
resized = db.ImageSubscriber(session, "/resize/image", transport="auto", camera_info=True)
```

The frames arrive as plain CDR, with the input's stamp and frame id and the scaled camera_info. `ros2 topic list`
shows the names of other nodes' outputs. The `ResizeNode` of Isaac ROS 5.1 publishes its output from host memory, so
a reader with a `device` gets the bytes as well ([GPU frames from ROS publishers](#gpu-frames-from-ros-publishers)).

A Lyrical publisher sends images, compressed images and clouds on [addresses](../concepts/addresses.md) below the
topic's key, one for each kind of subscriber. Our readers of these types announce themselves as subscribers that
take plain CDR. A Lyrical publisher then sends them the bytes on the topic's key with the suffix `/_buf_cpu`. An
image reader with a `device` announces itself as one that takes CUDA buffers, and reads its own address
`/_buf/<its gid>`. Our readers also read the topic's key, on which a Lyrical publisher sends while it has not seen
every reader yet.

## Several cameras and tf

All transforms go to ROS's global `/tf` and `/tf_static`, as tf2 and rviz expect. Durchblick follows ROS's model of
camera frames:

- Each camera owns its frame names: a base frame of its own and its internal frames below it, such as the optical
  frames of its streams. A camera driver of ROS does the same (`camera_link`, `camera_color_optical_frame`, with a
  prefix per camera).
- The program that knows the robot sends one link from a robot frame to the camera's base frame, on `/tf_static` for
  a camera fixed to the robot, on `/tf` for one that moves.
- No frame gets two parents. tf2 keeps one parent per frame.

So a camera names its frames after itself and never after a frame of a robot model. `xblick test-camera`,
`xblick cam`, `xblick video` and the C++ tool `xblick-cpp-camera` name a stream's frame after the stream by default,
with `/` written as `_`. The test camera's stream `test/camera/color` has the frame `test_camera_color`, and with
`--pose` also `test_camera_color_optical` below it. The point cloud node takes the frame of its depth camera. Give
another name with `--frame-id`. A reader of transforms keeps every transform of `/tf` and `/tf_static`, as a ROS tf
buffer does. Its `camera` argument names no topic.

A program checks its transforms in two ways and writes one error line per frame:

- It gives one frame two parents itself.
- Another program sends one of its fixed frames on `/tf_static` with another parent or another transform. The
  program reads `/tf_static` for this from its first fixed transform on. A program without fixed transforms reads
  nothing. Both programs write the line.

The line names the frame, both parents and the node that sent each of them, such as `ROS /tf_static: frame
'camera_link' has parent 'world' from node /cam1/xblick_cam and parent 'base_link' from node /robot/bridge`.

The transforms still go out, so tf2 shows the clash too. A clash on `/tf` between two programs is not checked.

A camera publishes its fixed transforms once. On ROS's `/tf_static` they stay in the cache of its publisher, so a ROS
subscriber that starts later gets them. Our reader gets the transforms of ROS publishers that started
before it in the same way.

## The clock

A ROS node with `use_sim_time` reads ROS's global `/clock`. Our worlds publish their clock on `/<world>/clock`.
Start the program that publishes the clock with `--ros-clock <world>/clock`, such as `--ros-clock sim/clock`. That
topic then also goes to `/clock`, with the same messages and a publisher of its own, and ROS nodes need no remap.
The topic must be of type `rosgraph_msgs/msg/Clock`, else the program stops with one line. A program that has no
publisher of that topic 1 s after its start writes one warning line and goes on, because a simulation may publish its
clock later. The option names one topic and chooses nothing by itself. Give it to one program per domain, because ROS
has one `/clock` per domain.

## Parameters and services

A node's parameters are served by its ROS node ([One node per program](#one-node-per-program)), with the six
parameter services of ROS 2. `ros2 param
list`, `get` and `describe` work on it. Its ROS services refuse every set with a reason, unless the node was started
with `--ros-params-writable`.

A set is a command. Our own callers send it with node and deadline after ROS's 33 bytes, and the
node checks both ([protocol](../concepts/protocol.md#a-commands-node-and-deadline)). Our callers also count the nodes
of the name first and send nothing when more than one answers. A ROS client does none of this. With
`--ros-params-writable` a ROS client's set is therefore unchecked and uncounted:

- The node executes it without a node check and without a deadline.
- Every node of that name gets it and executes it. Two nodes of one name both change, and the ROS client shows one
  success.

Read-only access (`--params-read-only`), read-only parameters, types, ranges and choices still apply. A ROS set whose
node blocks in its writer holds the parameters' lock, for our own calls too. Each round, a node answers at most four
calls per ROS service, so a ROS client that floods it does not starve our own calls (Python; C++ answers each call
at once, [C++ and ROS 2](#c-and-ros-2)). While sets through ROS are off, a ROS client's describe shows every parameter
read-only, so that a ROS tool offers no field that every set refuses.

`ParameterClient(session, <ROS node>)` and `xblick param --node <ROS node>` read and set the parameters of
any ROS node. A set goes out only after exactly one node answered a list_parameters read. This check is best effort.
The set then goes out once and carries no deadline.

Every service with a message type is a ROS service. A service without one stays on our own key.

| Service | ROS |
| --- | --- |
| parameters (`rcl_interfaces/srv/*`) | ROS services of the node |
| a controller's `/<robot>/controller/<instance>/torque_step` (`xblick_msgs/srv/TorqueStep`) | a ROS service, readable for a ROS node once a package `xblick_msgs` exists |
| a controller manager's `/<robot>/controller_manager/<service>` (`controller_manager_msgs/srv/*`, and `xblick_msgs/srv/*` for creating controllers and reading configs) | ROS services, served by a robot's software or a bridge to it |
| the recorder's control (own key `xblick/<domain>/<name>/control`, text or JSON) | not offered, no ROS type |

A command service, such as a parameter set, a controller switch or a torque step, checks the node and the deadline
that our caller puts after ROS's 33 bytes ([Commands](#commands)).

## One router for both

A Zenoh router serves our programs and ROS nodes alike. Both default to port 7447, so run one router per PC: either
`xblick router` or ROS's `rmw_zenohd`. Our programs find `rmw_zenohd` there without options, and ROS nodes find
`xblick router` with their default configuration. On another port, give both sides the same endpoint: our programs
`--connect`, ROS nodes their Zenoh configuration.

## Try it with ROS 2's tools

These commands need a shell with ROS 2 Lyrical (such as `source /opt/ros/lyrical/setup.bash`) and
`RMW_IMPLEMENTATION=rmw_zenoh_cpp`. Keep `ROS_DOMAIN_ID` the same in both shells, or pass `--ros-domain`.

Add `--no-daemon` to `ros2 topic echo` and `ros2 topic info -v`. With the daemon, Lyrical's `ros2`
command stops there with `unknown tag 'rclpy.topic_endpoint_info.TopicEndpointInfo'`, also between ROS nodes alone.
`ros2 topic echo` with an explicit QoS option, such as `--qos-durability`, works with the daemon. `ros2 topic hz` has
no `--no-daemon` option and works without it. `ros2 node list`, `ros2 topic list` and `ros2 param` work either way.

1. Start one router: `xblick router`, or `ros2 run rmw_zenoh_cpp rmw_zenohd`.
2. Start a test camera with a fixed pose:

   ```bash
   xblick test-camera --pose 0 0 1.5 0 10 0
   ```

3. Look at it from ROS 2:

   ```bash
   ros2 node list                                   # /test/camera/xblick_test_camera
   ros2 topic list                                  # /test/camera/color/image_raw, .../camera_info, /tf_static, ...
   ros2 topic hz /test/camera/color/image_raw
   ros2 topic echo /test/camera/color/camera_info --once --no-daemon
   ros2 topic echo /tf_static --qos-durability transient_local --once
   ros2 run tf2_ros tf2_echo world test_camera_color_optical
   rviz2                                            # Image display on /test/camera/color/image_raw, TF display
   ```

4. Look at a node's parameters. The record and play node has some, and it needs `xblick[record]`. It records
   every stream until you stop it with Ctrl-C:

   ```bash
   xblick record --dir /tmp/recordings
   ros2 param list /xblick/recorder
   ros2 param get /xblick/recorder rate
   ros2 param set /xblick/recorder rate 2.0         # refused: sets through ROS 2 are off on this node
   ```

   A node of another repository works the same way under its parameters' name, such as `/test/camera/yolox` for
   `xblick-yolox --camera test/camera`. Start it with `--ros-params-writable` to allow ROS's sets.

5. Read a ROS node's parameters from Durchblick:

   ```bash
   ros2 run demo_nodes_cpp parameter_blackboard
   xblick param --node parameter_blackboard
   xblick param --node parameter_blackboard --set use_sim_time:=true
   ```

6. Read a ROS camera from Durchblick:

   ```bash
   ros2 run image_tools cam2image --ros-args -p burger_mode:=true   # publishes /image
   xblick hz /image
   xblick list                                      # /image  Image  ros  node /cam2image
   ```

The test camera's frames are `world`, `test_camera_color` (`--frame-id`) and `test_camera_color_optical`, the
images' frame. `ros2 topic list` and `ros2 node list` show the names of other nodes.

## C++ and ROS 2

The C++ API writes the same format as the Python API, with the same keys, addresses, tokens, QoS and attachment
([C++](../reference/cpp-api.md#ros-2)). A test compares both sides byte for byte. Every session of
`open_session` is a ROS node. `CameraPublisher`, `PointCloudPublisher`, `TransformPublisher`,
`StaticTransformPublisher`, `RobotStatePublisher`, `DiagnosticsPublisher`, `ImuPublisher` and `MessagePublisher`
publish ROS topics. `Parameters` serves the six parameter services on the program's node with the same rules as in
Python, and `ParameterClient` calls them on any ROS node. A publisher that offers only its rings, such as a relay's,
sends only ring notes, which no stock ROS reader reads.

Two differences remain:

- `rmw_zenoh` keeps `/tf_static` for late subscribers with zenoh-ext's advanced publisher. zenoh-c offers it only with
  its unstable API, which its standalone release lacks. The C++ publisher answers late subscribers with its own
  cache in the same format, without sequence numbers. A ROS subscriber that starts later may therefore get the
  message twice. tf2 takes it as the same transform.
- C++ answers each ROS call at once in Zenoh's callback thread; it has no rounds and no cap per round. A ROS set whose
  writer blocks therefore also blocks that Zenoh thread, and with it the other traffic that thread delivers. A set
  refused because sets through ROS are off is refused before its parameters are decoded.

## ROS 2 on DDS

ROS 2 nodes on a DDS middleware, such as `rmw_cyclonedds_cpp` or `rmw_fastrtps_cpp`, do not reach Durchblick's
topics. Durchblick publishes on the keys of `rmw_zenoh_cpp` only. `zenoh-bridge-ros2dds` of Eclipse Zenoh maps DDS
topics to keys of its own format, which no program of ours uses. Run the ROS nodes on `rmw_zenoh_cpp`.

## GPU frames for ROS readers

A ROS 2 Lyrical subscriber can accept image data as a CUDA buffer. Such a subscriber, an Isaac ROS node for
example, receives a frame that a publisher of ours has on the GPU as a CUDA buffer. The frame then stays in GPU
memory. Every other ROS reader gets the bytes as before. Our own readers are not affected.

This uses ROS 2's CUDA buffer backend `cuda_buffer_backend` of `ros2/rosidl_buffer_backends`. The backend is
experimental upstream, and its wire format carries no version. Its released package 0.1.2 and its current source
already differ in how the reader fetches a block, and our publisher serves both forms. A later change of the backend
can break the link until Durchblick follows it.

A publisher of ours with `cuda_device` sends a frame as a CUDA buffer while all of these hold for the reader:

1. The reader runs on `rmw_zenoh_cpp` and has the backend's plugin `ros-lyrical-cuda-buffer-backend`. Isaac ROS's
   packages do not install this plugin.
2. The reader accepts the backend, for example with `acceptable_buffer_backends = "any"`.
3. The reader runs on the same PC and as the same Linux user as the publisher.
4. The publisher reaches the reader's `/dev/shm`. It reads the backend's registry there and writes each block's
   record there. By default that is its own `/dev/shm`, which a container shares with `--ipc host`. A container
   with a `/dev/shm` of its own works too: set `XBLICK_ROS_CUDA_SHM` on the publisher's side to that directory as
   the publisher sees it, such as `/proc/<pid>/root/dev/shm` for a process `<pid>` of the container.
5. The reader shares the publisher's process ids, its network namespace and its socket directory (`/tmp` by
   default) at the same path. A container needs `--pid host`, `--network host` and `-v /tmp:/tmp`. The release
   0.1.2 fetches a block through a socket file in that directory. The current source connects to a socket of the
   same name in the network namespace.
6. The reader uses the publisher's GPU. A reader that sees one GPU is compared by that GPU. A reader that sees
   several GPUs needs the publisher's `CUDA_VISIBLE_DEVICES` and `CUDA_DEVICE_ORDER`, because the backend compares
   CUDA ordinals only.
7. The reader keeps the last 59 messages of its topic at most (`KEEP_LAST` with a depth up to 59). A reader that
   keeps more, or all messages, gets the bytes, because the pool of 64 blocks cannot hold back that many queued
   frames.

A reader that accepts the backend and misses one of these conditions gets the bytes on its private address. The
publisher prints one line that names the reason.

The publisher keeps the CUDA ring as it is. While at least one such reader is there, it copies each frame on the GPU
into a block of a small pool of its own and sends the block's descriptor to the reader's private address
`K/_buf/<its gid>` ([Addresses](../concepts/addresses.md)). The reader maps the block in place. The publisher
allocates nothing before the first such reader appears, and it removes the blocks and their files when it closes.

The publisher never waits for a reader. It rewrites a block only when no reader holds the block. It also waits until
as many frames as the readers' queues hold have gone out since the block's last frame, so that no queued message
loses its block. A block that a reader holds longer than 2 s counts as free again, because a reader that crashed never
gives it back. When every block is held,
the frame does not go to these readers, and the publisher counts it. For one frame size the pool has at most the
readers' queue depth plus five blocks, and never more than 64. A 1080p `rgb8` block takes 6 MiB of GPU memory.

| Setting | Default | Meaning |
| --- | --- | --- |
| `XBLICK_ROS_CUDA` | `1` | `0` sends and takes the bytes with every ROS node |
| `XBLICK_ROS_CUDA_SOCKETS` | `/tmp` | the directory of the sockets that hand out the blocks |
| `XBLICK_ROS_CUDA_SHM` | `/dev/shm` | the ROS nodes' `/dev/shm` as our program sees it |

The Python and the C++ `CameraPublisher` follow these rules alike, and the C++ core holds them for both. In C++,
`CameraPublisher::ros_gpu_stats()` gives the counters. [Frames on the GPU](../concepts/gpu-frames.md#ros-2-readers)
explains the mechanism.

## GPU frames from ROS publishers

A ROS 2 Lyrical publisher can send image data as a CUDA buffer of the backend (`cuda_buffer_backend::allocate_buffer`).
A subscriber of ours that works on a GPU takes such a frame on its GPU, without a copy through CPU memory:

```python
gpu = db.ImageSubscriber(session, "/resize/image", transport="auto", device=0)
frame = gpu.latest(timeout=1.0)  # frame.image: a CudaImage on GPU 0
```

In C++, `ImageSubscriber(session, "/resize/image", {.cuda_device = 0})` does the same. The frame is the subscriber's
own copy on its GPU, as from a CUDA ring. A subscriber without a device gets the bytes as before.

A ROS publisher sends a frame as a CUDA buffer to our subscriber while all of these hold:

1. The publisher runs on `rmw_zenoh_cpp` with the backend's plugin `ros-lyrical-cuda-buffer-backend` and has the
   frame as a CUDA buffer. A frame in host memory comes as bytes.
2. It runs on the same PC and as the same Linux user as our subscriber, in our program's process ids.
3. It uses our subscriber's GPU.
4. It shares our program's `/dev/shm`. CUDA keeps the event that comes with each buffer there, so a container needs
   `--ipc host`.
5. It shares the network namespace (`--network host`). The release 0.1.2 hands out a block through a socket file in
   its `/tmp`, so a container with that release needs `-v /tmp:/tmp` as well.

Our subscriber enters itself in the backend's registry in `/dev/shm`, as a ROS subscriber does, and announces the
backend in its token. A publisher decides once whether it sends CUDA buffers, when it discovers the subscriber, so our
subscriber decides first, from the publishers that run at its start. When no ROS process with the backend has run on
the PC yet, our subscriber creates the registry the way the backend creates it, and a ROS process that starts later
uses it. When the entry can only be written after the token, for example because another Linux user owns the
registry, one line names each publisher that may send the bytes. When one of them meets the conditions, the entry
asks for CUDA buffers. When publishers run and none meets them, the entry asks for the bytes. When no publisher runs
yet, the entry is the one a ROS subscriber makes: a later publisher then sends CUDA buffers when its user and its
number for its GPU (its CUDA ordinal) match ours. Such a publisher on another GPU, or with another `/dev/shm`, sends
CUDA buffers that our subscriber cannot read. Our subscriber drops them, and one line says that this publisher's
frames do not reach it. Start the subscriber after the publisher, or give both processes the same
`CUDA_VISIBLE_DEVICES`.

Every other publisher sends the bytes, and the subscriber prints one line that names the reason. Our subscriber reads
a block only while it holds the backend's count in the block's record. It copies the frame and releases the count at
once, so the publisher can reuse the block. A frame whose block the publisher rewrote before the subscriber took it is
stale and is skipped.

`ImageSubscriber.ros_gpu_stats()` in Python and `ImageSubscriber::ros_gpu_stats()` in C++ give the counters.

## Wire format

The [protocol](../concepts/protocol.md#ros-2-on-rmw_zenoh) page lists the keys, the attachment, the tokens and the
type hashes. [Addresses](../concepts/addresses.md) explains the keys below a topic of a buffer type. The
[wire specification](../project/one-wire-format-spec.md) fixes every byte.

## Status and limits

- The type hashes of `vision_msgs` are those of `ros-jazzy-vision-msgs` 4.1.1. They equal the hashes of
  `vision_msgs` 4.2.0 in a Lyrical installation.
- ROS 2 Jazzy is no target. A Jazzy subscriber gets no images, compressed images or clouds from our publishers or
  from a Lyrical publisher, because it reads only the topic's own key. Other types work.
- Each `xblick` command is a ROS node while it runs, such as `/xblick_hz`. Two such commands at once share a name
  and each warns once.
- A subscriber of every key (`**`), such as the traffic meter of the terminal interface, matches every address of
  every topic. While it runs, every publisher sends its bytes and writes its rings.
- A ROS camera that `xblick record` recorded plays as a stream of ours only when its topics follow image_transport's
  names (`/<base>/image_raw` and `/<base>/camera_info`). An image topic of another name, such as `/resize/image`,
  plays on its topic as it is.
- The terminal interface's Graph marks a ROS node's session only when the routers' admin space knows the session.
- A ROS 2 reader gets GPU frames as CUDA buffers only from a `CameraPublisher` with `cuda_device`, only on
  `rmw_zenoh`, and only on the publisher's PC and GPU ([GPU frames for ROS readers](#gpu-frames-for-ros-readers)).
  Our subscribers take CUDA buffers of ROS publishers only as images, on the publisher's PC and GPU
  ([GPU frames from ROS publishers](#gpu-frames-from-ros-publishers)). Point clouds go as bytes.
  [Alternatives](../project/alternatives.md) describes the buffer backends.
- The CUDA buffer backend keeps a registry in `/dev/shm`, which the first Linux user's ROS node or GPU subscriber of
  ours creates. A ROS node of a second user with the backend then fails to start on that PC. This is a limit of the
  backend.
- [One wire format](../project/one-wire-format.md) states the design and the risks that stay.
- ROS 2 nodes on DDS do not reach our topics ([ROS 2 on DDS](#ros-2-on-dds)).
