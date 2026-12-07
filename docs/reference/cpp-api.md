# C++

The C++ API by example. It has the same topics, messages and behaviour as the [Python API](python-api.md).

The rings are implemented once, in C++ (`xblick::core`). The stream API is `xblick::xblick`, built on
zenoh-cpp. The library opens the CUDA driver (`libcuda.so.1`) at run time. It therefore loads on a host without a
GPU, and only the CUDA ring needs one.

## Use it in CMake

```cmake
find_package(xblick 0.6 REQUIRED)        # finds zenohc and zenohcxx 1.10, JPEG and PNG itself
target_link_libraries(my_program PRIVATE xblick::xblick)
```

| Target | Content |
| --- | --- |
| `xblick::xblick` | the stream API |
| `xblick::core` | the rings alone |
| `xblick::points` | the point cloud node as a library. Needs `find_package(xblick 0.6 REQUIRED COMPONENTS points)` and a Durchblick built with `XBLICK_POINTS`. |

## Publish a camera stream

```cpp
#include <xblick/camera.hpp>

zenoh::Session session = xblick::open_session({});          // the router of this PC
xblick::CameraPublisher camera(session, "cam/azurekinect/color",
                                   {.encoding = "rgb8", .frame_id = "AzureKinectCamera", .source = "robot"});
if (camera.subscribed())
    camera.publish(xblick::HostImage{pixels, height, width}, capture_ns);
```

`publish` also accepts a `DeviceImage` for a frame in GPU memory.

Publishers, subscribers and `Parameters` keep a reference to the `zenoh::Session` they are made with and use it
later, for example when the first `Parameters` rename the program's ROS node. Move the session only before the first
of them is made, and destroy it only after the last one has gone.

Set `SessionOptions::program` to the program's name (`Options::session_options` sets it). `open_session` then prints
one line on stderr, `<program>: ...`, when the options make a peer that connects only to other PCs and listens on
loopback only, as the Python commands do ([sessions](../concepts/sessions.md#which-mode-when)).

`open_session` declares the program on the network, as Python does
([protocol](../concepts/protocol.md#every-program-declares-itself)). The record takes `SessionOptions::program`
(empty: the name the program was started by) and `SessionOptions::version` (`Options::version` sets it; empty: unknown).
`CameraPublisher` and `PointCloudPublisher` add their camera's name. `xblick::add_name(session, name)` adds another.
`SessionOptions::declare = false` opens a session that declares nothing.

## Pass a camera's JPEG through

A camera that delivers JPEG needs no decoding for subscribers that want JPEG.

```cpp
if (camera.needs_pixels())
    camera.publish(decode(jpeg), capture_ns, jpeg);     // somebody wants pixels: decode once
else
    camera.publish_jpeg(jpeg, capture_ns);              // only JPEG subscribers
```

## Subscribe

```cpp
xblick::ImageSubscriber images(session, "test/camera/color", {.transport = xblick::Transport::Auto});
if (auto frame = images.latest(true, std::chrono::milliseconds(100)))
    use(frame->data(), frame->height, frame->width, frame->step, frame->encoding);
```

`SubscriberOptions` has the same fields as the arguments in Python: `transport`, `local`, `cuda_device`, `max_hz`,
`keep_recent`, `strict_hash` and `queue_depth`. `transport_reason()` states which transport the subscriber chose and
why.

`queue_depth` (default 1, also in `CloudSubscriberOptions`) is the reader's queue: its token states the depth, and
the reader keeps the newest so many frames not taken yet. Above 1, `latest(true)` hands them out oldest first, each
once, and a frame pushed out of the queue before it was taken counts in `overwritten()`. `latest(false)` is the
newest frame. `xblick-cpp-probe --queue-depth N` reads with it.
`frame->age_at_send_ns()` returns the age at send.

A ring reader listens on the ring address of its own PC only ([Addresses](../concepts/addresses.md)).
`other_pc_notes()` of `ImageSubscriber` and `PointCloudSubscriber` counts the ring notes that named another PC and
were dropped. A count above 0 points to a publisher that puts its notes on the wrong address. The reader writes one
line for the first.

A partner stream pairs its samples with the frames of a primary stream, as Python's `PartnerHistory` does
([pairing streams](../guides/pairing-streams.md)). `xblick/pairing.hpp` has the rule, in `xblick::core`.

```cpp
xblick::ImageSubscriber depth(session, "test/camera/depth", {.keep_recent = 8});
// max_offset_ns: kPairMaxOffsetNs (20 ms, as Python's default); 0 for equal stamps; std::nullopt for half the
// partner's measured period
if (auto stamp = xblick::partner_of(depth.recent_stamps(), color_frame.stamp_ns(), xblick::kPairMaxOffsetNs))
    if (auto frame = depth.at(*stamp, std::chrono::nanoseconds(0)))
        use(color_frame, *frame);
```

`partner_of` returns the stamp of the nearest kept sample within the offset, once no nearer sample can come. It
returns nothing while a nearer one may still come. Call it again when the next sample arrives. `partner_period_ns`
is the measured period.

## Transforms, IMU and diagnostics

```cpp
// the fixed poses between the camera's frames (p_parent = R p_child + t), on ROS's /tf_static
xblick::StaticTransformPublisher tf(session, "test/camera",
    {{{{now, "DepthCamera"}, "ColorCamera", xblick::Transform::from_matrix(rotation, {0.032, 0.002, 0.004})}}});

xblick::ImuPublisher imu(session, "test/camera");
if (imu.subscribed()) imu.publish(sample);              // an xblick::Imu

xblick::DiagnosticsPublisher diagnostics(session, "test/camera");
diagnostics.publish({{now, ""}, {{xblick::DiagnosticStatus::kOk, "my_camera", "30.0 captures/s", serial, {}}}});
```

A program publishes one diagnostics status per publisher, about once per second.

## Point clouds

A publisher lends you a slot of the CUDA ring. Your kernel writes the cloud directly into the slot, and readers
take it from there.

```cpp
#include <xblick/points.hpp>

xblick::PointCloudPublisher points(session, "test/camera/points",
                                       {.layout = xblick::xyzrgb_layout(), .frame_id = "AzureKinectDepthCamera",
                                        .cuda_device = 0});
if (points.subscribed()) {
    const std::uint64_t slot = points.loan(height, width);
    my_kernel<<<grid, block, 0, stream>>>(reinterpret_cast<float4*>(slot), ...);
    points.commit(reinterpret_cast<std::uint64_t>(stream), false, capture_ns);
}

xblick::PointCloudSubscriber clouds(session, "test/camera/points", {.local = xblick::Transport::Cuda});
if (auto cloud = clouds.latest(true, std::chrono::milliseconds(100)))
    use(cloud->device_ptr, cloud->height, cloud->width, cloud->point_step);     // data() for a host cloud
```

`commit` takes the CUDA stream of your kernel, so the publisher waits for exactly that work.

## Rectify an image

`xblick/rectify.hpp` computes the map of OpenCV's `initUndistortRectifyMap` from a CameraInfo, with its R and its
P: the image without lens distortion, turned into the camera of P. For the two cameras of a stereo pair calibrated
with `cv::stereoRectify`, the rectified images share their rows.

```cpp
#include <xblick/rectify.hpp>

const xblick::RectifyMap map = xblick::rectify_map(xblick::rectify_camera(info));              // once per calibration
const xblick::PixelLayout layout = xblick::rectify_layout(frame.encoding);                       // rgb8, mono16, ...
std::vector<std::uint8_t> out(std::size_t(frame.height) * frame.width * layout.pixel_bytes());
xblick::remap(map, layout, frame.data(), frame.step, out.data());
publisher.publish(xblick::HostImage{out.data(), frame.height, frame.width}, frame.stamp_ns());
```

`remap` interpolates 8-bit images bilinearly and takes the nearest pixel of 16-bit images, so that a depth is never
blended. A pixel whose point lies outside the camera's image is 0. `map.x` and `map.y` are what `nppiRemap` and
`cv::remap` take, for a remap on the GPU. `rectified_info(info)` is the CameraInfo of the rectified image: K is P's
left 3 x 3, the distortion is zero, R is the identity and P is unchanged. The right camera of a pair keeps P[3] = -f b.

`rectify_map` and `remap` are in `xblick::core` and need no messages. `rectify_camera` and `rectified_info` take a
CameraInfo and are in `xblick::xblick`. Python has the same as `xblick.rectify`.

## Queries and commands

`camera.hpp` has the two kinds of query that a program sends to other nodes. `xblick::ask` sends a read, such as an info
record or a node's parameter values. It asks again until a first reply comes or the timeout passed. `xblick::ask_once`
sends a command, such as a parameter set. It waits until the session knows a queryable for the key and then sends the
command once to each queryable of the key. It never sends the command again. A ROS service is a queryable declared
complete on the service's key, and a call with an `xblick::Attach` (a `ros::Client`'s attachment) asks every such
queryable (target ALL_COMPLETE), as a ROS client does. `xblick::ParameterClient` calls the six parameter services of a
node this way. It sends a set only after a read had exactly one answer and ended before its timeout.
This check is best effort. A second node that drops the read or starts after it still gets the set. So does a second
node that a session just opened has not linked to yet. The set then names the node that answered the read and carries
a deadline. A node on `xblick::Parameters` refuses a set meant for another node, or one past its
deadline ([Node and deadline](python-api.md#node-and-deadline)).

| Exception (base) | Sent? | Meaning |
| --- | --- | --- |
| `xblick::NotReached` (`std::runtime_error`) | not sent | no queryable became known within the timeout. You may try again. |
| `xblick::ParameterError` "not sent: ..." (`std::runtime_error`) | not sent | the read before the set showed no node or several nodes, or it was still open at its timeout |
| `xblick::ParameterError` with the node's reason | sent | the node refused it, or a read got no answer |
| `xblick::Expired` (`std::runtime_error`) | sent once | the named node refused it, because its deadline had passed. That node did not execute it. |
| `xblick::NoAnswer` (`std::runtime_error`) | sent once | no answer within the timeout. It may have been executed. A receiver that does not check the deadline may still execute it. It was not sent again. |
| `xblick::PartlyAnswered` (`NoAnswer`) | sent once | one node answered, also with an error, and the query was still open at its timeout: another node may still execute it |
| `xblick::SeveralExecuted` (`NoAnswer`) | sent once | several nodes answered: each that answered with success executed it |

All of them derive from `std::runtime_error`. `NotReached`, `Expired` and `NoAnswer` do not derive from
`ParameterError`: a caller that catches only `ParameterError` must catch them as well. `ParameterClient::last_checked()`
is true when the node of the last set confirmed that it checked node and deadline.

A receiver of commands outside this library, such as a robot's controller manager, checks node and deadline with
`xblick::CommandQuery`. It creates one from the query and its session's Zenoh id, inside the code that answers every
exception with an error reply. `CommandQuery(query, zid, what, ros_head = true, command = true)` is a ROS command
service's by default: a request without ROS's attachment, or without our command object (a stock client's), is
refused as invalid. A server that executes requests without our object passes `command = false`, a queryable on a
key of ours `ros_head = false`. The order is Python's. It calls `check_node()` when the command arrives, before
anything else, and
`check_deadline()` just before the command takes effect. A refusal is a `CommandRefused`, which `xblick::refuse(query, refused)` sends back. Every reply,
also the one to the read before the command, carries `xblick::answer_attachment(zid, checked)`. A sender of its own
uses `xblick::target_of` on the read's answer and the overload of `ask_once` with a `CommandTarget`. Python has the
same functions in `xblick.session`.

## ROS 2

Every program is a ROS 2 node on `rmw_zenoh`, and its publishers, subscribers and services are ROS entities
([xblick and ROS 2](../integrations/ros2.md), [the wire specification](../project/one-wire-format-spec.md)). There is
no other wire format. `SessionOptions::ros` holds the node's settings, by default `ros::default_options("")`: the
domain of `ROS_DOMAIN_ID`, else 0. `Options::add_session_options()` adds `--ros-domain`, `--ros-node`,
`--ros-params-writable`, `--ros-clock` and `--strict-hash` with the rules of Python, and `session_options()` fills
in `ros`. `--no-ros`, `--ros` and the setting `XBLICK_ROS` of 0.5 end a program with one line.

```cpp
xblick::Options options("xblick-mycam", "my camera");
options.add_session_options();  // also --ros-domain, --ros-node, --ros-params-writable, --ros-clock, --strict-hash
options.parse(argc, argv);
zenoh::Session session = xblick::open_session(options.session_options());
// or without Options: .ros = xblick::ros::Options{.domain = 0, .node = "my_camera"}
```

The session's first `Parameters` serve their services on its node, and a default node name becomes theirs. A stream
base without a leading `/` names the topics of one of our streams, `/<base>/image_raw`, `/<base>/image_raw/compressed`,
`/<base>/image_raw/compressedDepth` (RVL) and `/<base>/camera_info`, or `/<base>/cloud` and its forms. A base that
starts with `/` is a ROS topic of any name. `Transport::Auto` takes a stock ROS node's topic when no program of ours
publishes the stream ([Read a ROS camera](../integrations/ros2.md#read-a-ros-camera)), first the image topic, then
`compressed`, then `compressedDepth`. `Transport::CompressedDepth` reads `compressedDepth`, whose frames `decompress()`
reads (`compressed_depth()` parses the format). `SubscriberOptions::camera_info_topic` names another camera_info topic.

A reader subscribes with `*` in place of the type hash. A publisher of another hash gets one warning line, and its
samples are decoded. `SubscriberOptions::strict_hash` (or `--strict-hash` for the whole program) stops the reader at
once: `latest()` throws `ProtocolError` with both hashes. A sample of another hash that does not decode stops the
reader the same way.

A `CameraPublisher` with `cuda_device` gives stock readers that accept CUDA buffers its GPU frames as such
(`ros::GpuLink`), and `CameraPublisher::ros_gpu_stats()` gives its counters
([GPU frames for ROS readers](../integrations/ros2.md#gpu-frames-for-ros-readers)). An `ImageSubscriber` with
`cuda_device` takes the CUDA buffers of stock publishers on its GPU as frames in device memory (`Frame::device_ptr`), and
`ImageSubscriber::ros_gpu_stats()` gives its counters
([GPU frames from ROS publishers](../integrations/ros2.md#gpu-frames-from-ros-publishers)). `ros::Subscriber` with a
`cuda_device` and `ros_cuda::Receiver` are the parts below it.

`xblick::ros::of(session)` is the session's node. `xblick/ros.hpp` also has the keys, addresses, names, tokens, type
hashes, QoS strings and the attachment of `rmw_zenoh` (`ros::encode_attachment` writes every attachment: ROS's 33
bytes, then our JSON object), and `ros::Publisher`, `ros::Subscriber`, `ros::Service` and `ros::Client` for topics
and services of your own. `xblick::topics::ros_topic("track", 16282, "mask")` makes the ROS name
`/track/t_3f9a/mask` from values.

The type hashes are constants (`ros::type_hashes()`, used by `ros::hash_of`): C++ has no implementation of RIHS01.
They are Python's values of `ros.TYPE_HASHES`, ROS's types and ours (`xblick_msgs`, and our definitions of
`moveit_msgs` and `controller_manager_msgs`), and `tests/test_cpp_hashes.py` compares both tables.

### Commands

A command topic has a part `command`, such as `/<robot>/controller/<instance>/command`.
Its readers refuse the samples of a publisher of another type hash and take the others'. A command sample without
our object after ROS's 33 bytes, as a stock ROS node or `ros2 topic pub` sends it, is refused with one line. An
option to accept such commands is [issue 52](https://github.com/xblick/xblick/issues/52).

Our object carries a command object: the reader's session it is meant for, a deadline on that reader's clock, a count,
the sender's random start and the sender's session
([the wire specification](../project/one-wire-format-spec.md#910-the-command-object-on-a-topic)). A `ros::Subscriber`
of a command topic refuses a sample without it, a malformed one, one meant for another reader, one whose gid no
publisher token names, one past its deadline or more than `max_ahead_ns()` (1 s) ahead, and one whose count does not
advance from the last one of its publisher and start, or jumps more than 2^20 (`kTopicMaxCountStep`) ahead of it.
Each case has one line per publisher, `refused()` counts them and `on_refused(callback)` gets each reason.

`ros::CommandReader` is the reader a controller uses. It behaves as Python's `CommandSubscriber`, which is the
reference: one sample gets the same case in both. It wraps such a `Subscriber` and then checks the payload on
receipt, as Python does. A payload that does not decode as `moveit_msgs/msg/RobotState` is refused `payload`, and so
is one with two stamps, a joint without its position, a joint or frame twice, or poses without their frame; the
reader goes on. A wall-clock stamp more than `max_age` (0.25 s, `kMaxCommandAge`) off this PC's clock is refused
`age`. A stamp that is not newer than the last one taken from its publisher is refused `stale`; the last stamp goes
with the publisher's token. The commands that pass wait in a queue of `depth` (64 by default). A command that finds
the queue full drops the oldest waiting one, which is refused `overrun`, and waits itself, so the controller acts on
the newest target. When the application takes a command (`take()`), the reader checks the deadline and the age
again and refuses `late` or `age`. `Command::message` holds the decoded message and `Command::stamp_ns` its stamp.

`execute(run)` takes the next command and runs it. One executor runs at a time: two threads in `execute()` run one
command after the other, in arrival order, and `run` must not call `execute()` (a `RosError`). Only an exception of
`run`, the application's own code, stops the reader for good: `check()` rethrows it, the waiting and every later
command are refused `stopped` (counted, not given to `on_refused`, as in Python), and the status says so. An
exception of the `on_refused` callback is caught, counted (`on_refused_errors()`) and said once. Destroying the
reader refuses the commands still waiting as `closed`, counted and said in one line; no callback runs after the
destructor. `status_values()` gives what the controller's status on `ros::status_topic_of(topic)` must carry: the
clock (`zid`, `clock_ns`), the refusals per publisher (`refused/<gid>` = `<count> <case>`) and `commands_stopped`.
Publish them from the reader's own session: a sender takes a clock only from a status whose publisher ROS's graph
announces with that `zid`.

A reader takes the commands of one sender at a time. The first sender whose command passes every check holds it;
the commands of every other sender are refused `busy` (`kTopicBusy`), until the holder's publisher token goes or no
command of it took effect for 3 s (`kCommandHoldNs`). `take()` gives the hold right before the effect, after `late`
and `age` (`Subscriber::hold`, which checks `busy` once more), so a sender whose commands are all refused by the
reader holds nothing; a command that the application refuses after the hold holds it all the same. A program that
acts on a plain `ros::Subscriber` calls `hold(gid)` before it acts. One session has one reader of a topic: a second
`CommandReader` of the topic is refused (`RosError`) while the first takes commands.

The duties of the application that owns a `CommandReader`:

- Publish `status_values()` in the controller's status more often than every 2 s (`kClockFresh`), from the reader's
  session, and from the place where the commands are consumed, the control loop. The status tells senders that the
  reader takes commands: a status thread that goes on while the control loop stalls keeps senders sending, and their
  commands then pile up and are refused `overrun` and `late`.
- A program that takes with `take()` instead of `execute()` runs the command itself. When its own code fails, it
  calls `stop(why)`; otherwise the reader never stops and its senders go on.
- Take one command per control cycle. `while (reader.execute(...)) {}` would run every waiting command in one cycle,
  the older ones first. A controller that wants only the newest command takes until `take()` gives none and acts on
  the last one; the ones before it were taken and had no effect, which is then its own choice.

```cpp
ros::CommandReader reader(session, *part, part->node(), "/robot/controller/arms/command",
                          "moveit_msgs/msg/RobotState");
// in the control loop, once per cycle: the next command still within its deadline, in arrival order, decoded and
// checked; an exception of the lambda stops the reader and is rethrown
reader.execute([&](const ros::Command& c) { set_target(c.message); });
step_controller();
// in the same loop, at the status rate (more often than every 2 s): the status on /robot/controller/arms/status
for (const auto& [key, value] : reader.status_values())
{
    status.values.push_back({key, value});
}
```

A program on a plain `ros::Subscriber` finds the object in `Received::command` and calls
`ros::command_late(received)` right before the command takes effect; it gives `kTopicExpired` once the deadline has
passed. It must put `ros::clock_values(zid)` and `Subscriber::status_values()` into its status itself.

`ros::CommandSender` sends such commands. It follows the reader's clock in the status of `ros::status_topic_of(topic)`
and puts the object with a deadline `lead` ahead and its `start()`. `put()` returns false when it sends nothing:
- no reader is matched (the reason says when the session is connected to no router and no peer);
- no reader's clock came within 2 s;
- the reader's session announces no subscription token on the command topic;
- the reader's status says `commands_stopped`;
- several readers' clocks came and `target` names none, or the sender names none and saw two clocks at once before;
- the sender's binding ended (below);
- the deadline is out of range, or the put found no subscriber.

It then counts the command in `unsent()`, says why in `last_unsent()` and writes one line at most every 5 s. A status
whose publisher is not announced with its `zid` gives no clock (`ignored_statuses()`). `refused_by_reader()` gives the
reader's last word on this sender's refused commands.

`ready(timeout)` waits until a command can go out and the reader knows this sender: its gid in the reader's status
value `command_publishers`. Before that, the reader refuses its commands as `unknown_publisher`. Call it once at the
start; the commands are not acknowledged. `known_by_reader()` gives true, false, or none for a reader of an older
version whose status lacks the value. Against such a reader `ready()` is true once a command can go out, with one
warning line. The value names at most 16 publishers, the last announced first: when 16 other publishers came after
this one and are still there, `ready()` times out (it fails safe).

A sender is bound to one reader: to `target` from the start, else to the reader its first command went to
(`bound()`, `bound_node()`). It never moves to another reader by itself. When that reader's subscription token goes,
its status says `commands_stopped`, or it refuses this sender as `busy` (another sender holds it), the binding ends
(`binding_ended()`, one line) and every later `put()` returns false with a reason that names the bound session and
how to go on: a new sender that names the reader meant, or `rebind(node)` on purpose.
`put()` may be called from several threads. One line names the readers when more than one subscribes. The object
proves nothing about the sender ([Commands](../integrations/ros2.md#commands)).

`xblick::target_of` and `xblick::checked` take `ros_head = false` for a command on a key of ours, whose attachment is
our object alone: a C++ program sends a checked command there as Python does.

## Messages

`xblick/msg.hpp` contains the message types with the names of ROS. Tests compare their bytes with the ROS
definitions (vision_msgs 4.1.1, in `tests/data/vision_msgs`).

## Headers

| Header | Content |
| --- | --- |
| `camera.hpp` | `CameraPublisher`, `ImageSubscriber`, `StaticTransformPublisher`, `StaticTransformSubscriber`, `TransformPublisher`, `ImuPublisher`, `DiagnosticsPublisher`, `RobotStatePublisher` |
| `points.hpp`, `point_cloud_node.hpp` | point cloud streams, the point cloud node |
| `msg.hpp`, `image.hpp` | messages, encodings and codecs |
| `parameters.hpp` | parameters of a node ([parameters](parameters.md)) |
| `options.hpp` | `Options`: a program's command-line options, parsed and offered as its parameters ([a C++ program's options](parameters.md#a-c-programs-options-as-parameters)) |
| `pairing.hpp` | `partner_of`, `partner_period_ns`: a partner stream's sample of a primary frame, by stamp |
| `paths.hpp` | `cache_dir`, `data_dir`, `config_dir`, `check_node_name`: where a node keeps its files ([Where files are](files.md)), in `xblick::core` |
| `protocol.hpp` | topic names, addresses, message types and the versions of our records |
| `ros.hpp`, `ros_gid.hpp` | ROS 2 on `rmw_zenoh`: keys, tokens, attachment, the session's part ([ROS 2](#ros-2)); the gid in `xblick::core` |
| `ring.hpp`, `cuda_ring.hpp` | the rings |
