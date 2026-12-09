# Versions

*Durchblick's [overview](README.md).*

Readers and publishers of one setup run the same minor version (0.3.x): the info record's version changed with 0.3.0.
Within 0.3.x, 0.3.59 changed the rings' keys and the info record's version (3): every program of a setup runs 0.3.59
or newer. 0.4.0 to 0.4.3 speak the protocol of 0.3.59 to 0.3.68: their programs and those of 0.3.68 work together.
0.5.0 renamed every name on the wire and on disk: programs of 0.5 do not work with programs of 0.3 or 0.4.

Each version below is a heading with its release notes: one summary sentence, the sections Added, Changed, Fixed
(and Known limit), one line on compatibility. `tools/release_notes.sh <version>` prints a version's notes for its
GitHub release. The rule is in [Development](docs/project/development.md#release-notes).

## Unreleased

Every program is a ROS 2 Lyrical node on `rmw_zenoh`, and ROS's format is the only wire format: ROS nodes see its streams, transforms, parameters and commands, and it reads theirs ([wire specification](docs/project/one-wire-format-spec.md), [upgrade to 0.6](docs/guides/upgrade-to-0.6.md)).

### Added

- One wire format, Python and C++: every topic is on `rmw_zenoh`'s keys (`<domain>/<topic>/<type>/RIHS01_<hash>`) with ROS's 33 attachment bytes and our JSON object after them, and every program is one ROS node with liveliness tokens for its node, publishers, subscribers and services.
- Images, compressed images and clouds on Lyrical's buffer addresses: the bytes on `<key>/_buf_cpu`, the ring notes on `<key>/_buf_xblick_shm/<PC id>` and `<key>/_buf_xblick_cuda/<PC id>`, never on the key itself ([Addresses](docs/concepts/addresses.md)); a stock reader with a backend gets them on its private address `<key>/_buf/<gid>`.
- `--ros-domain`, `--ros-node`, `--ros-params-writable` and `--ros-clock` in every command, in every node that opens its session with `open_from_args` and in the C++ programs, also as read-only node parameters; a program prints its node and domain at the start.
- A queue depth for stream readers: C++ `SubscriberOptions::queue_depth` and `CloudSubscriberOptions::queue_depth`, `xblick-cpp-probe --queue-depth N`, and in Python `ImageSubscriber(queue_depth=N)` and `PointCloudSubscriber(queue_depth=N)` (`ros.stream_qos` and `ros.SampleQueue` beneath). The reader's token states the depth; above 1, `latest(consume)` hands out the queued frames oldest first, each once, and a frame pushed out of the queue counts as overwritten. The default 1 is the newest frame, as before.
- C++: the type hashes are constants (`ros::type_hashes()`), Python's values for ROS's types and ours; `tests/test_cpp_hashes.py` compares the two tables.
- `--strict-hash`, `strict_hash=True` and `SubscriberOptions::strict_hash`: a reader stops at a sample of another type hash (a command reader refuses that publisher's samples and goes on). Without them a reader writes one line per publisher and decodes; a sample of another hash that does not decode stops it with `ProtocolError`.
- Transport `compressed_depth` (C++ `Transport::CompressedDepth`): RVL depth on image_transport's `<base>/image_raw/compressedDepth`, and every message of that plugin (PNG or RVL, 16UC1 and 32FC1) from ROS cameras.
- ROS cameras as ROS publishes them: a name with a leading `/` is a ROS topic of any name (`/image_raw`, `/resize/image`), with its camera_info beside it or named, in Python, C++, `xblick hz` and `xblick snapshot`; with `auto`, a stream that only a ROS node publishes is read from its topics; `RGBDInputs` pairs a ROS camera's colour and depth.
- Cameras that exist only as ROS topics in the tools: `xblick list` (marked `ros`), `xblick rerun` (marked `(ROS)`), `xblick record` (under their ROS topic names, as `ros2 bag record` does), and the terminal interface.
- `xblick play` plays rosbag2 bags in the MCAP storage, the files of a split bag in the order of its `metadata.yaml`; the sqlite3 storage and rosbag2's compression are refused with one line.
- GPU frames to ROS 2 Lyrical readers that accept CUDA buffers (`cuda_buffer_backend`, experimental upstream), Isaac ROS nodes among them, from a `CameraPublisher` with `cuda_device` on the same PC, user and GPU; and GPU frames from such ROS publishers to an `ImageSubscriber` with a `device`; `ros_gpu_stats()` gives the counters; `XBLICK_ROS_CUDA=0` turns both off.
- `topics.ros_part` and `topics.ros_topic` (C++ `xblick::topics::ros_topic`) make ROS names from values, such as `/track/t_3f9a/mask`. Topics can be created and removed at run time, and a closed session leaves no token behind.
- A fixed frame that another program sends on `/tf_static` with another parent or transform is one error line, as is a frame with two parents in one program; a second ROS node of the program's name is one warning line.
- `_core.ros_gid`: the gid of a ROS entity as `rmw_zenoh` makes it, used by both languages.
- The guide [Durchblick and ROS 2](docs/integrations/ros2.md), the concept page [Addresses](docs/concepts/addresses.md) and the guide [Upgrade from 0.5 to 0.6](docs/guides/upgrade-to-0.6.md).
- Commands on a topic carry a command object, as a command service's request does: the reader's session, a
  deadline on its clock, a count per publisher and the sender's session (spec 9.10). A reader refuses a sample
  without it, a malformed one, one meant for another reader, one whose gid no publisher token names, one past its
  deadline or more than 1 s ahead, and one whose count does not advance, one line per publisher and case, counted;
  it checks the deadline again right before the effect. Python `CommandPublisher(lead, node)`, `ready()`,
  `status()`, `unsent`; `CommandSubscriber(max_ahead)`; `ros.CommandSender`; C++ `ros::CommandSender`,
  `ros::command_late`, `Subscriber::on_refused`, `Subscriber::max_ahead_ns`, `Received::command`.
- The controller's status carries `zid` and `clock_ns` (`ControllerPublisher.status`, `ros::clock_values`): the
  clock that a command sender follows for the deadline.
- A command sender sends nothing while no reader is matched or no reader's clock is known, counts those commands
  and says it in one line every 5 s; it names the readers when more than one subscribes to its topic.
- C++ `target_of` and `checked` with `ros_head = false`: a checked command on a key of ours, as Python sends it.
- C++ `ros::CommandReader`: a controller's command reader with every check of spec 9.10, a bounded queue, the
  deadline checked again when the application takes a command, `execute()`, and `status_values()` for the
  controller's status.
- The command object carries the sender's random `start` (16 hex digits); a reader keeps the counts per publisher
  and start, so that a sender started again with the same gid is taken (spec 9.10.1).
- The controller's status carries the reader's refusals per publisher gid (`refused/<gid>`) and `commands_stopped`;
  a sender reads its own (`refused_by_reader`, one warning line per reader and case).
- The controller's status names the publishers its command reader knows (`command_publishers`), and
  `CommandPublisher.ready()` waits until the reader knows the client, so that the first command is not refused
  `unknown_publisher`; once at the start, no acknowledgement per command. `status()["known_by_reader"]` says it.
  C++'s `ros::CommandReader` gives the value too, and C++'s `ros::CommandSender` has the same `ready(timeout)` and
  `known_by_reader()`. Against a reader of an older version without the value, `ready()` is true once a command can
  go out, with one warning line.

### Changed

- **Not compatible with 0.5:** programs of 0.5 and 0.6 do not exchange data. Our own keys of 0.5 and the second publication on ROS's keys are gone.
- Ring notes travel on the addresses `_buf_xblick_shm/<PC id>` and `_buf_xblick_cuda/<PC id>` of the image's and the cloud's topic, one pair per PC, as the ring keys of 0.5: a publisher sends on those of its own PC and a ring reader listens on those of its own PC; a note that names another PC is dropped, counted (`other_pc_notes`) and said once. The notes are the types `xblick_msgs/msg/ShmImage`, `CudaImage`, `ShmPointCloud2` and `CudaPointCloud2`; the rings themselves are unchanged.
- Transforms are ROS's global `/tf` and `/tf_static` (transient local); a reader of transforms keeps every transform, as a tf buffer does. Diagnostics are ROS's `/diagnostics`, with the camera or controller in `hardware_id`.
- A world's clock is `/<world>/clock`; `--ros-clock` also sends it on `/clock`.
- A simulation publishes what its controller was told on `/<robot>/commanded/joints` and `/<robot>/commanded/tf` (`topics.commanded`, C++ `protocol::kCommanded`; were `<robot>/command/joints` and `command/tf`, replacing `topics.command`): plain data, no command topics, so readers take them, `xblick record` finds them below each namespace (`<ns>/commanded/*`, was `<ns>/command/*`) and `xblick play` plays them unasked; a 0.5 recording's channels of the old names play on the new topics, also no command channels.
- RVL depth is on `/<base>/image_raw/compressedDepth`; `remote="compressed"` takes it for an RVL stream. A cloud's rays are a transient-local topic. A stream's info record has version 5.
- Our own keys (program record, info records, tokens, statuses, events, the record and play node's control, the MPS daemon) start with `xblick/<domain>/`.
- Parameters are the six ROS services of the node only, and `/parameter_events`; the `<node>/parameters` token is gone. Our callers' sets carry node and deadline after ROS's 33 bytes; a stock client's set is refused unless `--ros-params-writable`. `ParameterClient` addresses a node by its ROS name, in Python and C++.
- Command and control topics and services are ROS topics and services: `/<robot>/controller/<instance>/command`, the service `torque_step` and the services of `/<robot>/controller_manager/` (`controller_manager_msgs/srv/*`, `xblick_msgs/srv/*`). Their readers refuse the commands of a publisher of another type hash and take the others', and a command without xblick's object after ROS's 33 bytes, also a request to a command service built on `CommandQuery` (its default), is refused with one line ([issue #52](https://github.com/xblick/xblick/issues/52)).
- The versions `@1` of our message types and the encodings `application/cdr;<type>` are gone from the wire; the type and its hash are in the key.
- `xblick play` plays recordings of 0.5 on the topics of 0.6; new recordings name each typed channel by its topic with its schema and type hash, and `/tf_static` is one transient-local channel.
- A program is one ROS node that carries its publishers, subscribers and services. It takes the name of its parameters (`/test/camera/yolox`), else the program's name in the namespace of its `--camera`; `--ros-node` also takes `/namespace/NAME`.
- A name must be a ROS name of at most 247 characters.
- `xblick test-camera` names its frame after the stream (`test_camera_color`, was `TestCamera`).
- `topics.image_raw` and the other topic functions return the topic with a leading `/`; the functions of own keys take the domain first.
- C++: `SessionOptions::ros` is a `ros::Options`, always set; a subscriber callback of `ros::Subscriber` gets a `ros::Received`; `_core.protocol.TYPES` maps a name to the type name.
- `xblick list`, `hz`, `snapshot`, `param`, `recorder` and `clean` end by SIGTERM on a SIGTERM (exit status 143 in a shell), after their cleanup and without a traceback; they ended as on Ctrl-C, with a traceback and 130. Ctrl-C is unchanged. `end_on_signals` raises `node.Terminated`, a KeyboardInterrupt, on SIGTERM.
- A blocking recording checks each publisher of a topic for itself, told apart by its gid: several blocking publishers on one topic (a robot's transforms and a camera's pose on `/tf`) are no error any more. A publisher answers its count on `xblick/<domain>/<topic>/sent/<gid>`; `counts` and the ready answer's `publishers` have a level `publishers` per gid below each key ([Recording](docs/guides/recording.md)).
- Removed: `--ros`, `--no-ros` and `XBLICK_ROS`: each ends a program with one line.
- Removed: `--via-ros` of `xblick param` and `xblick-cpp-probe`; `ros_options=False` of `open_session`; `ros=True` of `TransformSubscriber`, `StaticTransformSubscriber`, `TransformBuffer` and `ParameterClient`.
- Removed: The transports `ros`, `ros_compressed` and `ros_compressed_depth` (C++ `Transport::Ros`, `RosCompressed`, `RosCompressedDepth`): one line names `raw`, `compressed` or `compressed_depth`, which read the same topics.
- Removed: `ros.mirror`, `ros.mirror_tf`, `ros.offered_topic`, `ros.Readers`, `CountedPublisher.ros_matched`; `topics.shm`, `cuda`, `cloud_shm`, `cloud_cuda`, `ring_place`, `advanced_history`; C++ `protocol::kShm`, `kCuda`, `kAnyGpu`, `kCloudShm`, `kCloudCuda`, `kAdvancedPublisher`, `kParametersToken` and `ros::mirror`, `mirror_tf`, `Readers`, `enabled_by_environment`.
- Removed: the route to ROS 2 on DDS through `zenoh-bridge-ros2dds`: the bridge does not read `rmw_zenoh`'s keys.
- Camera frames follow ROS's model: each camera owns its frame names, a robot's program sends one link to a camera's base frame; `xblick-cpp-camera` names its frame after the stream (`t/cpp/color` -> `t_cpp_color`, was `TestCamera`), and the error line of a frame with two parents names both parents and both sending nodes ([ROS 2](docs/integrations/ros2.md#several-cameras-and-tf)).

### Fixed
- `xblick rerun`: a robot's frames or another camera's pose on `/tf` no longer stop the bridge or move the camera; the static transforms of several programs are kept together; the terminal interface lists a camera's own path again (`tf (path)`, `<camera>/tf`, read from `/tf`).
- The terminal interface follows the liveliness tokens with subscribers with history; a round of its discovery missed tokens on a loaded PC.
- C++: a request with a forged list length no longer allocates far more than the request holds.
- C++: the compressed-cloud reader no longer reads freed memory: the rays table keeps its payload (`xblick-cpp-probe --points --transport compressed` ended with SIGSEGV).
- The poses of a camera and of a robot (`CameraPoses`, `RobotPoses`) are read from the global `/tf` and `/tf_static`; `TransformBuffer` always reads both.
- `xblick play` plays every channel of a recording, ours or a rosbag2 of another program (a type xblick lacks with the hash of its schema), as `ros2 bag play` does; command channels (every channel that is not camera or sensor data, below) only when asked: it lists them and asks on a terminal, leaves them out with one line without one, and plays them with `--commands` or a `--key` that names them; a put of `play` that asks for them is refused.
- `xblick play` of a 0.5 recording: a channel of our types no longer keeps its `@1` (play stopped at the compressed cloud), and a played camera has the source `play`.
- Command messages name a ROS service (`/t/node/set_parameters`) in place of its key.
- A ring reader moves to a ring that appears (a relay's) at once: a camera and a cloud publisher declare their info record and token after their publishers (an info query in between failed, and the move came up to seconds late), and a reader drops a ring note of another PC as it arrives, in Python and C++ (it replaced this PC's note of the same frame: a frame lost, or one handed out twice).
- A command that one node executed while another answered with an error raises `SeveralExecuted` (Python and C++): it raised the error, and a caller would send it again.
- `CommandSubscriber` keeps the last stamp per publisher, so that one publisher's stamp ahead does not make another's commands stale, and checks a command's age again right before its callback.
- `xblick play`: a 0.5 recording's `<robot>/controller/<ctl>/tf` and `<robot>/command/tf` keep their own topics (they went to `/tf`; the latter plays on `/<robot>/commanded/tf`); a channel of a command type (`geometry_msgs` Twist, `trajectory_msgs`, `control_msgs`) is a command channel; the record and play node takes a play that can name a command channel only as a checked query.
- C++: `CommandQuery(..., ros_head = false)` reads our command object on a key of ours, where it comes without ROS's 33 bytes (it was always invalid there).
- C++: `ask_once` and the commands on keys of ours reach their queryable (they asked only complete queryables, as for a ROS service, and ended with "no node serves").
- C++: the option structs (`SessionOptions`, `PublisherOptions`, `SubscriberOptions`, the cloud options) give every field a default, so designated initializers that leave fields out compile without `-Wmissing-field-initializers`.
- A Session in ROS 2 that a program drops without `close()` is released again when it is collected, as without ROS.
- `xblick play --loop`: a `/tf_static` held twice in a file no longer adds a gap as long as the recording between passes.
- An `xblick` command takes SIGTERM and SIGINT from the first line of the package on, before `_core`, numpy and the camera code are imported (a plain `import xblick` in a program, `xblick relay` and the terminal interface keep their signals; `python -m xblick.cli` also with combined options such as `-Im`): one that comes while it starts ends it before it begins (SIGTERM killed it, and SIGINT did nothing to a background job of a script). A command that serves until it is stopped then ends with exit code 0; `list`, `hz`, `snapshot`, `param`, `recorder` and `clean` end by that signal (exit status 143 for SIGTERM and 130 for SIGINT in a shell).
- `xblick router`, `view` and `cam` end with exit code 0 also on a Ctrl-C or SIGTERM that comes before their own handler (they ended by SIGINT), as `xblick test-camera` does.
- GPU link with ROS: a reader with a queue depth above 59 gets the bytes with one line (it got 64 GPU frames and then none); a GPU subscriber that starts before any ROS process with the backend creates the backend's registry, so later publishers send it CUDA buffers (they sent bytes, and the log said otherwise); a registry of another layout gives the bytes with one line instead of failing every publish; a reader or publisher that has not opened its GPU yet is checked again (it got the bytes for good); a buffer on another GPU of the publisher's process is refused; two GPU publishers in one process keep separate crash-cleanup lists; a socket directory that is too long is reported when the publisher is created; failures while the pool starts or creates a block leave it usable; no throwing destructors and no fd leak on import; the Python receiver waits without the GIL, and a closed link or receiver does nothing.
- The ROS graph (`ros.Graph`, C++ `ros::Graph`) knows which sessions are programs of ours from their declaration tokens, which it follows with history, instead of a liveliness query per session; a query that ended by its timeout under load no longer makes a program of ours count as a ROS camera.
- A command sender takes a clock only from a status whose publisher ROS's graph announces with the status's `zid`;
  a forged, a played or a foreign status is ignored and counted, so it no longer stops the sender. `send()` returns
  None for a command not sent, C++ `put()` false; `sent` counts only commands that went to a subscriber, and a
  negative deadline is not sent (Python).
- A count more than 2^20 above the last one taken of its publisher and start is refused: one forged sample can no
  longer block a sender for good.
- A Python command callback that raises stops the reader visibly: `check()` raises, later commands are refused
  (`stopped`) without growing the queue, and the status says `commands_stopped`.
- `CommandQuery` is a ROS command service's by default (`ros_head` and `command` on, keyword-only in Python, the same
  order in C++); C++ in the plain mode refuses a request without ROS's attachment, as Python.
- An error reply to a command while another node still holds the query raises `PartlyAnswered` (Python and C++), not
  a plain error that a caller might retry.
- A command reader's "said once" lines and per-publisher state are bounded and go with the publisher's token; two
  threads that send at once keep their counts in order.
- A command sender sends only to a reader that ROS's graph shows (a subscription token of the reader's session on
  the command topic), so a recorder, a tap or `ros2 topic echo` beside a closed or missing reader no longer makes
  `send()` report success; it stops at once when the reader's token goes (it went on for up to 2 s). A Python
  controller's status carries the clock only while a command reader of it takes commands.
- A command sender sends nothing while its target's status says `commands_stopped`, with that reason (it kept
  sending); it keeps the readers' refusals per reader and reports its target's, so a second controller's
  `not_target` no longer hides the target's stop (Python and C++).
- The controller's status keeps the `refused/<gid>` entry of a publisher with a command taken in the last 2 s before
  those of other publishers, counts the refusals of unannounced gids in `refused/unannounced` (the sender's
  `refused_unannounced`), and a stopped reader that was not closed no longer marks a working one of the same session.

- `xblick play` takes every channel that is not camera or sensor data (an allow-list by type, `recording.plain_data`) as a command channel, which plays only when confirmed: ros2_control's `/forward_position_controller/commands`, Isaac Sim's `/joint_command`, nav2's `/goal_pose`, a type of another program, actions' and services' topics, a controller's status, and a wrench, joint state or tf channel with a part `target`, `reference`, `desired`, `setpoint`, `goal` or `cmd` in its name (they played unasked); the test also takes the topic with `--prefix`.
- `xblick play` plays a confirmed command channel as `ros2 bag play` does: the recorded payload at the recorded pace, with `--rate`, `--loop`, `--key` and seeks as for every channel. Stock ROS readers take it, and xblick's command readers refuse it (`no_command`); a replay to an xblick controller is not part of 0.6 (#55). A replayed controller status keeps its values, and a live sender ignores it.
- `xblick play` binds its answer: its control key refuses a `play` request with command channels unless it was
  started with `--commands` or the answer was yes (`Recorder(remote_commands=...)`); `xblick recorder` takes such a
  checked request as before. The confirmation holds for the whole playback, also across a seek, a loop and a new
  start after the end.
- C++ `ros::CommandReader` behaves as Python's `CommandSubscriber`: it decodes the payload and refuses one that does
  not decode (`payload`) without stopping, refuses `stale` and `age` stamps, and a full queue drops its oldest command
  (`overrun`) and keeps the newest (it took stale and old stamps, stopped for good on a bad payload, and refused the
  newest commands as `full`); Python's queue has the same bound (`depth`, 64; it had none), and an exception of
  `on_refused` no longer stops the Python reader. Destroying a C++ reader is safe against a refusal in Zenoh's thread,
  refuses the waiting commands as `closed`, and `execute()` runs one command at a time.
- A command sender is bound to the reader of its first command, or the one it names, and never moves to another by
  itself: it moved to a second controller on the domain when the first one stopped or ended. When its reader goes,
  stops, or refuses it as `busy`, its commands are not sent until a new sender or `rebind(node)`; a sender that saw
  two readers' clocks at once never binds by itself (Python and C++; `status()` and C++ `bound()` report the binding).
- A command reader takes the commands of one sender at a time and refuses the others `busy` (`kTopicBusy`) until the
  holder's publisher goes or no command of it took effect for 3 s; it took two senders' commands interleaved. Only a
  command that passes every check, those right before the effect among them, gives its sender the hold (Python
  `RosSubscriber.hold`, C++ `Subscriber::hold`). A sender also reads its refusals from a reader's status without a
  clock (a reader that holds back every command) and takes no clock from it. A second command
  reader of one topic in one session is refused. A command whose publisher's token went before the hold is refused
  `unknown_publisher` at the hold; it took effect without holding the reader.
- Python: a plain subscriber of a command topic in the controller's session no longer gives its status a clock, nor
  hides the command reader's `commands_stopped`; senders kept sending to a stopped reader.
- A sender's clock of its reader is fresh on `CLOCK_BOOTTIME`, the deadline's clock (a status from before a suspend
  counted as fresh), and its line for an unmatched topic says when the session has no router and no peer instead of
  naming `ROS_DOMAIN_ID`.
- `xblick play` of a rosbag2 refuses, with the reason, a service's event topic and an action's topics, whose schema rosbag2 writes as the service's or action's definition, and a schema without a field of its own; a full type name in a schema part keeps its `srv` or `action`.

### Known limit

- Services, latched topics and actions (`xblick.services`, `xblick.actions`, 0.5.20) stay on keys of ours with 0.5's wire format; ROS 2's tools do not see them ([issue #58](https://github.com/xblick/xblick/issues/58)).
- ROS 2 Jazzy is no target: a Jazzy reader gets no images, compressed images or clouds from our publishers or from Lyrical publishers. Other types work.
- With `--ros-params-writable` a ROS client's set is unchecked and uncounted: no node check, no deadline, and every node of the name executes it.
- A command of a stock ROS node or of `ros2 topic pub` is refused; an option is [issue #52](https://github.com/xblick/xblick/issues/52).
- C++: a ROS subscriber that starts late may get a `/tf_static` message twice (zenoh-c's standalone build has no advanced publisher).
- A ROS publisher with the CUDA buffer backend decides once per subscriber: one that starts after our GPU subscriber and is on another GPU with the same CUDA ordinal sends buffers that the subscriber drops (one line says so).

Not compatible with 0.5: all programs of a setup change together, also the relay and the bridge to a robot's software; `xblick play` plays recordings of 0.5.
## 0.5.21

A canceled action goal is reported as canceled, and command services refuse calls without a target.

### Fixed

- An action's cancel answered `ERROR_REJECTED` when `on_cancel` ended the goal at once, although the goal was canceled ([#59](https://github.com/xblick/xblick/issues/59)).

### Changed

- A command service refuses a query without a target (a plain Zenoh get, `xblick service call --read`) before its handler runs; `ServiceServer(..., accept_untargeted=True)` accepts it.
- `xblick action send_goal` also cancels on Ctrl-C before the goal's accept has arrived, and a second Ctrl-C no longer stops the cancel.
- The services guide says that one thread answers all services of a node.

Compatible with 0.5.20 on the wire. A program that sent commands to a 0.5.20 service without a target gets a refusal.

## 0.5.20

Nodes can offer services, latched topics and ROS 2 actions of their own, and `xblick` calls them.

### Added

- `xblick.services`: a node's own services (`ServiceServer`, `ServiceClient`, reads and commands) and latched topics (`LatchedPublisher`, `LatchedSubscriber`).
- `xblick.actions`: ROS 2's actions with goals, feedback, results and cancels (`ActionTypes.of`, `ActionServer`, `ActionClient`).
- `xblick.msg.PythonMessage`, the base of a message type that only Python knows, with action_msgs' `GoalStatusArray` and `CancelGoal` and std_srvs' `Trigger`.
- `xblick service call` and `xblick action send_goal`, as `ros2 service call` and `ros2 action send_goal`.
- `std_msgs/msg/String` (`xblick.msg.String`), recorded with its ROS definition.

### Changed

- `xblick record` also records `<namespace>/episodes/events` by default.

Compatible with 0.5.19: existing keys and messages are unchanged. Services and actions use new keys that older programs ignore.

## 0.5.19

A message from the network with a forged sequence count is refused at once.

### Fixed

- Messages read from the network (Python and C++): a sequence count whose elements cannot fit in the bytes left is refused at once (`CdrError`), so a forged count no longer builds objects until the data runs out. In Python a string that is no UTF-8, a `JointState` with lengths that `write` refuses and a `RobotState` with attached collision objects or mismatched multi-DOF lengths are `CdrError`s too (`JointState` failed only when written again, as in `xblick play --loop`).

Compatible with 0.5.18: nothing on the wire changes.

## 0.5.18

A script that ends without closing what it opened no longer aborts now and then at its end.

### Fixed

- The threads of a `FrameHistory`, an `Overlay`, a node's `Parameters`, a `CommandSubscriber`, a `StaticTransformSubscriber`, a recorder and the Rerun bridge, and the readers of queries still open, are stopped and waited for when a script ends without closing them, within the same 5 s as its sessions. One of them inside a Zenoh call or a ring read when Python finalised aborted the program now and then ("FATAL: exception not rethrown", "terminate called without an active exception").
- A `FrameHistory` left open no longer ends the program with a nanobind leak report, and a `StaticTransformSubscriber` left open no longer with a traceback ("session closed").
- `xblick test-camera` ends with exit code 0 also when SIGTERM or Ctrl-C comes while it starts (it ended by SIGINT).

Compatible with 0.5.17: nothing on the wire changes.

## 0.5.17

A script that ends without closing what it opened now exits. 0.5.16 was not released.

### Fixed

- A script that ends without closing its session or subscriber no longer hangs at interpreter exit. That close takes at most 5 s; a stalled Zenoh then ends the program with exit code 1 and one line on stderr.
- A session dropped without `close()` no longer aborts the program now and then at its end ("FATAL: exception not rethrown"): its declaration is undeclared when the session is dropped.

Compatible with 0.5.15: nothing on the wire changes.

## 0.5.16

Not released: a test failed on CI. Its changes are part of 0.5.17.

## 0.5.15

`xblick play` shows photos and phone videos upright, and a command without its extra prints the install command that
works for your installation.

### Fixed

- `xblick play` turns and mirrors each image of a directory or glob as its EXIF orientation says. A phone's portrait photo becomes a portrait stream, with the size and `camera_info` of the upright image ([videos](docs/guides/video.md#what-counts-as-a-video)).
- `xblick play` applies a video's display matrix in the same way, so a phone's portrait video plays upright. It refuses a display matrix that turns by an angle other than a multiple of 90 degrees or that scales.
- `xblick rerun` (also from the terminal interface), `record`, `play`, `cam` and `relay` without their extra name it and print the command that installs it. A uv tool or a pipx application gets one command, which keeps the extras installed now. Any other installation gets one line each for pip, `uv pip` and `uv add`, a checkout also its `uv sync`. Up to 0.5.14 they printed only `pip install`, which a uv tool does not have.
- A node's message for gated weights gives a login that works for its installation: the `hf` of its environment, else `uvx --from huggingface-hub hf auth login`, or only `HF_TOKEN` where huggingface_hub is not installed. Up to 0.5.14 it named `.venv/bin/hf`, which a uv tool does not have.

Compatible with 0.5.14: nothing on the wire changes.

## 0.5.14

`xblick play` gives each of any number of videos its own camera, calibration and pose, so that two videos make a
calibrated stereo pair, and all three camera commands say plainly when they assume a calibration.

### Added

- `xblick play --pose X Y Z YAW PITCH ROLL`, once per video: the video's fixed pose on `<camera>/tf_static`, as `xblick cam --pose`.
- `xblick test-camera --camera-info FILE` and `--hfov`: the same calibration reader as `xblick cam` and `xblick play`.
- The video guide's section "A stereo pair from two videos".

### Changed

- One rule for every option of a video: once per video, once for all, or not at all; another count is refused at the start. `--camera`, `--fps`, `--size`, `--scale`, `--hfov` and `--vfov` now also take one value per video.
- Without a calibration, `xblick play`, `xblick cam` and `xblick test-camera` say in their start line which field of view they assume (unchanged: 60 degrees horizontal, the test camera 60 degrees vertical).
- The README's first shield shows the latest GitHub release.

### Fixed

- `xblick recorder play` with options of videos was refused by the play node.

Compatible with 0.5.13: nothing on the wire changes.

## 0.5.13

A command names the node it is meant for and carries the deadline at which its caller stops waiting; Durchblick's parameter servers and record and play node refuse it when it is meant for another node or late.

### Fixed
- **A parameter set or a record and play command whose deadline has passed when the node comes to act on it is refused, so that a busy node no longer executes it after the caller's `NoAnswer`; the caller raises `Expired` (#1) ([node and deadline](docs/reference/python-api.md#node-and-deadline)).**
- **A command names the session that answered the read before it; a second parameter server or record and play node on the key that the read missed refuses it on arrival: only the named node executes it (#2).**
- A program's declaration no longer raises "Already mutably borrowed" in its thread when it closes (#19).

### Added
- The deadline is converted into the receiver's clock with the clock reading in its answer to the read: the clocks of two PCs need not agree, only run at the same rate.
- `xblick.session.CommandQuery`, `answer_attachment` and `refuse` (C++ `xblick::CommandQuery`) for receivers outside Durchblick; a robot's controller manager and torque-step server check only once their code uses them.
- `ParameterClient.last_checked` and `ControllerManager.last_checked` (C++ `ParameterClient::last_checked()`, `xblick-cpp-probe --set`: `checked`): the receiver confirmed that it checked node and deadline.

### Changed
- `NoAnswer` after a command with a deadline says that the command may still be executed unless its receiver checks the deadline, which the caller cannot tell.

### Known limit
- A receiver whose code does not check, older or not, executes a command as before, also after `NoAnswer`; a set of several parameters is checked once, before its first writer; a `play` builds its new playback after the check, which can take longer than the deadline.

Works with programs of 0.5.0 and later: node and deadline travel in attachments that older programs ignore, and a command to a receiver that does not announce the check carries none.

## 0.5.12

`xblick clean` finds the rings that killed publishers left in `/dev/shm` and removes them, judged by each ring's creator and never by its name.

### Added
- A ring records its creator (process id and start time) and the time of its last frame in reserved bytes of its header, and its creator holds a lock on the ring file while it lives ([rings left behind](docs/concepts/rings.md#rings-left-behind)).

### Changed
- New command `xblick clean`: lists the rings on this PC with creator, last frame and state; `--remove` removes those whose creator is gone and that no process maps, never one of a living creator or of another user ([command line](docs/reference/cli.md#xblick-clean-rings-)).

### Fixed
- `xblick rerun` without a selection: a row of the "rates and ages now" table whose publisher ended says "ended" with the time of its last sample (#17).
- The screenshots of the terminal interface in the documentation showed the host id of the PC that made them (#18).

### Known limit
- A ring of a program of 0.5.11 or older has no creator record: `xblick clean` lists it as "unknown" and removes it only with `--force` and its name.

Works with programs of 0.5.0 and later; nothing on the wire changed, and older programs ignore the creator record and the lock.

## 0.5.11

A fixed camera gets its pose in the room, nodes find a camera's pose with one lookup whether it is fixed or moving, and pairing by stamp has a fixed default offset.

### Added
- `xblick cam --pose X Y Z YAW PITCH ROLL` publishes a fixed camera's pose in the room once on `<camera>/tf_static`, with the step to its optical frame `<frame id>_optical`, in which the images then are; `xblick test-camera --pose` as well ([guide](docs/guides/cam.md#a-fixed-pose-in-the-room)).
- `xblick.poses.TransformBuffer`: a transform between a camera's frames at an image's stamp, from its `tf_static` (valid at every stamp) and `tf` (interpolated, never extrapolated); a missing one raises `TransformError` with one line naming the frames ([writing nodes](docs/guides/writing-nodes.md)).
- `xblick rerun` draws a camera whose `tf_static` places it in `world` at that pose, z up.

### Changed
- `PartnerHistory` and `RGBDInputs` pair within 20 ms by default (`history.PAIR_MAX_OFFSET_NS`, C++ `kPairMaxOffsetNs`). Half the partner's measured period was the default: 16.7 ms at 30 Hz, below the Azure Kinect's colour-depth stamp difference of up to 17 ms. It is still `history.HALF_PERIOD` (#16).
- `rgbd.collect_views` finds the camera's pose with `TransformBuffer`, so views of a fixed camera with `--pose` work.

Works with programs of 0.5.0 and later; nothing on the wire changed.

## 0.5.10

The terminal interface's Rerun tab lists everything `xblick rerun` can show as an entry of its own, and the selection of a running `xblick rerun` changes without touching the viewer's layout.

### Added
- `xblick rerun --bodies KEY`, `--imu KEY` and `--diagnostics KEY` name body tracking results, a camera's IMU and its diagnostics; `--no-transforms CAMERA` leaves out a camera's `tf_static` and `tf` ([viewer guide](docs/guides/viewer.md#choose-what-it-shows)).
- The selection of `xblick rerun` is a set of live parameters of its node `xblick/rerun` (`--name`): a set subscribes to a new topic and unsubscribes from a removed one at once; `drawn_over` names the images each result is drawn over ([viewer guide](docs/guides/viewer.md#change-the-selection-while-it-runs)).
- Rerun tab: a tree by camera and node, one entry per stream, result, transforms, IMU, diagnostics and pose topic, each with a note on what the viewer makes of it, such as "drawn over color" ([guide](docs/guides/tui.md#rerun)).
- Rerun tab: while `xblick rerun` runs, a change of the marks applies at once and the options are fixed.

### Changed
- `xblick rerun` with a selection shows only what it names: a camera's bodies, IMU and diagnostics no longer come with its streams, its transforms still do. `--detections`, `--segmentation` and `--trajectory` alone are a selection. Without arguments it shows everything found, as before.
- `xblick rerun` sends the viewer its layout once, 2 s after the start (`--layout-after`). A topic added later appears in the viewer's data, and nothing the user arranged moves.
- Rerun tab: a camera's transforms are marked with its first entry and can be unmarked; a marked entry whose publisher ended says "gone since" with the time.
- Rerun tab: the header above the list counts what was found and says when it was updated and how often it updates; "Look again" is "Update list now" (`r`); the right side is headed "Options of xblick rerun".

### Fixed
- `xblick play --loop` reported a position that went down from report to report: the line names the pass, and the position is within it (#14).
- Graph tab: a selection that arrived while the interface ended raised an error.

Works with programs of 0.5.0 and later; nothing on the wire changed. Presets of earlier versions load; a preset saved now needs 0.5.10.

## 0.5.9

Every program declares itself on the network, the terminal interface's Nodes and Graph tabs show programs and names by router, and `xblick cam` offers a GPU ring.

### Added
- Every command, node and C++ tool on the library declares its program: name, version, Durchblick's version, camera or node names, host, whole command line, process id and start time, on `xblick/sessions/<zid>/program` ([protocol](docs/concepts/protocol.md#every-program-declares-itself)). Nodes get it through `open_from_args` and `node.Reporter` without a change. The command line is visible to everything on the network.
- `xblick router` carries the same record in its Zenoh metadata.
- Python `declaration.add_name`, `declaration.query`, `open_session(program=, declare=)`; C++ `SessionOptions::version`, `SessionOptions::declare`, `Options::version`, `xblick::add_name`.
- `xblick cam --cuda-device N` and `xblick test-camera --cuda-device N`: the frames also in a CUDA ring on that GPU; a GPU that cannot be used ends the command ([guide](docs/guides/cam.md#frames-on-the-gpu)).
- Graph tab: the view moves with shift and the arrow keys or a mouse drag; `0` returns to its start.

### Changed
- Nodes tab: one row per node (cameras, nodes, tools, the interface), grouped by router, the nearest first; each group's head names the router, its host, its distance in hops and its links, then the columns name, program, kind, reads, publishes. A program that declares nothing shows `–` ([guide](docs/guides/tui.md#nodes)).
- Nodes tab detail: the command line, host, process, start time, versions, every key read, published (with its readers) and answered; a router's links with their addresses.
- Graph tab: one band per router with its links; a box shows the node's name and program and the topics nobody takes; each line is one topic with how it is taken and, while `m` measures, its rate as this interface receives it. The nodes' own reports moved to the detail.
- The status line names the router the interface is connected to and counts routers, nodes and streams.

Works with programs of 0.5.0 and later: older programs neither send nor need the declaration and show `–`.

## 0.5.8

`xblick view` opens the browser by default, and `xblick cam` and `xblick view` without arguments show a list to choose from.

### Changed
- `xblick view` opens the browser by default (was VLC). VLC is `--vlc` or the key `v`; the question "open the browser view instead?" is gone, and `--vlc` without VLC is an error.
- VLC gets a rate hint measured from the stream (`--mjpeg-fps` a little above its rate), which keeps it in time; the start lines print it ([view guide](docs/guides/view.md#vlc-and-the-rate-hint)).
- A node's start line says where it reads its frames: `reading the host ring: shm (this subscriber takes frames as arrays in host memory)` instead of "works on the CPU".
- `xblick cam` without a source refuses `--format`, `--pixel-format`, `--size` and `--fps`: the list chooses the mode.

### Added
- `xblick cam` without a source: a tree of this PC's cameras, pixel formats, sizes and rates, the recommended mode marked; Enter starts at any level and prints the command that starts the same without the list ([guide](docs/guides/cam.md#choose-a-camera-and-its-mode)).
- `xblick view` without a stream: a list of the streams found; Space marks several, Right chooses the viewer, and it prints the equivalent command.
- A guide for [upgrading from 0.4 to 0.5](docs/guides/upgrade-to-0.5.md).

Works with programs of 0.5.0 and later.

## 0.5.7

Clearer messages, and Zenoh's own terms in the docs. 0.5.6 was not released.

### Added
- A node given a stream as its camera (`--camera cam/video2/color`) ends with one line that names the camera, instead of waiting.
- A notice when a program connects to another PC's router in the default mode, where it usually reaches nobody, with the three remedies.

### Changed
- `xblick cam` and `xblick test-camera` print the `--camera` value directly after the stream.
- The docs use Zenoh's terms and link Zenoh's documentation; the glossary has a table of them.

### Fixed
- The docs described Zenoh's `Timeout` reply wrongly. Behaviour is unchanged; messages now say "the query was still open at its timeout".
- A client that cannot reach its router ends with one line instead of a traceback.
- The terminal interface can end while its session is still opening.
- A node that closed its session before its parameters printed a traceback.

Works with programs of 0.5.0 and later.

## 0.5.6

Not released: a test failed on CI. Its changes are part of 0.5.7.

## 0.5.5

One fixed place for the files of nodes.

### Added
- Weights and other downloads in `~/.cache/xblick/<node>/`, files a user made in `~/.local/share/xblick/<node>/`; `XBLICK_HOME` moves both. The same rule in Python (`xblick.paths`) and C++.
- `--weights-dir` for every node.
- A page "Where files are": offline PCs, one directory for several users.

### Changed
- Weights at a node's former place are not used silently: the node prints the command that moves them.

Works with programs of 0.5.0 and later.

## 0.5.4

Small fixes for nodes.

### Fixed
- A node started in the background of a script ends on Ctrl-C, as the commands do since 0.5.3.
- The hint for missing weights names the full command, with the options that select them.
- The terminal interface's guide stated an outdated rule for programs that only connect.

Works with programs of 0.5.0 and later.

## 0.5.3

A router and a viewer in the package: `xblick router`, `xblick view`.

### Added
- `xblick router`: a Zenoh router from the package; no separate `zenohd` download.
- `xblick view`: camera streams as MJPEG over HTTP, in VLC or a browser grid. Nothing is opened on a PC without a display.
- `xblick.weights`: the nodes' download of model weights (checksums, a lock, `--download-only`, `--no-download`).
- `xblick.overlay`: an image with a node's results drawn in, published only on request (`--overlay`).
- The conventions for nodes in `AGENTS.md` and the docs.

### Fixed
- A program with `--connect` and without `--listen` reached nobody behind a router. It now listens on a free local port.
- Commands started in the background of a script end on Ctrl-C.

Works with programs of 0.5.0 and later.

## 0.5.2

**Safety fix: update from 0.5.1.** 0.5.1 could send a parameter set several times.

### Fixed
- **Commands are sent exactly once.** In 0.5.1 a parameter set was sent again every 250 ms while no reply came. Do not use 0.5.1 to set parameters of a robot's controllers.
- A command's outcome has its own error type: `NotReached` (not sent), `NoAnswer` (sent once, no answer: it may still be executed), `PartlyAnswered`, `SeveralExecuted`. Python and C++.
- A command is refused before it is sent when more than one node answers for its key (a best-effort check).

### Added
- `xblick cam --reconnect`, `--option KEY=VALUE` for FFmpeg settings, and `--mjpeg passthrough` (opt-in).
- `xblick cam` and `xblick test-camera` print their stream and the `--camera` value for a node.

### Changed
- Examples in the docs use neutral names (`test/camera`, `cam/...`).
- C++: `ParameterClient` throws `NotReached` and `NoAnswer`, which are not `ParameterError`.

### Known limit
- A command has no expiry: a busy receiver may execute it after the sender gave up ([#1](https://github.com/xblick/xblick/issues/1)).

Works with programs of 0.5.0 and later.

## 0.5.1

A live camera as a stream: `xblick cam`.

### Added
- `xblick cam`: any camera FFmpeg opens (a webcam, a capture card, an RTSP or HTTP stream). Without a source it lists this PC's cameras to choose from. Needs `pip install "xblick[cam]"`.

### Changed
- Default stream names without "robot": `xblick test-camera` publishes `test/camera/color` (was `robot/test_camera/color`); `xblick cam` publishes `cam/<device>/color`.

### Fixed
- `xblick param` timed out behind a router.
- `xblick play` failed on a relative path with a directory.
- A timeout prints one line instead of a traceback.

Works with programs of 0.5.0 and later.

## 0.5.0

Every name is now `xblick`. Programs of 0.5 do not work with programs of 0.3 or 0.4.

### Changed
- **Breaking:** every name in code, on the wire and on disk is `xblick`: the package and command, the C++ namespace and headers, the CMake package, the programs, the message types and the rings. Update every program and node of a setup at once; the [upgrade guide](docs/guides/upgrade-to-0.5.md) lists each old and new name.
- Recordings of 0.4 still play; `xblick play` serves their streams as plain topics.
- The repository is `github.com/xblick/xblick`; node repositories are `xblick-<name>`, the relay is `xblick-relay`.

Works with programs of 0.5.0 and later.

## Earlier versions

* **0.4.3** The first version on PyPI. The distribution is `xblick` there (`pip install xblick`; PyPI does not allow
  the name `blick`); the module `blick` and the command `blick` keep their names. The extra `xblick[relay]` installs
  the relay as the package `blick-relay` (PyPI, 0.3.1 or newer of its 0.3 line), which `blick relay` starts. The sdist
  no longer carries the wheels of a build that wrote to `dist/` in the checkout, and `tools/build_wheels.sh` fails if
  it does. The library is that of 0.4.2.
* **0.4.2** `blick relay [arguments]` starts the relay program `durchblick-relay` with the arguments as they stand
  (it replaces the `blick` process). It looks for the program in the installed package `blick-relay` first, then on
  `PATH`, and fails with a message that names `pip install "xblick[relay]"` and the CMake build when neither has it.
  The extra `xblick[relay]` installs `blick-relay` 0.3.1 or a newer 0.3 version, a wheel with the program and
  `libzenohc.so`. The first version on PyPI: wheels for CPython 3.10 to 3.13 (manylinux_2_28, x86-64) and the sdist,
  built by `tools/build_wheels.sh` and published by `.github/workflows/publish.yml`. The wheels carry the licences of
  nanobind and robin-map, which `blick._core` contains (`NOTICE`). Compatible with 0.4.1, 0.4.0 and 0.3.68.
* **0.4.1** Fix: a subscriber with `transport="auto"` that moved to another transport could hand out a frame
  twice, or an older one after a newer. Such a move happens from the network to a relay's ring and back. The
  subscriber compared the stamps of the two routes only until the new one delivered its first sample. It also
  accepted the old route's samples until that route's subscriber was undeclared. A relay's ring lags the network, so
  its first frames are ones that the network handed out already. Now the subscriber leaves out the old route's
  samples from the new route's first sample on, also those that Zenoh delivers while the old subscriber is
  undeclared. It compares the new route's samples with the newest frame handed out until one is newer, for at most
  2 s, and leaves out those that are not newer. On the new route, a stamp more than 2 s behind the newest one is a
  restart of the stream, and the subscriber hands it out at once. The old route's restarted frames come again by
  the new route. During a move the stamps handed out only grow, except after a restart of the stream. What remains
  is listed under "Status and limits" in `docs/concepts/transports.md`: copies more than 2 s behind count as a
  restart, a new route that pauses for more than 2 s hands out older frames again, frames with one stamp pause for up
  to 2 s, and a frame can be lost when the new transport is ahead. Python and C++ behave alike, with the window as an
  integer of nanoseconds in both. The C++ rule has a test of its own (`cpp/tests/test_latest.cpp`).
  `test_auto_moves_to_a_ring_that_appears_and_back` failed this way once on a 2-core CI runner. With the ring one or
  two frames behind the network it failed every time. Compatible with 0.4.0 and 0.3.68.
* **0.4.0** The Python package and its command are `blick`: the distribution `blick` (`pip install blick`), `import
  blick` (was `import durchblick`), the extension `blick._core`, the command `blick` (the command `durchblick` is
  gone). **Breaking for Python code and scripts:** replace `durchblick` by `blick` in imports, dependencies and
  command lines. The logger is `blick`. Unchanged: the protocol and every name on the wire or on disk (Zenoh keys,
  ring names, `durchblick_msgs`, the info record's `durchblick` version field, the recorder's node namespace
  `durchblick`, the MCAP library name, the presets directory), the `DURCHBLICK_*` variables, and the C++ side
  (namespace, include directory, CMake package and targets, tools). `blick mps` still prints `durchblick mps: ready`.
  The C++ package version is 0.4.0, so `find_package(durchblick 0.3...)` no longer accepts it (the version file
  requires the same minor version): ask for 0.4. The repository has no robot framework in it: the ArmarX integration
  lives in durchblick_armarx. Examples use the namespace `robot` (`blick test-camera` publishes
  `robot/test_camera/color`). CI on GitHub Actions with a check that no internal
  names enter the repository (`tools/check_references.sh`). Licence: Apache-2.0 (`LICENSE`, `NOTICE`).
* **0.3.68** Pairing by stamp without a wasted frame, also with an explicit offset and in C++: from a steady partner
  (the steps of its kept stamps within a tenth of their median), a nearest sample at most a quarter of the smallest step
  before the primary stamp pairs at once, with the default offset and with an explicit `max_offset_ns`. A partner that
  skips camera frames (a node's depth of some frames) is not steady and waits, as 0.3.65 did: its next sample may be the
  primary frame's own. 0.3.66 judged by the median step alone, and it kept waiting for the next sample (a whole period)
  with an explicit offset. durchblick-objectpoints (`--max-offset-ms 5`) on Fast-FoundationStereo depth stamped 1.7 ms
  before the colour frame waited 67 ms per frame at 15 Hz. The rule is C++ now: `partner_of` and `partner_period_ns` in
  `durchblick/pairing.hpp` (`durchblick::core`, in Python `_core.partner_of`). `PartnerHistory` and the point cloud node
  call it, so both pair alike. Before, the point cloud node waited for a later colour sample whenever the nearest one
  lay before the depth stamp, and it compared with the last sample to arrive instead of the newest stamp. Until two
  samples give a period, a partner waits as before. The point cloud node refuses a negative `max_offset`. Documentation:
  Fast-FoundationStereo stamps its depth and disparity with the left frame's stamp, no longer with the mean of the
  pair's stamps, so depth and left image pair by equal stamps. ArmarX integration: see durchblick_armarx.
  Fix: the C++ `CameraPublisher` and `PointCloudPublisher` undeclare their `<base>/info` (and rays) queryables and
  their liveliness token first when destroyed. Before, a query answered during the destruction read freed members, because a CUDA ring's server takes up
  to 200 ms to stop. durchblick-relay 0.2.1 stopped with `std::length_error`. Compatible with 0.3.67.
* **0.3.67** ArmarX integration: see durchblick_armarx. Durchblick itself is unchanged; compatible with 0.3.66.
* **0.3.66** Pairing by stamp without a wasted frame: `PartnerHistory.partner_of` with the measured offset (the
  default) takes a nearest partner sample that lies just before the primary stamp at once, because the partner's next
  sample comes at least half its period later and cannot be nearer. It waited for that next sample, a whole period.
  On a stereo pair whose right camera stamps 0.24 ms before the left one, durchblick-fast-foundationstereo's depth came
  one frame (67 ms at 15 Hz) later than needed. An explicit `max_offset_ns` keeps the old rule. Compatible with 0.3.65.
* **0.3.65** Rectification in C++ and Python: `durchblick/rectify.hpp` (`rectify_map`, `remap`,
  `rectified_info`, in `durchblick::core` without the messages) and `durchblick.rectify` (`rectify_map`,
  `rectified_info`) compute the map of OpenCV's `initUndistortRectifyMap` from a CameraInfo: its R (a stereo pair's
  rotation), its P (with a baseline), plumb_bob, rational_polynomial and equidistant. The map equals OpenCV's within
  0.002 px. `remap` interpolates 8-bit images bilinearly and takes the nearest pixel of 16-bit ones. For nodes that
  rectify, such as durchblick-rectify. ArmarX integration: see durchblick_armarx. Compatible with 0.3.64.
* **0.3.64** Compressed point clouds in C++: `CloudPublisherOptions::rays` (`CloudRays`), `set_rays()`,
  `Transport::Compressed` and `CloudSubscriberOptions::remote` for clouds, as in Python. The point cloud node
  (`durchblick-points`) passes the rays of its depth camera, so a reader on another PC takes
  its cloud as ranges and colours, about a twentieth of the whole cloud (`--range-step`, `--jpeg-quality`). C++ and
  Python read each other's compressed clouds bit for bit. Compatible with 0.3.63.
* **0.3.63** Compressed point clouds: a `PointCloudPublisher` with `rays` (the direction of each point's ray)
  offers `cloud/compressed`, the cloud as the ranges of its points (16 bit, RVL) and their colours (JPEG of quality
  95, or PNG). The rays go once to each subscriber (`cloud/rays`). A Kinect cloud of 6.19 MB becomes 0.33 MB, in
  5 ms. `PointCloudSubscriber` with `auto` takes it from another PC where the publisher offers it (`remote`).
  Python only (C++: 0.3.64). Compatible with 0.3.62, whose readers take `raw`.
* **0.3.62** RVL for 16-bit depth on `image_raw/compressed`: `codec="rvl"` (C++ `kRvl`, `rvl.hpp`), lossless, on
  Kinect depth nine times as fast to encode as PNG (1.3 against 12.3 ms) and a fifth smaller. The message is ROS's
  `compressedDepth` with the format `rvl` (`16UC1; compressedDepth rvl`). Depth from a video (`durchblick play`)
  goes out as RVL. PNG stays for label images. **A reader older than 0.3.62 stops with an error on an RVL
  stream:** update the readers before the cameras.
* **0.3.61** ArmarX integration: see durchblick_armarx. The libraries are those of 0.3.60.
* **0.3.60** A subscriber with `auto` asks the relay of its host for a stream: it holds the liveliness token
  `<base>/want/<host>/<id>` while the stream has no source with a ring on its host (`topics.want`,
  `topics.wanted_on`, `topics.wanted_stream`; C++ `protocol::kWant`). durchblick-relay 0.2.0 runs once per PC and
  relays the streams wanted there, without being told which. Compatible with 0.3.59: a publisher or relay of 0.3.59
  ignores the token.
* **0.3.59** The rings' keys name the ring's place, and a subscriber keeps its transport up to date. **Protocol
  change: info record version 3; publishers and subscribers of 0.3.58 and older do not work with it.**
  Keys: `<base>/image_raw/shm/<host>` and `<base>/image_raw/cuda/<host>/<gpu>` (`cloud/...` alike), `<host>` the
  host's id and `<gpu>` the GPU's UUID (`topics.shm(base, host)`, `topics.cuda(base, host, gpu)`,
  `topics.ring_place`; C++ `protocol::kAnyGpu`): a descriptor reaches only readers on the ring's host, and
  publishers on several hosts (a source and relays) offer rings of one stream side by side. Every stream publisher
  holds a liveliness token on `<base>/info/<host>/<id>`; a subscriber with `auto` chooses again whenever a publisher of its
  stream comes or goes, so the order in which programs start does not matter (a relay started after its readers is
  taken; when it stops they go back to the network). While it changes its transport a subscriber reads both routes
  until the new one's first frame (at most 2 s) and hands out each frame once, by its stamp. A publisher with
  `cuda_device` needs the CUDA driver when it is made. `blick`'s key tree shows a ring's place by 8 characters.
* **0.3.58** A reader on another GPU of the publisher's host gets its frames on its own GPU, copied from GPU to GPU:
  `CudaRingReader(endpoint, target_device)` copies out of the ring with `cuMemcpyPeerAsync`, over PCIe where the two
  devices reach each other (`direct`), else through host memory. `auto` with a `device` takes the CUDA ring of another
  GPU when its process sees that GPU (`cuda (copied from the publisher's GPU ...)`), else the host ring as before;
  `local="cuda"` with a `device` delivers on that device too. A reader that asks for views (`copy=False`) gets copies
  from a ring on another GPU. `cuda_device_ordinal(uuid)`. 1080p `rgb8`, two RTX PRO 6000: 0.16 ms a frame, against
  0.53 ms through the host ring with an upload; the reader's process holds a CUDA context on the publisher's GPU
  (552 MiB there).
* **0.3.57** `durchblick::Options` (C++, `durchblick/options.hpp`): a program's options defined once (name, default and
  type, help, live), parsed from the command line (unknown, twice, out of range or choices: the reason and the usage,
  exit 2; `--help`), and declared as the node's parameters, read-only but the live ones with their writers; a value
  given at the start with `--param` or a params file becomes the option's. With the session's options
  (`--connect`, `--listen`, `--zenoh-mode`, `--zenoh-config`) and the parameters' own. `ParameterOptions`' members
  have initializers (a designated initializer may leave any out without `-Wmissing-field-initializers`). The relay,
  the Azure Kinect camera and body tracker and the rc_visard node use it.
* **0.3.56** A node's parameter services answer in a daemon thread of their own (queries from Zenoh's channels,
  looked for every 10 ms), no longer in zenoh-python's callback thread, which is no daemon: a node that ended with an
  exception before `Parameters.close()` (an interrupt while its model loads, now that nodes offer their parameters
  from the start) waited for that thread for good. `close()` may be called twice.
* **0.3.55** `Parameters.declare_options(parser, args, live=...)` declares every command-line option of a node as a
  parameter: read-only (at the next start) except the live ones, the help as description, `--param` and
  `--params-file` written back into `args`. The nodes use it, so that the terminal interface shows how each runs.
* **0.3.54** The terminal interface:
  * The Graph tab draws the sessions as boxes in columns and the data between them as arrows with labels
    (`tui_graph.py`, a small layered layout). The arrow keys or a click select a session and colour its edges. The
    mouse over an edge or a box shows its keys and how each is taken. The boxes show each session's diagnostics.
  * The Topics tab is a key tree. Enter folds a prefix. A prefix's publishers and subscribers stand once on the
    highest row below which every key has the same, in new columns "published by" and "subscribed by". Sessions
    have short names there.
  * The connect dialog opens on the endpoints with the cursor in the address field. Typing into a field selects its
    way. The interface opens the dialog by itself when it starts on this PC's router and finds nothing there.
  * `r` and the Rerun tab's "Look again" search the network at once. The tab says when it last searched.
  * `session.endpoint` gives an address without a port 7447 (`tcp/robot-pc` is `tcp/robot-pc:7447`), as
    `robot-pc` was already. It refuses an IPv6 address without brackets and an empty endpoint.
  * The Parameters tab: one line per parameter (name, field, the descriptor's text; under the field below 120
    columns). A node opens when highlighted. ↑/↓ step a number by its range's step and set it; Esc takes an edit
    back; an edited field not yet set is marked; "set" confirms a change. A bool is a one-line checkbox.
  * `tools/tui_screenshots.py` makes the screenshots of docs/guides/tui.md from a made-up network.
* **0.3.53** ArmarX integration: see durchblick_armarx.
* **0.3.52** C++ `auto` on another host refuses a source that does not offer the remote form (`compressed` by
  default) with ProtocolError, as Python's `ImageSubscriber` does, instead of waiting for frames that never come (the
  Jetson's ecam24 node in raw mode offers only `raw`). Relays' records are left out of that check.
* **0.3.51** `find_streams` (`durchblick list`, `rerun`, the recorder, the terminal interface) keeps one record per
  stream, the source's, with its relays' hosts in `relayed_by` (`durchblick list`: "relayed on <host>"); before, a
  relay's record (only rings, no `compressed`) could stand for the stream.
* **0.3.50** Queries take every reply (`replies()`, C++ and Python, without Zenoh's consolidation): with the default
  consolidation two publishers of one stream (a source and its relay) answered `<base>/info` as one, so a subscriber
  or the relay saw one of them at random; a caller that counts the answers of a service (one controller manager per
  robot) saw duplicates merged.
* **0.3.49** Relays (durchblick-relay): the C++ `PublisherOptions` take `transports` (the representations offered;
  a relay offers only its host's rings, `shm`/`cuda`) and `relayed_from` (in the info record, null otherwise), and
  `CameraPublisher::publish(image, Origin)` republishes a frame with the source's header, `seq` and `source`. C++
  `stream_infos` (info records read) and `parse_frame_attachment`. `camera_info` is declared only with a CameraInfo.
  Python's `auto` on a third host no longer refuses a stream whose relay record has no `compressed` form.
* **0.3.48** The terminal interface's Rerun tab lists pose topics (`<camera>/tf`, `<camera>/<node>/tf`, not
  `<robot>/tf`) for `--trajectory`; presets keep them.
* **0.3.47** `durchblick rerun --trajectory KEY`: poses in the world from any TFMessage topic (durchblick-vslam's
  `<camera>/vslam/tf`, `<camera>/tf` to compare) as a path with axes at the newest pose, at `trajectories/<key>`.
* **0.3.46** A robot's controller manager on Zenoh, as ROS 2's (`<robot>/controller_manager`: `list_controllers`,
  `switch_controller`, `unload_controller` with ros2_control Jazzy's controller_manager_msgs, checked byte for byte
  against rosbags; and Durchblick's `create_controller` from a type and a JSON config, `get_controller_config`,
  `get_config_file`), served by the robot's software or a bridge to it (ArmarX
  integration: see durchblick_armarx).
  Its STRICT switch refuses to activate a controller on a joint another active controller holds unless that one is
  deactivated in the same switch. Python: `durchblick.controller_manager` (`ControllerManager`, `torque_step`),
  `durchblick.controller.JointPositionSubscriber` for a joint position controller. A
  controller's `torque_step` service (durchblick_msgs/srv/TorqueStep). The shared `ros2_cdr_msgs.hpp` is version 2
  (`u16`, TorqueStep).
* **0.3.45** The messages a robot's controller speaks (Time, Header, TFMessage and its geometry, DiagnosticArray,
  JointState, WrenchStamped, MultiDOFJointState, RobotState, Float64MultiArray, the rcl_interfaces parameter messages)
  and the CDR writer and reader moved from `msg.hpp`/`msg.cpp`/`parameters.cpp` into
  `cpp/include/durchblick/ros2_cdr_msgs.hpp`, header only, in the namespace `ros2_cdr::v1` and named in `durchblick::`
  as before (no other change in C++ or Python; the bytes are the same, `test_messages`). A controller may
  carry a copy of the file without depending on Durchblick. A change of it raises `ROS2_CDR_MSGS_VERSION` (and the
  inline namespace with it). ArmarX integration: see durchblick_armarx.
* **0.3.44** Paired frames taken together, and 32 ring slots (on a robot, Boxer asked for a colour frame's
  depth after its 2D stage, about 120 ms later; the camera had reused the depth's ring slot by then, so no frame had
  depth). Image rings keep 32 frames by default (`camera.DEFAULT_SLOTS`, C++ `PublisherOptions::slots`): a reader on
  the same host has 31 frame periods, about a second at 30 Hz, instead of 3. Point cloud rings keep 4 (large, and
  nothing pairs them). A ring is allocated only for a transport somebody reads. `PartnerHistory` pairs a frame with
  the nearest partner within half the partner's frame period, measured from its samples, when no `max_offset_ns` is
  given (the new default, also `RGBDInputs`' for the depth; a segmenter's instances still pair by equal stamps): a steady partner stream pairs every frame with its nearest sample,
  whatever its fixed offset (the Azure Kinect's colour and depth_to_color: 11-17 ms), and a missing one is not
  replaced by a neighbour; an explicit value overrides it, 0 asks for equal stamps. `PartnerHistory.wait(stamp,
  timeout)` reads a frame's partner as it comes, for a node that takes a frame and then works on it;
  `RGBDInputs.take(stamp)` reads all of a frame's streams together, and `FramePreparer` uses it before any work. A
  partner overwritten in its ring before it was read counts in `PartnerHistory.lost` (`RGBDInputs.lost()`) and is
  logged at most every 10 s, with the fix (take the pair together, or more slots).
* **0.3.43** A controller's commands addressed, whole and in order (the review of 2026-11-08): one
  `moveit_msgs/msg/RobotState` per command on `<robot>/controller/<instance>/command` (joint targets and the controlled
  frames' pose targets, one stamp), instead of `<robot>/command/tf` and `/command/joints` paired by stamp, which went to
  every linked controller, split a command when a key came late and could apply an older command after a newer one. A
  stale command (stamp not newer than the last one taken) is refused, so is one whose wall-clock stamp is more than
  250 ms off the controller's clock (`CommandSubscriber(max_age=)`), a
  command is taken or refused whole (a frame or joint the controller does not have or twice, mixed stamps), one
  controller's commands are sent one at a time. New
  `<instance>/status` every 20 ms: active, level, accepted and rejected commands, the link's own refusals,
  `hardware_id` the controller's name. `durchblick.controller`: `CommandPublisher(session, robot, controller,
  root_frame)`, `CommandSubscriber(..., on_refused=)`, `ControllerPublisher.status()`, `ControllerSubscriber(on_status=)`;
  `msg.RobotState`, `msg.MultiDOFJointState`, `topics.controller_command`, `topics.STATUS`.
  `<robot>/command/*` stays what a simulation records its robot was told.
* **0.3.42** A controller on Durchblick is named by its role, below `<robot>/controller/<role>`
  (`robot/controller/arms`), as ros2_control names controllers. ArmarX integration: see durchblick_armarx.
* **0.3.41** ArmarX integration: see durchblick_armarx.
* **0.3.40** A robot's controllers on Durchblick (protocol.hpp, topics.py): what a controller is
  told on `<robot>/command/tf` (pose targets) and `<robot>/command/joints` (joint targets; the two with the same stamp
  belong together, ROS's exact-time pairing), what it reports below `<robot>/controller/<instance>`: `joint_states`,
  `tf` (per arm `<tcp>/measured`, `/reference`, `/target`), `wrench/<arm>`, `record` (every value of every recorded
  cycle), `diagnostics` and `hands/joint_states`, with the parameters `level`, `state_decimation` and
  `record_fields`. Python `durchblick.controller`: both sides of it (`CommandPublisher`, `CommandSubscriber` with the
  pairing, `ControllerPublisher`, `ControllerSubscriber`). New type
  `std_msgs/Float64MultiArray` (Python and C++, with its MCAP definition), C++ `MessagePublisher` (one ROS type on one
  key), `topics.controller()`; recordings take `<ns>/controller/**` by default. ArmarX integration: see durchblick_armarx.
* **0.3.39** Fix of 0.3.36's `local="auto"`: a subscriber without a device (`device=None`, the default; C++
  `cuda_device` unset) works on the CPU and takes shared memory, `shm (this subscriber works on the CPU)`; a CUDA
  ring only with a GPU device (`device="cuda:0"`, C++ `.cuda_device = 0`). 0.3.36 to 0.3.38 handed device arrays
  to readers that never asked for a GPU (SAM 3's test reader).
* **0.3.38** Sessions close within 5 s: `open_session` and `open_from_args` return a `session.Session`, the
  zenoh.Session with every attribute (and `isinstance(s, zenoh.Session)`) whose `close()` and the end of a `with`
  block go through `session.close(…, timeout)`; a Zenoh close that does not return (after a query it did not
  finalize) no longer blocks a program or the tests (the v0.3.37 pipeline hung in `with open_session(...)`).
* **0.3.37** Tests only: the viewer test skips without rerun-sdk (CI installs no extras), the not-found message is
  its own test; test_point_clouds waits for the cloud placed in the colour camera's frame (a race on loaded hosts).
  0.3.36's tag pipeline failed on the viewer test, so 0.3.37 is 0.3.36 released.
* **0.3.36** The play node's controls as parameters (node `durchblick/<name>`, recordings and videos): `paused`,
  `position_s` (a seek: a video from the key frame before it decoded on to the frame, a recording from its log
  time; the stamps keep growing; after the end it plays the files again), `loop` at run time, the read-only
  `duration_s` and `file`, beside `rate`; ParameterEvents when the playback changes them itself
  (`Parameters.refresh`, Python and C++); the terminal interface does not overwrite a field being edited.
  `session.replies` reads a query's channel in a short thread instead of Python callbacks (no GIL handover per
  reply; a CI runner under load had measured 12 ms). `durchblick rerun --spawn` finds the viewer next to Python
  before PATH (a venv not activated). `blick --connect ...` (and `--listen`, `--zenoh-mode`, `--config`) starts
  the terminal interface connected, a client by default with endpoints; as a peer it says when it cannot reach
  the peers the admin space shows (a tunnel), and docs/tui.md has the SSH recipe. `durchblick rerun`: rates
  (`rates/<topic>`, Hz), ages at receive (`ages_received/<topic>`), and `ages_now` as a Markdown table with the
  samples a second lost on the way (seq gaps); views named with their units. mcap 1.6 or newer. Same-host frames
  by `local="auto"` by default (Python, C++ `SubscriberOptions::local`): the publisher's CUDA ring if it is on the
  subscriber's GPU (`device`/`cuda_device`, compared by UUID: `_core.cuda_device_uuid`), else shared memory; the
  reason in `describe()`, `transport_reason` and the log; info records name the ring's GPU from the start;
  `session.close(session, timeout)`: a Zenoh close that does not return (after a query Zenoh did not finalize)
  no longer blocks the terminal interface or the tests; `session.replies` cancels a query at its deadline.
  `node.add_arguments(parser, local=...)` adds `--local` (a CPU node: `("auto", "shm")`, `--local cuda` refused). `durchblick play --cuda-device` for videos: a CUDA ring
  per stream.
* **0.3.35** Tests: a hard limit per test, pytest-timeout (a dev dependency) at 120 s, method thread: a hang prints
  every thread's stack and ends the run instead of blocking CI until its job timeout; faulthandler's dump at 90 s
  (was 300 s) before it ([development](docs/development.md)).
* **0.3.34** Queries never block beyond a deadline: `session.replies` (Python) and `durchblick::replies` (C++)
  collect a query's replies until Zenoh ends it or its timeout and as much again (at least 0.5 s) have passed, then
  go on with what came, count it and log it once per selector; every query of Durchblick goes through them (stream
  info, `find_streams`, `tf_static`, the record and play node, the terminal interface and its survey, parameters,
  liveliness). A get with timeout=1.0 had blocked for 5 min in CI ([sessions](docs/sessions.md)).
* **0.3.33** `durchblick play` plays videos and image sequences as camera streams ([video](docs/video.md); the extra
  `durchblick[video]`, PyAV): any file that is not MCAP (by its content), several at once on one clock, one stream
  each (`--stream`, `--camera` for one), stamps from the start's wall time and the frames' PTS (equal PTS: equal
  stamps; `--offset-ms`), sent at their stamps, looped together; `--camera-info` or an assumed pinhole
  (`--hfov`/`--vfov`), `--size`/`--scale`, `--start`/`--end`, `--fps`, `--frame-id`; 16-bit grey videos as
  `16UC1`; source `video`; diagnostics `play` (frames/s, decode ms, position, late frames, send skew). The play
  node's parameter `rate` changes a playback's rate while it plays (recordings too; `recording.Paced`, the pace
  both share). `durchblick record` without the extra `record` fails at its start as before; `durchblick play`
  of videos does not need it.
* **0.3.32** `Parameters.apply_all` (Python and C++) writes in the order the parameters were declared, not by
  name: a setting before its `auto_*` bool, so a control given auto at the start stays auto (before, every such
  control ended manual); a value a write changed elsewhere (the bool a setting switched to manual) is stored as it
  is now, so `apply_all` writes what the device was left with. A partner subscriber (`keep_recent`, Python and C++)
  no longer counts the samples it keeps as `overwritten`.
* **0.3.31** Node parameters as ROS 2's ([parameters](docs/parameters.md)): the rcl_interfaces messages
  (`ParameterDescriptor`, `ParameterValue`, `ParameterEvent`, the services' requests and responses) in Python and C++,
  ROS 2's six parameter services as queryables below the node, `ParameterEvent`s on `parameter_events`, the token
  `<node>/parameters`; `node.Parameters` and C++ `durchblick::Parameters` (descriptors, checks, writers and readers,
  `--param`, `--params-file`, `--dump-params`, `--params-read-only`), `ParameterClient`, `durchblick param`, the
  terminal interface's Parameters tab; `durchblick-cpp-camera --params`, `durchblick-cpp-probe --params`. The terminal
  interface takes the terminal's size also where `COLUMNS` and `LINES` are set (readline sets them for child processes
  before Python 3.13; the interface stayed at 80 x 24 then).
* **0.3.30** The age at send of every sample with an attachment (`publish_ns` minus the stamp, on the publisher's
  clock alone; `publish_ns` taken right before each transport's put, so with its encoding or ring copy, and
  `publish_called_ns` when publish was called, Python and C++): `Frame.age_at_send_ns` (Python, C++ `Frame::age_at_send_ns()`, clouds too), `stamps.age_at_send_ns`
  (`stamps.header_stamp`, which now also reads Durchblick's ring descriptors' stamps), detections publish the
  attachment; shown by `durchblick hz`, the terminal interface (median / p95 at send and at receive, ms) and `durchblick
  rerun` (`ages/<topic>`, `--no-ages`). `--max-hz` for nodes (`node.add_arguments`, `Reporter.watch`): subscriptions
  with `max_hz` (Python and C++) take at most so many frames a second, the newest, chosen by their stamps so that a
  camera's streams pair, and skip the others before decoding them; paired streams limited as a pair (only the
  primary, the partners decoded at its frames' stamps: `history.PartnerHistory`, `RGBDInputs`' `max_offset_ns`, C++
  `SubscriberOptions::keep_recent`, `ImageSubscriber::at`); a node's own default
  (`node.add_arguments(parser, max_hz=30.0)`), `--max-hz 0` or `none` every frame it can take, the rate in effect in
  the start log (`node.start(..., max_hz=)`) and in every report (`max-hz`); `durchblick-points --max-hz` (default
  every frame), `durchblick-cpp-probe --max-hz`.
* **0.3.29** A terminal interface: `durchblick` without a command (Textual, a new dependency): connect and connect
  again, topics with their traffic and last message, sessions, reports, the publish-subscribe graph from the routers'
  admin space, and `durchblick rerun` from chosen streams and options with named presets (`survey.py`, `tui.py`).
  `blick` is the same command as `durchblick`. Diagnostics samples (Python and C++ `DiagnosticsPublisher`) carry the
  attachment with the publishing session's `zid` (`diagnostics.sender`); readers that ignore it read them as before.
  `durchblick mps` announces itself on Zenoh (`durchblick/mps/<name>`, its status with GPUs and clients;
  `--name`, `--connect`, `--listen`, `--config`) and the terminal interface shows it. The interface shows how each
  consumer takes a stream (shm, cuda, or the Zenoh link's protocol with raw or compressed).
  `--zenoh-mode peer|client` for every command (`session.add_arguments`); client mode refuses listen endpoints.
* **0.3.28** Recording simulations: blocking publishers (`blocking=True`, opt-in: the default drops; counts on
  `<key>/sent`) and blocking recordings with a count check at stop (`RecordingError`); `record` with exactly the keys
  given and a *ready* reply; log time from the messages' stamps (`--log-time header`); lockstep playback (`--pace
  step` with the command `step`, `--pace clock`); commands as queries with their results (`recording.request`; status
  version 3); a simulation's topics (`<world>/tf`, `clock`, `events`, `<robot>/command/joints`, `tf`;
  `sim.SimPublisher`; `rosgraph_msgs/Clock`); `recording.Recording` in-process. A blocking recorder never blocks for,
  nor checks, a dropping publisher's keys (reported as `dropping`). Python only: C++ publishers have no blocking mode.
  Every `RobotStatePublisher` and `TransformPublisher` sample now carries the attachment.
* **0.3.27** `--loop` moves the stamps on by the recording's length each pass (they went back to the start, and nodes
  that take only newer frames stopped after the first pass); the player's status counts the `passes`.
* **0.3.26** One node records and plays (`durchblick record`, `durchblick play`; Zenoh commands `record`, `stop`,
  `play`, `pause`, `resume`, status version 2); played image streams go out as a camera's: decoded once into the
  shared-memory ring (and a CUDA ring), the recorded JPEG or PNG unchanged (`CameraPublisher.publish_compressed`).
* **0.3.25** Python's `PointCloudPublisher` publishes an empty cloud (no points; it failed with "slot size 0");
  `durchblick rerun` draws a node's cloud with pixels (`u, v`, durchblick-tapnext's tracks) over its image too.
* **0.3.24** `vision_msgs/Classification` (classes without a place, e.g. actions; Python and C++), published and
  read like the detections, recorded, and shown by `durchblick rerun` as a text log.
* **0.3.23** Shared node code (`node`, `history`, `tensors`, `camera.check_local`, `poses.transform_of`/`pose_of`);
  publishers' rings grow with a larger frame (Python and C++).
* **0.3.22** `uv sync` rebuilds the package when its C++ sources changed (it kept an old `durchblick._core` after a
  pull).
* **0.3.21** The installed CMake package names the CUDA toolkit it was built with (its consumers find it).
* **0.3.20** `find_streams` skips an answer that is no info record instead of failing.
* **0.3.19** A frame whose ring is gone counts as stale instead of ending the reader; `FramePreparer` and the point
  cloud node wait for a camera_info of the frames' size.
* **0.3.18** Logging for the nodes (`logs.setup`), `describe()` of a subscription, `RGBDInputs.waiting()`,
  `DiagnosticsPublisher`.
* **0.3.17** `durchblick record`, `durchblick play` (MCAP).
* **0.3.16** `durchblick rerun`'s default layout; label images over their colour stream, id 0 transparent.
* **0.3.15** A Python `CameraPublisher` refuses a codec that cannot compress its encoding; `codec=None`.
* **0.3.14** `durchblick rerun` without options shows every node's results, also of nodes started later.
* **0.3.13** `durchblick rerun` draws a node's bodies (`<camera>/<node>/bodies`).
* **0.3.12** `rgbd.Distorter`: a node's per-pixel output back into the camera's own image.
* **0.3.11** `paths.expand_path`: `${VAR}` and `~` in a node's path arguments.
* **0.3.10** `rgbd.collect_views`: views of an object from a moving camera.
* **0.3.9** `durchblick.rgbd`: a camera's colour, depth and a segmenter's masks paired by stamp.
* **0.3.8** `durchblick rerun --segmentation` (label images).
* **0.3.7** `find_streams` asks again until its timeout (publishers behind a router).
* **0.3.6** Device arrays published complete and before `publish` returns (`stream=`); NVIDIA MPS (`durchblick mps`).
* **0.3.5** A Zenoh router on every PC, sessions without endpoints connect to it.
* **0.3.4** A robot's state (`<robot>/joint_states`, `tf`, `odom`, `wrench/<sensor>`), poses at an image's stamp
  (`poses.py`). ArmarX integration: see durchblick_armarx.
* **0.3.3** A camera's pose on `<camera>/tf`; C++ `Pose` is ROS's `geometry_msgs/Pose` (0.3.2: `PoseMessage`).
* **0.3.2** Vision results as ROS's `vision_msgs` (`DetectionPublisher`, `DetectionSubscriber`).
* **0.3.1** `--max-depth` for the point cloud node; ROS calibration files for `CameraInfo`.
* **0.3.0** Point cloud streams and `durchblick-points`; `local="cuda"`; info record version 2 (0.2.x refused).
* **0.2.3** `<camera>/imu`, `<camera>/diagnostics`. **0.2.2** `<camera>/tf_static`. **0.2.1** The Rerun viewer, JPEG
  pass-through for MJPEG cameras, device frames downloaded into the shared-memory ring.
