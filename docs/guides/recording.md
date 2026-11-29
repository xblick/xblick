# Recording and playback

`xblick record` writes what cameras and nodes publish into MCAP files. `xblick play` publishes a recording
again on the same topics, with its pace and its stamps. Nodes work on a playback as they work on a robot, so a
recording repeats a situation for a node, a test or a comparison.

Both commands need the extra `xblick[record]`. MCAP is the storage format of rosbag2. The files open in
`ros2 bag`, Foxglove and Rerun.

## Quick start

```bash
xblick record --dir ~/recordings                 # records until Ctrl-C
xblick play ~/recordings/recorder_<time>.mcap --loop
xblick play ~/recordings/recorder_<time>.mcap --prefix replay   # beside the live streams
```

Record and play are one node. A running node accepts commands from anywhere:

```bash
xblick recorder stop                             # also: record, status
xblick recorder play recorder_<time>.mcap --loop --cuda-device 0
xblick recorder pause                            # also: resume
```

## What the recorder records

The recorder finds streams in the same way as `xblick rerun`, and it looks again every 5 s.

| Data | Form in the file |
| --- | --- |
| Image streams | the compressed form as the publisher sends it: JPEG for colour on `image_raw/compressed`, lossless RVL on `image_raw/compressedDepth` or PNG for depth, PNG for label images. With the `camera_info`. |
| Detections | as sent |
| Point clouds | only with `--points`. They are large, and a point cloud node can compute them again from depth. |
| Robot state | `joint_states`, `odom`, `wrench/*`, the commands and a controller's topics, found by name pattern below each namespace |
| Global topics | `/tf`, `/tf_static` and `/diagnostics` |
| Per camera | `imu`, bodies, and the `odom` of a node |
| A simulation | its `clock` and the events on its own key |

The recorder leaves out streams without a compressed form, such as float disparity and feature maps.

**`/tf_static`.** The recorder reads `/tf_static` with a transient-local reader, so it gets the fixed transforms of
publishers that started before it. Each message in the file holds the static transforms of every camera so far, as
tf2's static broadcaster sends them. The channel is transient local, as `ros2 bag record` writes it. `ros2 bag play`
therefore feeds tf2 from a recording, also a tf2 listener that starts later. Each new file starts with the last such
message.

**ROS cameras.** A camera that exists only as ROS topics goes into the file under its ROS topic names, as `ros2 bag
record` writes them: of an image topic its compressed form where one is published, else its compressedDepth form,
else the image topic, and its camera_info. `xblick play` plays these channels as a rosbag2's ([ROS
cameras](../integrations/ros2.md#show-and-record-a-ros-camera)).

It stores each message as it arrived. A ROS message goes into a channel named by its topic, with the definition
of its type as the schema and its type hash, as `ros2 bag record` writes it. A JSON sample, such as bodies or
events, keeps its own key in the channel's metadata. A channel of a stream or of detections also keeps the info
record of its publisher. `play` can therefore serve the channel in the same way as the original publisher.

**Where it runs.** The recorder reads only what travels over the network. It never reads a ring. It can therefore
run on any PC that reaches the routers. While it does not record, it subscribes to nothing, so no publisher encodes
for it.

**Size.** 30 s of a simulated scene with a stereo node and NeMO took 86 MB, which is about 10 GB per hour.

**Files.** Every `record` command opens a new file `<dir>/<name>_<UTC time>.mcap`. The recorder starts the next
file every 10 minutes (`--split-minutes`), so a crash loses little. On SIGTERM or Ctrl-C it completes the file.

## Control over Zenoh

The node has the name `recorder` by default (`--name`). Its control and its status have no message type, so they
are own keys of JSON or text. Its parameters are those of the ROS node `/xblick/<name>`.

| Own key | Role |
| --- | --- |
| `xblick/<domain>/<name>/control` | accepts the commands `record`, `stop`, `play`, `pause`, `resume` and `step` |
| `xblick/<domain>/<name>/status` | publishes the state every second and answers queries. States: idle, starting, recording, playing, paused. |

`play` is a JSON command such as `{"command": "play", "files": [...]}`. The files are relative to `--dir`.
Optional fields are `rate`, `loop`, `prefix`, `keys` and `cuda_device`.

The control key is also a queryable. A command sent as a query receives its answer once it took effect: `record`
answers "ready", and `stop` answers with the counts and the check. A refused command answers with the reason. `xblick
recorder <command>` and `recording.request(...)` in Python use this. A command sent from Python (`recording.request`,
`send_command`) or with `xblick recorder` goes out once, and only after the node's status had exactly one answer and
no late answer: a best-effort check of two nodes of one name. The command names the node that answered and carries a
deadline. The node refuses a command meant for another node when it arrives. It refuses a command whose deadline
has passed just before the command acts, inside its locks. A `play` builds its new playback after that check, which
can take longer than the deadline ([Node and deadline](../reference/python-api.md#node-and-deadline)). A put on the control key is
still taken, but nothing checks it, and a put from a session just opened can be lost.

The node does not record while it plays, because it would record its own playback. It refuses such a command and
states the reason in its status. `--paused` starts the node idle, so that it waits for a command.

## Record exactly these topics

By default the recorder records what it finds. With `--key` (or `keys` in a command) it subscribes to the given [key
expressions](https://zenoh.io/docs/manual/abstractions/#key-expression) and nothing else. Write a key expression of
topic names without the leading `/`. The recorder records the ROS topics that match it and the own keys of ours
below `xblick/<domain>/` that match it.

```bash
xblick recorder record --key 'sim/*' --key robot/joint_states --blocking --log-time header --file ep.mcap
```

The recorder looks for the publishers of the topics and answers "ready" once it is subscribed to all of them. It
waits up to `ready_timeout` (2 s) while a literal key has no publisher. The answer contains:

| Field | Content |
| --- | --- |
| `publishers` | the publishers that it found, with the counts of the blocking ones |
| `streams` | the keys whose info record it has |
| `missing` | the literal keys without a publisher |
| `dropping` | the keys of publishers that do not block |

`--file` names the file. The recorder never overwrites a file, and it does not split this file. The metadata
record `xblick_recording` in the file keeps the keys and the counts.

## Log time

Every MCAP message has a log time. `--log-time` selects it.

| Value | Log time | Use |
| --- | --- | --- |
| `receive` (default) | the arrival at the recorder | recordings of a robot |
| `header` | the stamp of the message itself | recordings of a simulation, which then lie on the simulated timeline |

With `header`, the recorder takes the stamp from the header, from a `Clock`, from the first transform of a
`TFMessage`, or from `stamp_ns` of a JSON sample. A message without a stamp is an error. The publish time in MCAP
stays the arrival time.

## Recordings that lose no sample

By default, publishers and the recorder drop samples under load ([latest value](../concepts/latest-value.md)). A
recording for a dataset must be complete. This needs two opt-ins.

1. The publisher is created with `blocking=True`.
2. The recorder is started with `--blocking` and with keys.

The recorder then blocks when its queue is full, and Zenoh holds the blocking publishers up.

**At the start,** the recorder refuses to start while a blocking publisher does not yet know of the subscription,
because the publisher's samples would be lost. A blocking publisher that appears later under a wildcard key is
found within one second.

**At the stop,** the recorder asks every blocking publisher for its count. Several publishers may share a topic,
such as a robot's transforms and a camera's pose on `/tf`: each one counts for itself, and the recorder tells their
samples apart by the publisher's gid. It waits up to 5 s for samples that are still under way. It then checks each
publisher by the sequence numbers in the attachments: every sample that was put after "ready" must be in the file.
For a publisher found after "ready", the check starts at its first sample.

A lost sample is an error (`RecordingError`, or `ok: false` with the counts over Zenoh). The error names the key and
the first 8 hex digits of the publisher's gid. The file is complete all the same, and its metadata states what is
missing.

**Effect.** We sent 2000 samples of 1 MB to a subscriber that needed 2 ms per sample. With blocking, all 2000
arrived, and the publisher was held up for 3.7 s. Without blocking, 325 arrived. Measured on 2026-11-03 on an AMD
EPYC 9335 between two Python sessions over loopback TCP.

**A robot is never held up by accident.** A blocking recorder blocks only for the keys of publishers that opted
in. It records the samples of every other publisher as they arrive and drops them when it falls behind. This also
holds when both kinds are in one recording or in one process. The check at the stop covers the blocking keys and
reports the others under `dropping` with their received and dropped counts. `tests/test_sim_recording.py` covers
this: a dropping publisher sends its 400 samples at full speed to a recorder that needs 5 ms per sample, the
recorder drops them, and the blocking key in the same recording is complete.

## Playback

`play` publishes each image stream as a camera does, through a `CameraPublisher`.

- A `compressed` subscriber receives the recorded JPEG, PNG or RVL unchanged.
- Readers on this PC receive the frame from a host ring. `play` decodes each frame once for them.
- With `--cuda-device`, `play` also offers a CUDA ring.
- `raw` subscribers receive the pixels.

`play` sends the recorded `camera_info`, answers the info records of streams and detections, and keeps
`/tf_static` for readers that start later. `--rate` changes the pace, and `--key KEY_EXPR` selects topics by a key expression.

**Commands.** `play` plays every channel of a recording, as `ros2 bag play` does. Camera and sensor data plays at
once. Every other channel can move a robot, so `play` plays it only when the user confirms it. These channels are
the command channels. The rule is the same for recordings of Durchblick and for bags of other programs.

The test is a list of what plays at once, not a list of commands: a bag can hold any type of any program, and no list
of command names and types is complete. ros2_control's `/forward_position_controller/commands`
(`std_msgs/msg/Float64MultiArray`), Isaac Sim's `/joint_command` (`sensor_msgs/msg/JointState`) and nav2's
`/goal_pose` are command channels, and so is a type of another program, an action's topics and a service's events.

| Plays at once | Type |
| --- | --- |
| images, compressed images, `camera_info`, point clouds, IMUs | `sensor_msgs`: `Image`, `CompressedImage`, `CameraInfo`, `PointCloud2`, `Imu` |
| detections | `vision_msgs`: `Detection2DArray`, `Detection3DArray`, `Classification` |
| Durchblick's data | compressed clouds, rays, ring notes (`xblick_msgs`) |
| clocks | `rosgraph_msgs/msg/Clock` |
| diagnostics, on a topic not named `status` | `diagnostic_msgs/msg/DiagnosticArray` |
| transforms on `/tf` and `/tf_static`, and a world's `bodies` | `tf2_msgs/msg/TFMessage` |
| joint states on a topic named `joint_states` | `sensor_msgs/msg/JointState` |
| a robot's `odom`, its `wrench/<sensor>`, a controller's `record` | `nav_msgs/msg/Odometry`, `geometry_msgs/msg/WrenchStamped`, `std_msgs/msg/Float64MultiArray` |
| a world's `events` and `bodies` on Durchblick's keys | JSON |

A channel whose recorded name or whose topic has a part `command` is a command channel whatever its type, and so is a
type of commands, such as `geometry_msgs/msg/Twist`. The topic counts with its `--prefix`. A wrench, joint state or
tf channel with a part `target`, `reference`, `desired`, `setpoint`, `goal` or `cmd` in its name is a target that a
controller follows, so it is a command channel too: `<ctl>/target/joint_states`, `robot/wrench/left/target`, a 0.5
`<robot>/target/tf` that plays on `/tf`. A controller's status `/<X>/status` is a command channel too. When it
plays, it plays without the recorded command reader's values `zid`, `clock_ns`, `refused/<gid>` and
`commands_stopped`. They are the clock and the state of the recorded controller, and a live sender that followed them
would stop sending.

- Before it plays a channel that needs no question, `xblick play` looks for one second at ROS's graph. When the
  channel's topic already has a live publisher of another program, the playback would play into a running system,
  so the channel needs the confirmation too. The question names the publisher's node, for example "tf: /tf is
  already published by /robot_state_publisher (session ...)". A `--key` that names such a channel does not confirm
  it; `--commands` or the answer does.
- On a terminal, `xblick play` lists the command channels: "these channels are not camera or sensor data and can move
  a robot", and asks `play them too? [y/N]`. With `y` it plays everything. Otherwise it plays everything else. With
  a `--rate` other than 1 the question names it, `play them too at rate 2 (...)? [y/N]`: the rate holds for the
  whole playback.
- Without a terminal on stdin, such as in a script, nothing can be asked. `play` leaves the command channels out and
  names them in one line. `--commands` plays them without asking.
- A `--key` pattern that names a command channel plays it without asking: the pattern must match the channel and
  have a part `command` itself, or name the channel exactly. `--key 'robot/**'` plays no command, and
  `--key 'robot/command/*'` and `--key goal_pose` do.
- The record and play node never asks. A checked `play` request (`xblick recorder play`) plays the command channels
  with `--commands` or with a `--key` that names them. A plain put of `play` on the node's control key that asks for
  command channels is refused.
- `xblick play` binds its answer. Its control key takes a checked `play` request that asks for command channels only
  when the program was started with `--commands` or its question was answered yes; otherwise the request is refused.
  The record and play node `xblick recorder` has no terminal and takes such a checked request.
- A confirmation holds for one playback. Setting the position after a playback has ended starts a new one without the
  command channels.
- A playback of command channels keeps the recorded pace, or its command channels end. While they play, a change of
  `rate` and a seek (`position_s`) are refused with one line, through the parameters and the terminal interface.
  Give the rate at the start. When the player falls behind, by more than one recorded period of a command channel at
  the rate and at least 50 ms (`COMMAND_LATE_S`), it does not send the missed commands at once: the command channels
  end with one line that says how far the playback got, and the other channels go on. Command channels play only at
  the recorded pace (`--pace wall`). TODO(David): commands in lockstep with a simulation's clock.
- A loop repeats the commands on each pass, so `--loop` plays command channels only with `--commands` given with it.
  `xblick play --loop` asks no question, and a `--key` alone is refused with `--loop`. A playback with command
  channels that did not start with `--loop` cannot be looped later.

A controller's command topic `/<X>/command` (`moveit_msgs/msg/RobotState`) goes out through a command sender, as
`CommandPublisher` sends: each command carries a new command object for the live controller, with a deadline on its
clock from its status, and the player's own count. The recorded payload and pace stay. The playback starts only when
the sender is ready: a controller matched and its clock fresh. It waits up to `--command-wait` seconds (5 by
default), and the pace then starts from the recording's first message, so no command of the recording is skipped.
When no controller comes in time, the playback ends with one line and plays nothing. When two controllers' clocks
come, it waits for `--command-node ZID` to name the session of one; the line names both. The playback pins the
controller it started with: when that controller's command reader goes or restarts, when its clock stops, or when a
command cannot be sent, the command channels end with one line. The playback never goes on with another session by
itself. A payload stamp on the wall clock stays as recorded: a controller refuses a command stamped more than its
`max_age` ago. TODO(David): should playback move such stamps to the time it sends? Other command channels, such as
`/cmd_vel`, `/<robot>/command/joints` and `/<robot>/command/tf`, play as plain ROS samples: a stock robot's
readers take them, and Durchblick's command readers refuse them.

**Loops.** With `--loop`, each pass moves every stamp forward by the length of the recording plus one period of
its slowest channel. This covers headers, transforms and `stamp_ns` of JSON samples, and it leaves `tf_static`
unchanged. Time therefore goes on as with a camera, and nodes that accept only newer frames continue to work.
`play` refuses `--loop` for a channel whose type it does not know.

### Files of `ros2 bag record`

`play` also plays rosbag2 files in the MCAP storage, which `ros2 bag record` uses by default. Give the bag's
directory, which holds `metadata.yaml`, or its `.mcap` files. Of a directory `play` plays the files in the order
`relative_file_paths` of `metadata.yaml` gives, which is the order they were recorded in. `play` publishes each ROS
topic as it is.

| Topics in the bag | What `play` publishes |
| --- | --- |
| `/<base>/image_raw` (`sensor_msgs/Image`) and `/<base>/camera_info` | the stream `<base>` with all its forms, as a camera does. Its compressed form is JPEG for 8-bit images and RVL for 16-bit depth. |
| `/<base>/image_raw/compressed` without `image_raw` | the stream `<base>` from the recorded JPEG or PNG |
| `/<base>/image_raw/compressedDepth` alone | the stream `<base>` from the decoded depth, compressed again as a camera does |
| `/<base>/cloud` (`sensor_msgs/PointCloud2`) | the point cloud stream `<base>`, raw, with its info record |
| any other topic of camera or sensor data, such as `/tf`, `/tf_static`, `/clock` or `/resize/image` | the topic as recorded |
| a topic of a type that Durchblick does not know | when asked, as a command channel; its type hash comes from the definitions in the bag's schema |
| a command channel: any topic that is not camera or sensor data, such as `/cmd_vel` or `/goal_pose` | only when asked ([commands](#playback)) |

A bag with both `image_raw` and `image_raw/compressed` of one stream plays `image_raw`. `play` says so in one line. A
channel whose schema is not in rosbag2's `ros2msg` encoding, and whose type Durchblick does not know, is not played,
with one line. rosbag2 writes the schema of a service's event topic as the service's definition, and that of each topic
of an action as the action's definition. Such a channel has no type hash that `play` can derive, so `play` does not play
it and names the reason in one line. The playback is a ROS node as every program is, so ROS nodes read its topics.
rosbag2's sqlite3 storage (`.db3` files) is refused with a message, and so is a bag that rosbag2 compressed (`ros2 bag
record --compression-mode file` or `message`). Convert such a bag to uncompressed MCAP:

```yaml
# out.yaml
output_bags:
- uri: bag_mcap
  storage_id: mcap
  all_topics: true
```

```bash
ros2 bag convert -i bag_sqlite -o out.yaml
xblick play bag_mcap
```

Without `all_topics: true` the converted bag holds no messages.

### Step by step

`--pace` selects what drives the playback.

| Pace | Behaviour |
| --- | --- |
| `wall` (default) | the recorded pace. `rate` and `pause` belong to this pace. |
| `step` | `play` sends a frame only on a `step` command. A frame is the set of all messages with one log time. With log time `header`, this is one simulated instant. |
| `clock` | `play` sends everything up to the time of each `rosgraph_msgs/Clock` sample on the key `--clock`. A policy or a node under test sets the pace. |

A `step` command accepts `frames` (default 1), `until_ns` (all frames up to this log time) or `key` (up to the
next message on this key, and the rest of its frame). It answers once the messages went out.

```bash
xblick play ep.mcap --pace step
xblick recorder step                # or: --frames N, --key KEY
```

With `step` and `clock`, every played key blocks, so that a reader receives every frame. In Python, `Player.step`
does the same.

### Parameters of a playback

The play node also offers its controls as [parameters](../reference/parameters.md) of the node `xblick/<name>`.

| Parameter | Meaning |
| --- | --- |
| `rate`, `paused`, `loop` | as the options |
| `position_s` | a seek. The playback continues from this log time. The stamps keep growing, as in a loop. |
| `duration_s`, `file` | read-only |

The terminal interface shows them as fields in its Parameters tab. The [video guide](video.md) has the full table.

### Recordings of Durchblick 0.5

`play` also plays the files that `xblick record` of 0.5 wrote. Each channel of such a file keeps its Zenoh key of
0.5, and `play` publishes it on the topic of 0.6. A camera's `tf` and `tf_static` go to `/tf` and `/tf_static`, its
`diagnostics` to `/diagnostics` with the camera in `hardware_id`, and an RVL stream to `image_raw/compressedDepth`.
A channel whose key is no ROS name is not played, and `play` writes one line for it.
[Upgrade to 0.6](upgrade-to-0.6.md#recordings) lists the mapping.

## Recordings in Rerun

Rerun 0.39 opens the files directly, or converts them with `rerun mcap convert`. It shows images, `camera_info` as
pinhole cameras, TF, and joint states as plots. It imports detections, odometry and diagnostics without drawing
them, and it does not import bodies. To see everything as live, run `xblick play` together with
`xblick rerun`.

## Videos

`xblick play` also plays video files and image sequences as camera streams. See the [video guide](video.md).

## How a simulation records

A simulation publishes everything with blocking publishers and controls the recording itself. It starts the
recording with the list of its keys, begins the episode when the recorder is ready, and stops the recording when
the episode is over. The stop states whether every sample is in the file.

### In one process

An offline batch records each episode in its own process with `recording.Recording`. It uses a private session
that needs no router and reaches nobody.

```python
import xblick
from xblick import recording, topics
from xblick.sim import SimPublisher

session = xblick.open_session(local_router=False)      # private: needs no zenohd
sim = SimPublisher(session, "robot", blocking=True)        # robot state, world, commands, events
head = xblick.CameraPublisher(session, "test/camera/color", encoding="rgb8", frame_id="cam",
                                  camera_info=info, source="sim", blocking=True)
keys = sim.keys + [topics.compressed(head.base), topics.camera_info(head.base)]
for n, spec in enumerate(specs):
    with recording.Recording(session, f"episodes/{n:04d}.mcap", keys) as rec:   # blocking, log time = stamps
        for step in episode(spec):                           # 1 ms of simulated time each
            stamp = xblick.Time.from_ns(step.t_ns)
            sim.clock(step.t_ns)
            sim.joint_states(xblick.JointState(xblick.Header(stamp), names, q, dq, tau))
            sim.command_joints(xblick.JointState(xblick.Header(stamp), ["hand_left"], [closure]))
            if step.camera_frame:                            # at the rate of the fastest camera
                sim.bodies(xblick.TFMessage(poses_of_all_bodies(stamp)))
                head.publish(step.image, stamp_ns=step.t_ns)
            if step.phase_changed:
                sim.event(step.t_ns, "phase", phase=step.phase)
        sim.event(step.t_ns, "success" if spec_succeeded else "failure")
    # after the block the file is complete and checked. A missing sample raises RecordingError.
    print(rec.result["check"]["counts"])
```

`counts` holds one entry per key, with the sums `received`, `sent`, `expected` and `lost` over its blocking
publishers, and `publishers` with the same four counts per publisher gid. A publisher on a key of ours, such as the
world's `events`, has no gid; its entry under `publishers` has the key `""`. The `publishers` field of "ready" has the
same level: per key `sent` and `matched`, and per gid `sent`, `seq` and `matched`.

```python
{"sim/joint_states": {"received": 2000, "sent": 2000, "expected": 2000, "lost": 0,
                      "publishers": {"5f0c...": {"received": 2000, "sent": 2000, "expected": 2000, "lost": 0}}}}
```

### With a recorder node

A teleoperation or a policy evaluation uses a recorder node that runs elsewhere
(`xblick record --paused --dir ...`).

```python
ready = recording.request(session, "recorder", "record", keys=keys, blocking=True, log_time="header",
                          file="teleop_0001.mcap")
assert not ready["missing"], ready      # the keys without a publisher
...                                     # the episode
result = recording.request(session, "recorder", "stop")     # a missing sample raises RecordingError
```

A playback with `--pace step` or `--pace clock` then delivers the episode frame by frame on the simulated timeline,
exactly as the simulation published it.

### Cost

We simulated 10 s with 30 joints, the clock and the commands at 1 kHz, 60 bodies and a 640 x 480 JPEG camera at
30 Hz. This gave 30,912 samples.

| | Time |
| --- | --- |
| Publishing loop without a recorder | 0.51 s |
| Publishing loop with the recorder | 1.37 s |
| Stop with its check | 0.21 s more |

The file had 1.4 MB with a smooth synthetic image. Real images make the file larger and leave the number of
samples unchanged. Measured on 2026-11-03 on an AMD EPYC 9335, in one process with one publishing thread.
