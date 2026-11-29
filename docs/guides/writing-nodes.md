# Writing a node

A node is a program that reads streams and publishes results. This page lists what Durchblick gives every node,
shows a skeleton, and ends with a checklist for a release. If you have not written a node yet, start with
[your first node](../getting-started/first-node.md).

## What Durchblick gives a node

Every node needs logging, a clean stop, diagnostics and frames as tensors. Durchblick has a module for each, so
that your code contains only your method.

| Module | What you use | What it does |
| --- | --- | --- |
| `xblick.node` | `start(prog)` | It sets up the logging. It makes SIGTERM and SIGINT end the node as Ctrl-C does, through your cleanup, also as a background job of a script. |
| | `Reporter` | It publishes your counts as diagnostics on `/diagnostics`, with the camera in `hardware_id`, about once a second. It writes a log line every ten seconds. |
| | `state()` | It returns the level and the message of a report. The level is OK, or WARN with the problems or with what the node waits for. |
| | `add_arguments(parser, ...)` | It adds `--max-hz` and `--local` to your parser. |
| `xblick.logs` | `setup(prog)` | `start` calls it. Durchblick's and your messages go to stdout. It hides the deprecation warnings of libraries. The log states which publisher a stream found and through which transport. |
| `xblick.history` | `FrameHistory` | A thread of its own takes every frame of a subscriber and keeps the last ones by stamp. Several histories can share one lock. |
| `xblick.tensors` | `rgb`, `depth`, `depth_metres` | They return a frame as a torch tensor on a device. They copy only where a copy is needed. `rgb` accepts `rgb8`, `rgba8`, `bgr8`, `bgra8` and `mono8`. `depth_metres` accepts `16UC1` (mm) and `32FC1` (m). |
| `xblick.rgbd` | `RGBDInputs`, `FramePreparer` | They pair colour, depth and a segmenter's results of one camera by stamp and prepare them on the GPU. See [pairing streams](pairing-streams.md). |
| `xblick.camera` | `check_local` | It stops a node that was told to keep frames on the GPU (`--local cuda`) when the publisher on its host offers no CUDA ring. |
| `xblick.parameters` | `node.Parameters`, `declare_options` | Your options become ROS 2 parameters with type, range, step, unit, choices and a read-only flag. It adds `--param NAME:=VALUE`, `--params-file`, `--dump-params` and `--params-read-only`. Other programs change the live parameters over Zenoh. The module checks each change and passes it to your writer. See [options as parameters](#options-as-parameters). |
| `xblick.poses` | `TransformBuffer`, `RobotPoses` | `TransformBuffer.lookup(target, source, stamp_ns, timeout)` gives the pose of one frame in another at an image's stamp. It merges ROS's `/tf_static` (fixed, valid at every stamp) and `/tf` (looked up at the stamp), so a node works alike with a fixed camera (`xblick cam --pose`) and a moving one. It raises `TransformError`, one line naming the frames, when there is none. `RobotPoses` gives a robot's frames. `CameraPoses` gives one camera's poses from `/tf` (the transforms from `world` to its frame, given as `frame`); both ignore the transforms of other programs there. The module also has rotations, quaternions, `transform_of` and `pose_of`. |

A subscriber keeps only the newest frame. [Latest value](../concepts/latest-value.md) explains why. A node that
looks a frame up by its stamp later therefore needs a `FrameHistory`.

## A skeleton

The skeleton reads one colour stream, counts the frames and reports once a second. The camera name is an example.

```python
import threading

import xblick as db
from xblick import node, tensors
from xblick.history import FrameHistory

camera = "test/camera"                            # an example
node.start("xblick-mynode")                              # before you load models: their libraries log while loading
session = db.open_session()                              # this PC's router
wake = threading.Event()
report = node.Reporter(session, camera, "mynode", "xblick-mynode")
color = FrameHistory(db.ImageSubscriber(session, f"{camera}/color", transport="auto", camera_info=True), 10, wake.set)
try:
    while True:
        wake.wait(0.05)
        wake.clear()
        color.check()                                    # raises a reader's error, e.g. another protocol version
        stamp, frame = color.newest() or (None, None)
        if frame is not None:
            rgb = tensors.rgb(frame, "cuda")             # (H, W, 3) uint8
            ...                                          # your method
            report.counts["frames"] += 1
        if report.due():
            done, seconds = report.take()                # the counts since the last report
            level, message = node.state(f"{done['frames'] / seconds:.1f} frames/s",
                                        waiting=None if done["frames"] else color.subscriber.describe())
            report.publish(level, message, {"frames/s": done["frames"] / seconds})
except KeyboardInterrupt:                                # Ctrl-C or SIGTERM
    pass
finally:
    color.close()                                        # closes its subscriber too
    report.close()
```

Three details matter in this skeleton.

- `ImageSubscriber` uses the transport `compressed` by default. Ask for `transport="auto"` to read a host ring or
  a CUDA ring on the publisher's host. [Transports](../concepts/transports.md) explains the choice.
- `color.check()` raises in your thread the error that ended the reader's thread.
- `node.state` returns WARN while no frame arrives. The message then says what the subscriber waits for.

## Options as parameters

Declare your node's options as parameters, so that the terminal interface and `xblick param` show how the node
runs. Do it right after `parse_args`, before you load a model, because a value given with `--param` or a params file
is written back into `args` there.

```python
node.Parameters.add_arguments(parser)                    # --param, --params-file, --dump-params, --params-read-only
args = parser.parse_args()
session = db_session.open_from_args(args)                 # before the model: the parameters need the session
params = node.Parameters(session, "mynode", args.camera)  # the node <camera>/mynode
params.configure(args)
params.declare_options(parser, args, live={"threshold": {"range": (0.0, 1.0, 0.01)}}, leave_out=("camera",))
params.check_overrides()
...
if score >= params["threshold"]:                          # a live parameter, read where it applies
```

- Make live what is safe to change between two frames: thresholds, limits, prompt words and object lists. Keep
  read-only what sets up a model, an engine or a buffer.
- Read a live parameter in the thread that applies it, or set the component's attribute at the top of your loop.
  Zenoh's thread calls a `write` function, so use one only to check a value, for example that an object's mesh
  exists.
- A node that has a key for changes at run time (the own key `xblick/<domain>/<node>/objects`) sets the parameter
  after each change there, so that both say the same.

[Parameters](../reference/parameters.md#a-nodes-options-as-parameters) has the rules, and its C++ section shows
`xblick::Options`.

A node that serves a [queryable](https://zenoh.io/docs/manual/abstractions/#queryable) of its own, for example a
command, replies and then ends the query's callback at once. It does long work outside the callback and keeps no query
object. A node that keeps the query after its reply keeps the query open until the caller's timeout. The caller's
session then adds an error reply `Timeout`. A caller takes that reply for a second node and sends nothing.
`node.Parameters` does this right. A node whose queryable executes commands checks each command with
`xblick.session.CommandQuery`: the node when the command arrives, the deadline just before the effect
([Node and deadline](../reference/python-api.md#node-and-deadline)).

## Names of topics and keys

Every publisher and every subscriber of the API is a ROS 2 entity on ROS's keys. Build their names with
`xblick.topics`, never by hand.

- A name must be a ROS name. Each part has letters, digits and `_` only and does not start with a digit.
  `topics.ros_topic(*parts)` makes such a name from values, such as `/track/t_3f9a/mask` for a track id. The C++
  counterpart is `xblick::topics::ros_topic`.
- A publisher or a subscriber can be created and closed at any time. Each holds a liveliness token, so a temporary
  topic leaves nothing behind when the node closes it or ends.
- A key of your own without a message type, such as a JSON status or a command queryable, goes below
  `topics.own(domain, name)`. That is `xblick/<domain>/<name>`, and `topics.domain_of(session)` gives the domain.
- A data type that has a ROS message uses that message. Sending CDR on a key of your own makes it invisible to ROS.
- A plain Zenoh subscriber that reads an image or a cloud of ours listens on `<key>/_buf_cpu` or `<key>/**`
  ([Addresses](../concepts/addresses.md)).

## Restarts and changing cameras

Nodes, cameras and routers start and stop in any order. You do not write code for this, but you should know what
the readers do.

- A reader waits for its publisher. It finds the publisher again after a restart.
- A node that was given a stream as its camera ends with one line that names the camera, exit code 1
  (`camera.StreamGivenAsCamera`). Your node needs no code for this when it reads with `transport="auto"`.
- A ring disappears with its publisher. The reader counts a frame from such a ring as stale and continues.
- A camera that returns with another resolution or calibration sends its new `camera_info` first. The nodes skip
  frames whose size does not match it. They count these frames in their diagnostics. They use the new camera model
  from the next frame on.
- You can set a publisher's `camera_info` and `frame_id` at any time. Its rings grow when a larger frame arrives.
  A node therefore keeps its output streams across such a change.

## Frames on this host (`--local`)

A publisher on the node's host offers a host ring and possibly a CUDA ring. `--local` selects which one the node
reads.

```python
from xblick import camera, node

node.add_arguments(parser, local=camera.LOCAL)           # --local {auto,shm,cuda}, default auto
args = parser.parse_args()
node.start("xblick-mynode", local=args.local)            # logs "xblick-mynode: frames on this host: auto"
```

| Value | The node reads |
| --- | --- |
| `auto` | the publisher's CUDA ring when that ring is on the node's GPU, otherwise the host ring |
| `shm` | the host ring |
| `cuda` | the CUDA ring. `camera.check_local` stops the node when the publisher offers none. |

The node's GPU is the `device` that you give its subscribers, for example the value of your `--device cuda:0`
option. Durchblick compares the two GPUs by their UUID.

A node that works on the CPU with NumPy or OpenCV passes `local=("auto", "shm")` and gives its subscribers no
device. The parser then refuses `--local cuda` and states the reason. `auto` selects the host ring.

`add_arguments` adds `--local` only when you pass `local`. A node that already has its own `--local` option
therefore does not clash with it.

The start log states each stream's transport and the reason, as soon as the subscriber has chosen. Every report
repeats it as the value `transport <stream>` for the subscriptions that you gave `Reporter.watch`.
[Transports](../concepts/transports.md) explains the transports.

## Rules every node keeps

These rules hold for every node, so that a user who knows one node knows how all of them behave.

- **The name identifies the model.** A node is called after its model or method, for example `xblick-yolox`, not
  after its task (`xblick-detect`). Two nodes for one task can then exist side by side.
- **`--camera` is explicit and required.** A node never guesses the camera or a stream. The user names them.
- **Fixed defaults only.** A default is a fixed, documented value. A default that depends on the machine, on the
  installed packages or on a measurement is not allowed: the same command line must do the same everywhere.
  Convenience that chooses for the user belongs into the `xblick` command, not into a node.
- **Weights are downloaded at the start**, with `xblick.weights`: a node keeps its list of files and its terms notice,
  prints the notice before a download, and offers `--download-only` (for setup scripts) and `--no-download` (for
  machines that must not download), and `--weights-dir`. The node passes the options that select its weights to
  `ensure` and `download_only`, for example `options=["--model", args.model]`. A line about missing weights then
  names the command that downloads exactly these files.
- **Files go to the node's cache and data directories.** The weights and what the node builds from them (engines,
  compiled kernels) go to `xblick.paths.cache_dir("<node>")`, what a user makes to `data_dir("<node>")`. `<node>`
  is the short name, `yolox` for `xblick-yolox`. A node keeps no files in its checkout, so that it works the same
  when pip installs it. A node that kept weights in its checkout before names that place in `Store(former=[...])`.
  [Where files are](../reference/files.md) lists the places and the variables.
- **A queryable replies and drops the query at once.** A node that serves a command or a parameter replies in the
  query's callback and ends it. It does long work outside the callback and keeps no query object. A node that keeps
  the query after its reply keeps the query open until the caller's timeout. The caller's session then adds an error
  reply `Timeout`. A caller takes that reply for a second node and sends nothing. `node.Parameters` does this right.
- **Frames follow ROS's model.** A node that publishes transforms names its own frames after its camera or its
  streams, such as `test_camera_color`, and never after a frame of a robot model. A camera
  owns a base frame and its internal frames below it. Only the program that knows the robot sends the link from a
  robot frame to the camera's base frame. No frame gets two parents: a program that gives a frame a second parent
  writes one error line that names both parents and both nodes
  ([several cameras and tf](../integrations/ros2.md#several-cameras-and-tf)).

## Drawn results (`--overlay`)

A node may offer an image with its results drawn on the colour frame, for a person to look at. It is off by default,
because every such stream is one more topic.

| What | The convention |
| --- | --- |
| option | `--overlay` (`xblick.overlay.add_argument`). Off by default. A start option, read-only as a parameter: "off" means the topic does not exist. |
| stream | `<camera>/<node>/overlay`, rgb8, the colour frame's size, stamp, frame id and camera_info |
| without the option | no publisher: no topic and no info record |
| order | the node publishes its results first, then hands the frame to the overlay |
| drawing | in a thread of its own with a one-frame slot: a newer frame replaces the waiting one. It draws only while somebody subscribes. |

```python
# a sketch: `found` stands for the node's own results
from xblick import overlay

overlay.add_argument(parser)
...
drawn = None
if args.overlay:   # without the option no publisher exists
    drawn = overlay.Overlay(session, camera, NODE, draw=lambda rgb, found: overlay.draw_boxes(
        rgb, found.boxes, [f"{n} {s:.2f}" for n, s in zip(found.names, found.scores)],
        [overlay.colour(c) for c in found.classes]))
...
detections.publish(...)                              # the results first
if drawn is not None:
    drawn.put(frame.stamp_ns, frame.header.frame_id, rgb, found, camera_info=color.camera_info)
    drawn.check()                                    # the drawing thread's error, raised in the loop
```

`xblick.overlay` has drawing helpers for boxes with labels (`draw_boxes`), instances of a label image
(`draw_masks`), keypoints with a skeleton (`draw_points`), point tracks (`draw_tracks`), a fixed colour per class
(`colour`) and depth as colours (`depth_colours`, the map that `xblick view` uses as well).

## Before you release a node

1. **Stamp each result with the stamp of its input.** Pass the capture stamp of the frame that you computed the
   result from. A reader can then match the result with the image and with other nodes' results.
   [Timestamps](../concepts/timestamps.md) lists the rule for each kind of input.
2. **Name the CUDA stream when you publish a device array.** Call `publish(tensor, stream=torch.cuda.current_stream())`.
   Without the name, `publish` waits for all work of the process on that GPU. In one measurement this wait cost 7 ms,
   and a named CUDA stream cost 0.1 ms. [Frames on the GPU](../concepts/gpu-frames.md) has the details.
3. **Offer the options as parameters,** with the live ones named in the README ([above](#options-as-parameters)).
4. **Report diagnostics.** Use `Reporter` and count what you skip. A reader of `/diagnostics` must see
   whether the node works, waits or drops frames.
5. **Fail fast.** Raise with a message that says what to do when the configuration is wrong or an input is missing.
   Do not add a default that hides the mistake. Call `color.check()` in your loop and `camera.check_local` after the
   first frame.
6. **Limit the rate by stamp and pair as a pair.** Offer `--max-hz` through `node.add_arguments`, and limit only the
   primary stream. [Pairing streams](pairing-streams.md) shows how.
7. **Check for the MPS daemon if the node shares a GPU.** Call `xblick.mps.check()` before the first CUDA call.
   [Sharing a GPU](sharing-a-gpu.md) explains why.
8. **Start and stop in any order.** Start the node before its camera, restart the camera, and stop the node with
   SIGTERM. The node must end through its `finally` block.
9. **Measure before you optimise.** [Making a node fast](making-a-node-fast.md) describes the method.
