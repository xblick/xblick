# Streams and topics

A stream is the sequence of frames from one source, for example the colour images of one camera. A topic is a ROS 2
topic, such as `/test/camera/color/image_raw`. One stream uses several topics, because the raw and the compressed
frames have topics of their own. This page explains how Durchblick names streams and where a node puts its results.
The [topic reference](../reference/topics.md) lists every topic with its message type.

## The name of a stream

```
<namespace>/<camera>/<stream>        for example   test/camera/color
```

- The **namespace** is the system that the camera belongs to, usually a robot.
- The **camera** is one device. All its streams share one clock and one set of coordinate frames.
- The **stream** is one output of the camera, such as `color`, `depth` or `left`.

You pass this name to a publisher or a subscriber. You never write the topics below it by hand. A name with a
leading `/` is a ROS topic, as `ros2 topic list` prints it. A name without one is a stream of ours.

Each part of a name has letters, digits and `_` only, and it does not start with a digit, as ROS requires.
`topics.ros_topic` makes such a name from values: `ros_topic("track", 16282, "mask")` is `/track/t_3f9a/mask`.

## The topics of a stream

Below the name of a stream, Durchblick uses the topic layout of ROS 2's `image_transport`.

| Topic | Content | Who uses it |
| --- | --- | --- |
| `/<stream>/image_raw` | the pixels, and below its key the notes of the host ring and the CUDA ring | `raw`, `shm` and `cuda` subscribers |
| `/<stream>/image_raw/compressed` | a JPEG or a PNG | `compressed` subscribers |
| `/<stream>/image_raw/compressedDepth` | RVL for 16-bit depth, as image_transport's `compressedDepth` plugin writes it | `compressed_depth` subscribers |
| `/<stream>/camera_info` | the calibration, with the same header as the frame | subscribers with `camera_info=True` |
| own key `xblick/<domain>/<stream>/info` | a record of the publisher: host, version, transports, encoding | `auto` subscribers, `xblick list` |

The ring notes have no topic of their own. They travel on two addresses below the key of `image_raw`, and each of
the two addresses ends in the publisher's PC id. A ring reader listens on the addresses of its own PC only. A note
names its PC and its GPU.
[Addresses](addresses.md) explains the addresses, and [Transports](transports.md) explains how a subscriber selects
one.

A point cloud stream has the same structure with `cloud` in place of `image_raw`. Its `cloud/compressed` needs
the rays of the points. The publisher sends them on `/<stream>/cloud/rays`, a topic that keeps the last table for
readers that start later ([compressed point clouds](transports.md#compressed-point-clouds)).

## What belongs to a camera

Some topics describe the camera as a whole. The transforms and the diagnostics go to ROS's global topics, as tf2 and
ROS's tools expect.

| Topic | Content |
| --- | --- |
| `/tf_static` | the fixed transforms between the camera's frames, for example from depth to colour, and a fixed camera's pose in the world |
| `/tf` | the pose of the camera in the world, one message per image |
| `/<camera>/imu` | the samples of the camera's inertial sensor |
| `/diagnostics` | the state of every program that publishes for this camera, about once per second. Each status names the camera in `hardware_id`. |

The frames follow ROS's model. A camera owns its frame names: a base frame of its own, and its internal frames
below it. The program that knows the robot sends one link from a robot frame to the camera's base frame. No frame
gets two parents, because tf2 keeps one parent per frame. So a camera names its frames after its streams, never
after a frame of a robot model ([several cameras and tf](../integrations/ros2.md#several-cameras-and-tf)).

## Where a node puts its results

A node reads the streams of a camera and publishes what it computed about them. Its results belong to that camera,
so they sit below it:

```
/<camera>/<node>/<name>              for example   /test/camera/sam3/instances
```

This rule has three useful consequences.

- A node runs on any camera. You give it the camera's name, and its outputs follow.
- Two cameras can run the same node without a conflict.
- A viewer finds every result of a camera below one prefix. `xblick rerun` uses this to show all results without
  options.

A result carries the stamp of the image that it was computed from. A consumer can therefore match a mask, a pose
and an image of the same instant. [Timestamps](timestamps.md) has the rules.

## Robot state and simulated worlds

A robot publishes its state below its namespace: `/<robot>/joint_states`, `/<robot>/odom` and
`/<robot>/wrench/<sensor>`. Its transforms go to `/tf`. A simulation publishes its world below a namespace of its
own, for example `/sim/clock`, and its bodies' poses on `/tf`.

A simulation publishes exactly the topics of the robot that it simulates. A consumer therefore needs no second code
path for the simulation. Each sample states in its metadata where it came from: `source` is `sim`, `robot`, `test`,
`video` or `cam`.

## Related pages

- [Topic reference](../reference/topics.md): every topic, type and rate.
- [Protocol](protocol.md): the message types and their hashes.
- [Addresses](addresses.md): the keys below an image's or a cloud's topic.
- [Parameters](../reference/parameters.md): the services by which a node offers its settings.
