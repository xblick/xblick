# Topics

Every topic of Durchblick with its message type and its rate. [Streams and topics](../concepts/streams-and-topics.md)
explains how the names are built.

Every topic is a ROS 2 topic on `rmw_zenoh`'s keys: `<domain>/<topic>/<type>/<type hash>`
([wire specification](../project/one-wire-format-spec.md)). In the tables, `<base>` is the name of a stream, for
example `test/camera/color`. "On request" means that the publisher sends only while a subscriber exists for this
topic or [address](../concepts/addresses.md). Our own keys, marked "own key", are JSON without a message type and start with
`xblick/<domain>/`.

## Camera stream

| Topic | Type | Sent |
| --- | --- | --- |
| `/<base>/image_raw` | `sensor_msgs/msg/Image`, the bytes on the address `_buf_cpu` | on request |
| `/<base>/image_raw/compressed` | `sensor_msgs/msg/CompressedImage`, JPEG or PNG ([codecs](../concepts/transports.md#the-codecs-of-compressed)) | on request |
| `/<base>/image_raw/compressedDepth` | `sensor_msgs/msg/CompressedImage`, RVL for 16-bit depth, image_transport's `compressedDepth` message | on request |
| the address `_buf_xblick_shm/<host>` of `/<base>/image_raw` | `xblick_msgs/msg/ShmImage`, the note of a frame in a host ring | on request |
| the address `_buf_xblick_cuda/<host>` of `/<base>/image_raw` | `xblick_msgs/msg/CudaImage`, the note of a frame in a CUDA ring | on request, if the publisher has a `cuda_device` |
| `/<base>/camera_info` | `sensor_msgs/msg/CameraInfo` with the header of the frame | with every frame, on request |
| own key `<base>/info` | queryable, JSON: kind (`image` or `points`), host, version, transports, encoding or fields. Version 5. | answered when queried |
| own key `<base>/info/<host>/<id>` as a liveliness token | none. It exists while the publisher runs. `<id>` is a random id of the publisher. | to the subscribers of the stream when a publisher comes or goes |
| own key `<base>/want/<host>/<id>` as a liveliness token | none. A subscriber with `auto` on `<host>` holds it while the stream's source has no ring on that host. | to the relay of that host |

`<host>` is the id of the publisher's PC (`xblick._core.host_id()`, the boot id of the machine). A ring reader
listens on the ring address of its own PC only. A reader drops a note whose `host` is another PC, which only a
publisher that puts its notes on the wrong address sends.

## Point cloud stream

| Topic | Type | Sent |
| --- | --- | --- |
| `/<base>/cloud` | `sensor_msgs/msg/PointCloud2`, the whole cloud | on request |
| `/<base>/cloud/compressed` | `xblick_msgs/msg/CompressedPointCloud2`: the ranges of the points on their rays (RVL) and their colours (JPEG or PNG) ([compressed point clouds](../concepts/transports.md#compressed-point-clouds)) | on request, if the publisher has rays |
| `/<base>/cloud/rays` | `xblick_msgs/msg/Rays`, transient local: the direction of each point's ray | once per set of rays, kept for later readers |
| the addresses `_buf_xblick_shm/<host>` and `_buf_xblick_cuda/<host>` of `/<base>/cloud` | `xblick_msgs/msg/ShmPointCloud2`, `CudaPointCloud2`: the fields of the PointCloud2 without data, and the place in a ring | on request |
| own key `<base>/info` | as for a camera stream, with kind `points` | answered when queried |

## Camera

| Topic | Type | Content | Sent |
| --- | --- | --- | --- |
| `/tf_static` | `tf2_msgs/msg/TFMessage`, transient local | the fixed transforms between the camera's frames, for example depth to colour, and a fixed camera's pose in `world` (`xblick cam --pose`). | once, and kept for later readers |
| `/tf` | `tf2_msgs/msg/TFMessage` | the pose of the camera in the world. Parent frame `world`, child a frame of the camera's streams. | one message per image, with the stamp of the image |
| `/<camera>/imu` | `sensor_msgs/msg/Imu` | one message per sample | on request |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | one status for each program that publishes for the camera, the camera in `hardware_id`. The attachment names the sending session (`zid`). | about once per second |

## Node results

| Topic | Type | Content | Sent |
| --- | --- | --- | --- |
| `/<camera>/<node>/<name>` | `vision_msgs/msg/Detection2DArray` | boxes in pixels | one message per processed image, with the stamp of the image |
| | `vision_msgs/msg/Detection3DArray` | box poses in a frame of the camera's `tf_static` | the same |
| | `Classification` | classes without a place, for example the actions in a clip | the same. A clip uses the stamp of its newest image. |
| `/<camera>/<node>/overlay/image_raw` and the other topics of the stream `<camera>/<node>/overlay` | an image stream, rgb8 | the colour frame with the node's results drawn on it, its size, stamp, frame id and camera_info | only when the node was started with `--overlay`, drawn only while somebody subscribes |

Example: `/test/camera/boxer/boxes_3d`. Each node repository lists its topics in its README. The info record of a
node's results is the own key `<camera>/<node>/<name>/info`.

## Parameters

A node with parameters is a ROS node, for example `/test/camera/boxer`. It answers the parameter services of ROS 2.
See [parameters](parameters.md).

| Topic | Type | Sent |
| --- | --- | --- |
| `/<node>/list_parameters`, `describe_parameters`, `get_parameters`, `get_parameter_types`, `set_parameters`, `set_parameters_atomically` | ROS services: `rcl_interfaces/srv/<Service>` | answered when called |
| `/parameter_events` | `rcl_interfaces/msg/ParameterEvent` of every node. The field `node` is the full name of the node. | at each declaration and each change |

## Programs

Every program on Durchblick's library declares itself. See [the protocol](../concepts/protocol.md#every-program-declares-itself).

| Topic | Type | Sent |
| --- | --- | --- |
| own key `sessions/<zid>/program` | liveliness token | while the session is open |
| own key `sessions/<zid>/program` | queryable: the program record, JSON | answered when queried |

## Robot state

A robot publishes its state below its namespace, for example `robot`. It sends one message per state sample,
stamped with the robot's time.

| Topic | Type | Content |
| --- | --- | --- |
| `/<robot>/joint_states` | `sensor_msgs/msg/JointState` | position (rad, m), velocity and effort (Nm, N) of every joint. A quantity that the source lacks is an empty sequence. |
| `/tf` | `tf2_msgs/msg/TFMessage` | the chain `world` → `map` → `odom` → root, each link as its own transform, and every robot frame relative to the root |
| `/<robot>/odom` | `nav_msgs/msg/Odometry` | the platform in `odom`, and its velocity in the root frame |
| `/<robot>/episodes/events` | `std_msgs/msg/String` | an episode's events as JSON text, published by the program that runs the episodes, such as a teleoperation. `xblick record` records it by default. |
| `/<robot>/wrench/<sensor>` | `geometry_msgs/msg/WrenchStamped` | a force-torque sensor in its frame |

Each link of the localisation chain is a transform of its own, so a consumer can replace `world` → `map` with its
own localisation. On a robot, a bridge from the robot's software publishes these topics.
In a simulation, the simulator publishes them.

A camera's transform on `/tf` that comes from a robot's state carries the stamp of the state. A reader interpolates the pose at
the stamp of an image.

## Simulated world

A simulation publishes the topics of the robot unchanged. In addition it publishes its world below a namespace of
its own, for example `sim`, and the commands that the robot's controller receives. `xblick.sim.SimPublisher`
does this. Every sample carries the simulated time.

| Topic | Type | Content | Default rate |
| --- | --- | --- | --- |
| `/tf` | `tf2_msgs/msg/TFMessage` | the pose of every simulated body in `world`. The child frame is the name of the body. | with every frame of the fastest camera, or `state_hz` |
| `/<world>/clock` | `rosgraph_msgs/msg/Clock` | the simulated time, as `/clock` in ROS | the control rate (1 kHz) |
| own key `<world>/events` | JSON | task events: `start`, `phase`, `success`, `failure` with `reason`, `end`, or others | one sample per event |
| `/<robot>/commanded/joints` | `sensor_msgs/msg/JointState` | what the controller was told per joint: position, velocity or effort. The closure of a hand is its position. | the control rate |
| `/<robot>/commanded/tf` | `tf2_msgs/msg/TFMessage` | commanded poses, such as the TCP target of a hand, in `header.frame_id` | the control rate |

An event is a JSON object such as `{"v":1,"stamp_ns":…,"event":"phase","phase":"grasp"}`. We chose JSON over
`std_msgs/String` because MCAP readers show a typed, versioned object directly.

In a simulation, `/<robot>/joint_states` also arrives at the control rate. The robot's transforms on `/tf` and
`/<robot>/odom` arrive with the state of the world. The `/<robot>/commanded/*` topics record what a simulated robot was
told, for recordings and datasets. They are plain data, no command topics: a robot takes its commands on its
controller's topic ([Controller](#controller)).

## Controller

A client, such as a teleoperation or a policy, drives a controller of the robot on the controller's topics below
`/<robot>/controller/<instance>`. The instance is the name of the controller by its role, for example `arms`.

**Commands.** The client publishes one `moveit_msgs/msg/RobotState` per command on `…/command`. A command topic
has a part `command`. Its readers stop at a sample of another type hash, and they refuse a sample without
Durchblick's JSON object after ROS's 33 bytes of the attachment, as `ros2 topic pub` sends it
([issue #52](https://github.com/xblick/xblick/issues/52)).

| Field | Content |
| --- | --- |
| `multi_dof_joint_state` | the pose targets. `joint_names` are the controlled frames, and `header.frame_id` is the root frame of the robot. |
| `joint_state` | the joint targets, as positions by name |

Both fields carry the stamp of the command. The joints of an arm without a pose target form a joint target of
their own. The controller accepts or refuses a command as a whole. It refuses a command in two cases:

- The stamp is not newer than the stamp of the last accepted command (stale).
- The stamp differs by more than 250 ms from the controller's clock.

**Reports.** The controller publishes below the same key, once per recorded control cycle. Its parameter
`state_decimation` selects every n-th cycle.

| Topic | Type | Content |
| --- | --- | --- |
| `…/command` | `moveit_msgs/msg/RobotState` | the commands. The client publishes, the controller reads. |
| `…/status` | `diagnostic_msgs/msg/DiagnosticArray` | active, level, the commands accepted and rejected with the reason, and the refusals of the link. Sent at the status rate (for example every 20 ms). |
| `…/joint_states` | `sensor_msgs/msg/JointState` | position, velocity and commanded effort of its joints |
| `…/tf` | `tf2_msgs/msg/TFMessage` | per arm `<tcp>/measured`, `<tcp>/reference` and `<tcp>/target` in the root frame |
| `…/wrench/<arm>` | `geometry_msgs/msg/WrenchStamped` | the wrench that it commands at the TCP of the arm |
| `…/record` | `std_msgs/msg/Float64MultiArray` | every value of the recorded cycles, one batch per message. `layout.dim` is `record` × `value`. The parameter `record_fields` names the values. |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | its status, about once per second, with `<robot>/controller/<instance>` in `hardware_id` |
| `…/hands/joint_states` | `sensor_msgs/msg/JointState` | the measured positions of the hands to which it relays targets, at 50 Hz |

The controller is the parameter node `/<robot>/controller/<instance>` with the parameters `level`,
`state_decimation` and `record_fields` (read-only).

| Service | Type | Content |
| --- | --- | --- |
| `…/torque_step` | `xblick_msgs/srv/TorqueStep` | a torque step on one joint, a command with node and deadline |
| `/<robot>/controller_manager/list_controllers`, `switch_controller`, `unload_controller` | `controller_manager_msgs/srv/*` | the controller manager of ROS 2's model |
| `/<robot>/controller_manager/create_controller`, `get_controller_config`, `get_config_file` | `xblick_msgs/srv/*` | create a controller from a type and a JSON config, read back its config, read a config file of the robot |

The robot's software, or a bridge to it, serves these services.

In Python, `topics.controller(robot, instance, name)` returns the topics. `xblick.controller` has both sides:
`CommandPublisher` and `ControllerSubscriber` for a client, and `CommandSubscriber` and `ControllerPublisher` for a
controller or a simulation. `CommandSubscriber` refuses stale commands.
