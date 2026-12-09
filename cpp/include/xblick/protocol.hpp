// xblick's wire protocol in one place: topic names, message types, the attachment and the stream's info record. C++
// uses these constants directly; Python reads them from xblick._core.protocol, so both languages always speak the same
// version. The layouts of the rings and their handshake are versioned in ring.hpp and cuda_ring.hpp. The exact format
// is docs/project/one-wire-format-spec.md (its rules are named there by number); ros.hpp has the keys, the attachment,
// the tokens, the hashes and the QoS of rmw_zenoh, the only wire format since 0.6.
//
// Every program is one ROS 2 node on rmw_zenoh (ROS 2 Lyrical). A topic's key is
// <domain>/<topic without the leading />/<pkg>::msg::dds_::<Name>_/RIHS01_<type hash>. A buffer type (a message with a
// uint8[] field: Image, CompressedImage, PointCloud2 and xblick's compressed clouds and rays) has addresses below its
// key K, and a publisher of ours never puts on K itself (volatile endpoints; a transient-local one uses K only):
//
//   K/_buf_cpu            the full message (CDR), for every byte reader together (kBufCpu)
//   K/_buf_xblick_shm/<PC id>   a ring note: where the frame is in a host ring of that PC (kBufShm; ros::pc_chunk)
//   K/_buf_xblick_cuda/<PC id>  a ring note: where the frame is in a GPU ring of that PC (kBufCuda)
//   K/_buf/<gid>          for one stock ROS reader with a backend plugin (NVIDIA's CUDA backend; kBuf)
//
// A stream "<namespace>/<camera>/<stream>" (e.g. test/camera/color) has these topics below /<stream base>:
//
//   image_raw                    sensor_msgs/msg/Image; its ring notes xblick_msgs/msg/ShmImage and CudaImage
//   image_raw/compressed         sensor_msgs/msg/CompressedImage (JPEG, PNG: image_transport's compressed plugin)
//   image_raw/compressedDepth    sensor_msgs/msg/CompressedImage (RVL: image_transport's compressedDepth plugin)
//   camera_info                  sensor_msgs/msg/CameraInfo (one per published frame, the same header)
//
// A point cloud stream has below its base: cloud (sensor_msgs/msg/PointCloud2; its ring notes ShmPointCloud2 and
// CudaPointCloud2), cloud/compressed (xblick_msgs/msg/CompressedPointCloud2: a cloud on fixed rays) and cloud/rays
// (xblick_msgs/msg/Rays, transient local, a cache of 1: the rays of cloud/compressed).
//
// A camera's fixed transforms go on ROS's /tf_static (transient local), its moving ones and a robot's and a world's
// on /tf, its IMU on /<camera>/imu, its diagnostics on /diagnostics (each status's hardware_id the camera's name). A
// robot's state: /<robot>/joint_states, /<robot>/odom, /<robot>/wrench/<sensor>; a simulated robot's echo of what its
// controller was told: /<robot>/commanded/joints and /<robot>/commanded/tf (no command topics). A world's clock:
// /<world>/clock (--ros-clock KEY sends the clock of KEY on ROS's /clock too). A node's parameters: the six
// rcl_interfaces services /<node>/<service> and /parameter_events. Vision results: /<camera>/<node>/<name>
// (vision_msgs).
//
// Our own keys (spec section 11) start with xblick/<domain>/ (own_key in ros.hpp), have no type hash and are read and
// written as in 0.5: the program record (kSessions/<zid>/kProgram), the stream's info record (<base>/info) with its
// publishers' tokens (<base>/info/<PC id>/<id>) and the readers' want tokens (<base>/want/<PC id>/<id>), and the info
// records of vision results (<camera>/<node>/<name>/info).
//
// Command and control topics with a message type (a controller's command, a controller's torque_step, a controller
// manager's services) are ROS topics and services as all others (David, 2026-11-29); their readers refuse a publisher of another type hash, and a command sample without our object after
// ROS's 33 bytes, or without the command object in it (spec 9.10, command.hpp check_topic_command), is refused.
//
// Every sample, request and reply carries ROS's 33-byte attachment; frames, clouds, camera_info, ring notes,
// detections and diagnostics carry after it our JSON object {"v":1,"seq":<frame number>,"publish_ns":<ns>,
// "source":"<s>","publish_called_ns":<ns>} ("zid" on diagnostics). A command's request carries
// {"xblick_command":1,"node":"<zid>","deadline_ns":<ns>}, its reply {"xblick_command":1,"zid":...,"clock_ns":...,
// "checked":[...]} (protocol.hpp kCommandField; one function writes every attachment: ros::encode_attachment).
//
// Info record (reply of <base>/info): JSON {"v":5,"kind":"image"|"points","xblick":"<package version>",
// "host":"<PC id>","transports":[...],"frame_id":"...","source":"...","cuda_device_uuid":"<hex>"|null,
// "relayed_from":...}, plus "encoding" for an image stream and "fields" for a point cloud stream; "transports" of
// "raw", "compressed" (JPEG, PNG), "compressed_depth" (RVL), "shm" and "cuda".
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>

namespace xblick::protocol
{
    inline constexpr std::string_view kImageRaw = "image_raw";
    inline constexpr std::string_view kCompressed = "image_raw/compressed";
    inline constexpr std::string_view kCompressedDepth = "image_raw/compressedDepth";  // RVL (spec section 10)
    inline constexpr std::string_view kCameraInfo = "camera_info";
    inline constexpr std::string_view kInfo = "info";
    inline constexpr std::string_view kWant = "want";  // below a stream: the readers' want tokens (above)
    // The addresses below a buffer type's key (spec section 6)
    inline constexpr std::string_view kBufCpu = "_buf_cpu";
    inline constexpr std::string_view kBufShm = "_buf_xblick_shm";
    inline constexpr std::string_view kBufCuda = "_buf_xblick_cuda";
    inline constexpr std::string_view kBuf = "_buf";  // then a reader's gid: K/_buf/<gid>
    inline constexpr std::string_view kTfStatic = "tf_static";  // ROS's /tf_static
    inline constexpr std::string_view kTf = "tf";                // ROS's /tf; a controller's /<ctl>/tf
    inline constexpr std::string_view kImu = "imu";                  // below a camera
    inline constexpr std::string_view kDiagnostics = "diagnostics";  // ROS's /diagnostics
    inline constexpr std::string_view kJointStates = "joint_states";  // below a robot
    inline constexpr std::string_view kOdom = "odom";                  // below a robot
    inline constexpr std::string_view kWrench = "wrench";              // below a robot, then the sensor
    inline constexpr std::string_view kCloud = "cloud";                // below a point cloud stream
    // a cloud whose points lie on fixed rays, as each point's range (RVL) and its colour (JPEG): 0.3.63
    inline constexpr std::string_view kCloudCompressed = "cloud/compressed";
    inline constexpr std::string_view kCloudRays = "cloud/rays";  // transient local: the rays of cloud/compressed
    // below a blocking publisher's topic: queryable, its count; one per publisher entity, <topic>/sent/<gid> (gid as
    // 32 hex digits, also in the record), as several publishers share a topic (/tf); <key>/sent for a key of ours
    inline constexpr std::string_view kSent = "sent";
    inline constexpr std::string_view kClock = "clock";      // below a simulation's world
    inline constexpr std::string_view kEvents = "events";    // below a simulation's world (JSON)
    inline constexpr std::string_view kCommand = "command";  // below a controller (RobotState): a command topic
    // below a simulated robot: what its controller was told (joints, tf), an echo without a command object; no part
    // kCommand, so no command topic (rule 12.8; decision 29 (a), David 2026-12-05; it was <robot>/command/<name>)
    inline constexpr std::string_view kCommanded = "commanded";
    inline constexpr std::string_view kController = "controller";  // below a robot, then the instance
    inline constexpr std::string_view kRecord = "record";  // below a controller: its records (Float64MultiArray)
    inline constexpr std::string_view kStatus = "status";  // below a controller: its status at its status rate
    inline constexpr std::string_view kTorqueStep = "torque_step";  // below a controller: queryable (TorqueStep)
    inline constexpr std::string_view kControllerManager = "controller_manager";  // below a robot: its services
    inline constexpr std::string_view kListControllers = "list_controllers";
    inline constexpr std::string_view kSwitchController = "switch_controller";
    inline constexpr std::string_view kUnloadController = "unload_controller";
    inline constexpr std::string_view kCreateController = "create_controller";
    inline constexpr std::string_view kGetControllerConfig = "get_controller_config";
    inline constexpr std::string_view kGetConfigFile = "get_config_file";
    // A node's parameters, as ROS 2's (rcl_interfaces): the six services /<node>/<service>, ROS services of the node,
    // and every node's ParameterEvents on ROS's /parameter_events (the event's `node` names the node).
    inline constexpr std::string_view kListParameters = "list_parameters";
    inline constexpr std::string_view kDescribeParameters = "describe_parameters";
    inline constexpr std::string_view kGetParameters = "get_parameters";
    inline constexpr std::string_view kGetParameterTypes = "get_parameter_types";
    inline constexpr std::string_view kSetParameters = "set_parameters";
    inline constexpr std::string_view kSetParametersAtomically = "set_parameters_atomically";
    inline constexpr std::string_view kParameterEvents = "parameter_events";
    // Our own keys start with kOwn/<domain>/ (ros::own_key).
    inline constexpr std::string_view kOwn = "xblick";
    // Every program's declaration (since 0.5.9): below the own key kSessions/<the session's Zenoh id> the liveliness
    // token kProgram while the session is open, and a queryable on the same key that answers the program record at
    // once, compact JSON {"v":1,"kind":"program","zid":"<id>","program":"<name>","version":"<the program's
    // version>"|null,"xblick":"<package version>","language":"python"|"c++","names":["<camera or node name>",...],
    // "host":"<hostname>","command":["<argv>",...],"pid":<n>,"started_ns":<the process's start, ns since the epoch>}.
    // Readers take the fields they know. A program declares it before its node's token (spec rule 4.10).
    inline constexpr std::string_view kSessions = "sessions";
    inline constexpr std::string_view kProgram = "program";
    // A command's node and deadline (since 0.5.13), in 0.6 the rest of the attachment after ROS's 33 bytes. A receiver
    // that takes part (xblick's Parameters and record and play node; another receiver only if its own code uses
    // CommandQuery) answers the read before a command, and the command, with the reply object, compact JSON
    // {"xblick_command":1,"zid":"<its session's Zenoh id>","clock_ns":<its CLOCK_BOOTTIME now>,"checked":[...]}
    // ("node", "deadline": what it checked before executing the command; empty for a read). A command whose read was
    // answered so carries the request object {"xblick_command":1,"node":"<the zid of that answer>","deadline_ns":
    // <the time the sender stops waiting, on that node's CLOCK_BOOTTIME, ns>}. The receiver refuses a command meant
    // for another node on receipt and one whose deadline has passed just before its effect, by an error reply whose
    // encoding is "text/plain;<kNotTarget|kExpired>" (kInvalidCommand: an object with kCommandField that breaks
    // the rules of command.hpp, or a deadline more than kCommandMaxAheadNs ahead). A rest without the bytes
    // "xblick_command" is another program's and is ignored. A read answer without the reply object means only that
    // its receiver does not take part, whatever its version.
    // Version 1 grows by new fields, which every reader ignores.
    // The identity is the session's Zenoh id, random unless a Zenoh configuration sets "id": two programs given the
    // same id are one node to this check.
    inline constexpr std::string_view kCommandField = "xblick_command";
    inline constexpr std::uint32_t kCommandVersion = 1;
    inline constexpr std::string_view kExpired = "xblick-expired";
    inline constexpr std::string_view kNotTarget = "xblick-not-target";
    inline constexpr std::string_view kInvalidCommand = "xblick-invalid-command";
    inline constexpr std::uint32_t kCommandMaxDepth = 16;        // nesting of a command's attachment, at most
    inline constexpr std::size_t kCommandMaxBytes = 65536;      // its length, at most
    inline constexpr std::int64_t kCommandMaxAheadNs = 86400LL * 1000000000LL;  // a deadline at most 24 h ahead

    inline constexpr std::uint32_t kAttachmentVersion = 1;  // our JSON object after ROS's 33 bytes (spec 5.2)
    // 3 (0.3.59): the rings' keys name host and GPU; 4 (0.5.0): the field "durchblick" is "xblick"; 5 (0.6): the
    // transports name compressed_depth for RVL
    inline constexpr std::uint32_t kInfoVersion = 5;
    inline constexpr std::uint32_t kSentVersion = 1;  // the reply of <topic>/sent/<gid> and <key>/sent
    inline constexpr std::uint32_t kProgramVersion = 1;  // the program record

    // A message type by its ROS name (pkg/msg/Name, pkg/srv/Name_Request). Its key names it with its type hash
    // (ros.hpp hash_of); the sample's Zenoh encoding is Zenoh's default.
    struct MessageType
    {
        std::string_view name;
    };

    inline constexpr MessageType kImageType{"sensor_msgs/msg/Image"};
    inline constexpr MessageType kCompressedImageType{"sensor_msgs/msg/CompressedImage"};
    inline constexpr MessageType kCameraInfoType{"sensor_msgs/msg/CameraInfo"};
    inline constexpr MessageType kTFMessageType{"tf2_msgs/msg/TFMessage"};
    inline constexpr MessageType kImuType{"sensor_msgs/msg/Imu"};
    inline constexpr MessageType kDiagnosticArrayType{"diagnostic_msgs/msg/DiagnosticArray"};
    inline constexpr MessageType kShmImageType{"xblick_msgs/msg/ShmImage"};
    inline constexpr MessageType kCudaImageType{"xblick_msgs/msg/CudaImage"};
    inline constexpr MessageType kPointCloud2Type{"sensor_msgs/msg/PointCloud2"};
    inline constexpr MessageType kShmPointCloud2Type{"xblick_msgs/msg/ShmPointCloud2"};
    inline constexpr MessageType kCudaPointCloud2Type{"xblick_msgs/msg/CudaPointCloud2"};
    inline constexpr MessageType kCompressedPointCloud2Type{"xblick_msgs/msg/CompressedPointCloud2"};
    inline constexpr MessageType kRaysType{"xblick_msgs/msg/Rays"};
    inline constexpr MessageType kDetection2DArrayType{"vision_msgs/msg/Detection2DArray"};
    inline constexpr MessageType kDetection3DArrayType{"vision_msgs/msg/Detection3DArray"};
    inline constexpr MessageType kClassificationType{"vision_msgs/msg/Classification"};
    inline constexpr MessageType kJointStateType{"sensor_msgs/msg/JointState"};
    inline constexpr MessageType kOdometryType{"nav_msgs/msg/Odometry"};
    inline constexpr MessageType kWrenchStampedType{"geometry_msgs/msg/WrenchStamped"};
    inline constexpr MessageType kClockType{"rosgraph_msgs/msg/Clock"};
    inline constexpr MessageType kFloat64MultiArrayType{"std_msgs/msg/Float64MultiArray"};
    inline constexpr MessageType kStringType{"std_msgs/msg/String"};  // a text, such as an episode's events
    inline constexpr MessageType kRobotStateType{"moveit_msgs/msg/RobotState"};  // a controller's command
    // a node's parameters (rcl_interfaces, as ROS 2's): the event and the services' requests and responses
    inline constexpr MessageType kParameterEventType{"rcl_interfaces/msg/ParameterEvent"};
    inline constexpr MessageType kListParametersRequestType{"rcl_interfaces/srv/ListParameters_Request"};
    inline constexpr MessageType kListParametersResponseType{"rcl_interfaces/srv/ListParameters_Response"};
    inline constexpr MessageType kDescribeParametersRequestType{"rcl_interfaces/srv/DescribeParameters_Request"};
    inline constexpr MessageType kDescribeParametersResponseType{"rcl_interfaces/srv/DescribeParameters_Response"};
    inline constexpr MessageType kGetParametersRequestType{"rcl_interfaces/srv/GetParameters_Request"};
    inline constexpr MessageType kGetParametersResponseType{"rcl_interfaces/srv/GetParameters_Response"};
    inline constexpr MessageType kGetParameterTypesRequestType{"rcl_interfaces/srv/GetParameterTypes_Request"};
    inline constexpr MessageType kGetParameterTypesResponseType{"rcl_interfaces/srv/GetParameterTypes_Response"};
    inline constexpr MessageType kSetParametersRequestType{"rcl_interfaces/srv/SetParameters_Request"};
    inline constexpr MessageType kSetParametersResponseType{"rcl_interfaces/srv/SetParameters_Response"};
    inline constexpr MessageType kSetParametersAtomicallyRequestType{"rcl_interfaces/srv/SetParametersAtomically_Request"};
    inline constexpr MessageType kSetParametersAtomicallyResponseType{"rcl_interfaces/srv/SetParametersAtomically_Response"};
    // a controller's torque step and a robot's controller manager (ROS 2's controller_manager_msgs, xblick's own)
    inline constexpr MessageType kTorqueStepRequestType{"xblick_msgs/srv/TorqueStep_Request"};
    inline constexpr MessageType kTorqueStepResponseType{"xblick_msgs/srv/TorqueStep_Response"};
    inline constexpr MessageType kListControllersRequestType{"controller_manager_msgs/srv/ListControllers_Request"};
    inline constexpr MessageType kListControllersResponseType{"controller_manager_msgs/srv/ListControllers_Response"};
    inline constexpr MessageType kSwitchControllerRequestType{"controller_manager_msgs/srv/SwitchController_Request"};
    inline constexpr MessageType kSwitchControllerResponseType{"controller_manager_msgs/srv/SwitchController_Response"};
    inline constexpr MessageType kUnloadControllerRequestType{"controller_manager_msgs/srv/UnloadController_Request"};
    inline constexpr MessageType kUnloadControllerResponseType{"controller_manager_msgs/srv/UnloadController_Response"};
    inline constexpr MessageType kCreateControllerRequestType{"xblick_msgs/srv/CreateController_Request"};
    inline constexpr MessageType kCreateControllerResponseType{"xblick_msgs/srv/CreateController_Response"};
    inline constexpr MessageType kGetControllerConfigRequestType{"xblick_msgs/srv/GetControllerConfig_Request"};
    inline constexpr MessageType kGetControllerConfigResponseType{"xblick_msgs/srv/GetControllerConfig_Response"};
    inline constexpr MessageType kGetConfigFileRequestType{"xblick_msgs/srv/GetConfigFile_Request"};
    inline constexpr MessageType kGetConfigFileResponseType{"xblick_msgs/srv/GetConfigFile_Response"};

    // xblick's default Zenoh port (also Zenoh's own default).
    inline constexpr std::uint16_t kDefaultPort = 7447;
}  // namespace xblick::protocol
