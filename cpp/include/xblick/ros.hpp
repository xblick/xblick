// ROS 2 on Zenoh in C++, xblick's only wire format since 0.6: the keys, type names, type hashes, attachments, QoS
// strings and liveliness tokens of rmw_zenoh_cpp 0.10.6 or newer (ROS 2 Lyrical). Every program is one ROS node.
// docs/project/one-wire-format-spec.md is the exact format (its rules are named "rule n.m" below); Python's
// xblick.ros implements the same rules, and tests/test_cpp_ros.py and tests/test_cpp_interop.py compare the two.
//
//   key        <domain>/<topic without the leading />/<pkg>::msg::dds_::<Name>_/RIHS01_<type hash> (rule 3.1);
//              a reader subscribes with '*' in place of the hash (data_pattern, rule 3.6) and checks the hash of
//              each sample (section 12)
//   addresses  a volatile entity of a buffer type (buffer_fields()) never puts on its key K: K/_buf_cpu (bytes),
//              K/_buf_xblick_shm/<PC id> and K/_buf_xblick_cuda/<PC id> (ring notes of that PC), K/_buf/<gid> (one
//              stock reader with a backend plugin) (section 6)
//   attachment int64 sequence number, int64 source timestamp (ns since the epoch), a length byte 16 and the gid
//              (33 bytes), then on some samples our JSON object (section 5; encode_attachment writes every one)
//   tokens     @ros2_lv/<domain>/<zid>/<node id>/<node id>/NN/<enclave>/<namespace>/<node> (a node);
//              @ros2_lv/<domain>/<zid>/<node id>/<entity id>/<MP|MS|SS|SC>/<enclave>/<namespace>/<node>/<topic>/
//              <type>/RIHS01_<hash>/<qos>[/backends:<name>:<meta>;...] (an entity), every '/' inside a name written as
//              '%', the backends' fields escaped (escape_backend_field)
//   gid        XXH3-128 of the entity's token key (ros_gid.hpp)
//
// A session opened by open_session is the program's node (ros::of(session) its Ros).
//
// The session stays in place: the entities here (Publisher, Subscriber, Service, Client, Graph, GpuLink) and the
// objects made on a session (CameraPublisher, the subscribers, Parameters) keep a reference to the zenoh::Session they
// were made with and use it later: when the first Parameters rename the program's node, and in Zenoh's threads (a
// transient-local Subscriber's history query to a publisher that comes later). Move the session (open_session returns
// it by value) only before the first of them is made, and destroy it only after the last has gone.
//
// /tf_static and a cloud's rays (transient local): rmw_zenoh uses zenoh-ext's AdvancedPublisher with a cache, which
// zenoh-c offers only with its unstable API (not in its standalone release). Publisher here stands in for it with the
// parts a late ROS subscriber uses: the cache's liveliness token and queryable <key>/@adv/pub/<zid>/<id>/_ answering
// the last `depth` samples. Not offered: sample sequence numbers and heartbeats (sample-miss detection); a late
// subscriber may get a cached sample twice (its history query and its late-publisher query), which tf2 takes as the
// same transform.
#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <exception>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <utility>
#include <variant>
#include <vector>

#include <zenoh.hxx>

#include "xblick/command.hpp"
#include "xblick/protocol.hpp"
#include "xblick/ros2_cdr_msgs.hpp"
#include "xblick/ros_cuda.hpp"
#include "xblick/ros_gid.hpp"

namespace xblick::ros
{
    inline constexpr std::string_view kRmwZenoh = "0.10.8";  // the rmw_zenoh_cpp version followed (ROS 2 Lyrical)
    inline constexpr std::string_view kAdminSpace = "@ros2_lv";
    inline constexpr const char* kDomainEnv = "ROS_DOMAIN_ID";
    inline constexpr int kDefaultDomain = 0;
    inline constexpr std::size_t kAttachmentSize = 33;
    inline constexpr std::size_t kMaxTopicLength = 247;  // rmw's RMW_TOPIC_MAX_NAME_LENGTH (rule 2.2)

    // rmw's QoS enums (rmw/types.h)
    inline constexpr int kSystemDefault = 0, kReliable = 1, kBestEffort = 2;
    inline constexpr int kTransientLocal = 1, kVolatile = 2;
    inline constexpr int kKeepLast = 1, kKeepAll = 2;

    // The 14th token part of every other reader of a buffer type (rule 6.2.5), and of a reader that takes NVIDIA's
    // CUDA descriptors from a stock publisher (rule 6.2.4).
    inline constexpr std::string_view kCpuBackends = "backends:cpu:";
    inline constexpr std::string_view kCudaBackends = "backends:cuda:";

    inline constexpr std::string_view kNode = "NN", kPublisher = "MP", kSubscription = "MS", kService = "SS",
                                      kClient = "SC";

    // A name, a type or a value that ROS 2 does not take.
    class RosError : public std::invalid_argument
    {
    public:
        using std::invalid_argument::invalid_argument;
    };

    // ------------------------------------------------------------------------------------------ names and keys

    // `name` as a fully qualified ROS name (/a/b, at most kMaxTopicLength characters): RosError otherwise, saying why.
    std::string check_ros_name(const std::string& name, const std::string& what = "topic");
    // The ROS topic of one of our names: "/" + name (RosError for a name that is no ROS name, e.g. one with '-').
    std::string topic_of(const std::string& name);
    std::string check_node_name(const std::string& name);
    // A program's ROS node name by default: every character but a letter, digit or '_' written as '_'.
    std::string node_name_of(const std::string& program);
    // /a/b/c -> (/a/b, c); /c -> (/, c).
    std::pair<std::string, std::string> split_node(const std::string& fully_qualified);
    // An xblick name (a camera, test/cam-1) as a ROS namespace, each part as node_name_of writes it (/test/cam_1);
    // "/" for an empty name.
    std::string namespace_of(const std::string& name);
    // (namespace, node) of an xblick name as a ROS node, each part as node_name_of writes it: test/cam-1/probe ->
    // (/test/cam_1, probe). RosError for an empty name.
    std::pair<std::string, std::string> node_of(const std::string& name);
    inline constexpr std::string_view kClockTopic = "/clock";  // ROS's global clock (use_sim_time)
    inline constexpr int kClockWaitS = 1;  // --ros-clock: a program without its clock's publisher by then is told
    // Graph: the query of the declarations there are, which the publishers' tokens wait for (Python's
    // ros.HISTORY_TIMEOUT_S)
    inline constexpr std::uint64_t kGraphHistoryTimeoutMs = 2000;
    // sensor_msgs/msg/Image -> sensor_msgs::msg::dds_::Image_ (a service: pkg/srv/Name -> pkg::srv::dds_::Name_).
    std::string dds_type(const std::string& type_name);
    std::string type_of_dds(const std::string& dds);
    std::string data_key(int domain, const std::string& name, const std::string& type_name,
                         const std::string& type_hash);
    // The key a reader subscribes to: data_key with '*' in place of the hash (rule 3.6).
    std::string data_pattern(int domain, const std::string& name, const std::string& type_name);
    // The type hash in a sample's key: the chunk right after the DDS type, the only chunk with "::" (rule 12.2);
    // empty when the key has none.
    std::string hash_in_key(std::string_view key);
    std::string mangle(std::string name);
    std::string demangle(std::string name);
    // A domain id given as an option, else ROS_DOMAIN_ID, else 0; RosError for one that is no integer >= 0.
    int domain_from(std::optional<std::int64_t> value);
    // A name with a part "command" (what a robot is told: rule 12.8). A simulated robot's echo of what its controller
    // was told, /<robot>/commanded/<name> (protocol::kCommanded), is none.
    bool commanding(const std::string& name);
    // A sample of a command topic (commanding) without our object after ROS's 33 bytes, as a stock ROS node or
    // `ros2 topic pub` sends it: true when a reader refuses it (with one line). The rule of 0.6: command and control
    // topics with a message type are ROS topics, their readers always strict on the type hash, and such a sample is
    // refused. The one place that decides it; an option to accept such commands is GitHub issue #52 of xblick/xblick.
    bool refuses_without_tail(const std::string& topic);
    // Whether a command (a sample of a command topic, a request of a command service) without our part of the
    // attachment is taken: false in 0.6 (spec 9.9.3); an option is GitHub issue #52. Python's
    // ros.accepts_plain_command.
    bool accepts_plain_command();
    // Our own key (spec section 11) of `rest` on a domain: xblick/<domain>/<rest> (protocol::kOwn), every leading and
    // trailing '/' of `rest` removed (Python's topics.own).
    std::string own_key(int domain, std::string_view rest);

    // ----------------------------------------------------------------------------------------- addresses

    // Where a publisher of a topic puts and a reader reads (section 6): the key K itself, or below it.
    enum class Address
    {
        Key,   // K: a message of a type that is no buffer type, or a transient-local one
        Cpu,   // K/_buf_cpu: the message's bytes, for every byte reader
        Shm,   // K/_buf_xblick_shm/<PC id>: a host ring's note, for the readers of that PC
        Cuda,  // K/_buf_xblick_cuda/<PC id>: a GPU ring's note, for the readers of that PC
    };
    const char* to_string(Address address);
    // A PC id as one key chunk of a ring address (rule 6.5): '%', ';', ':', '/', '*', '$', '#' and '?' written as
    // %25, %3B, %3A, %2F, %2A, %24, %23 and %3F (a boot id stays as it is); RosError for an empty one. Python's
    // ros.pc_chunk.
    std::string pc_chunk(std::string_view pc_id);
    // K, K/_buf_cpu, K/_buf_xblick_shm/<pc_chunk(pc_id)>, K/_buf_xblick_cuda/<pc_chunk(pc_id)> (also of a pattern:
    // data_pattern's K*). A ring address names a PC: RosError without `pc_id`. A publisher puts its notes on the
    // address of its own PC (Ros::pc_id), a reader subscribes to the address of its own PC.
    std::string address_key(const std::string& key, Address address, std::string_view pc_id = {});
    // K/_buf/<gid as 32 lowercase hex digits>: one reader's private address.
    std::string private_address(const std::string& key, const Gid& gid);

    // ----------------------------------------------------------------------------------------------- attachment

    // ROS's 33 bytes and the rest after them (`tail`: our JSON object, or empty; section 5).
    struct Attachment
    {
        std::int64_t seq = 0;
        std::int64_t source_ns = 0;
        Gid gid{};
        std::string tail;
    };
    // Every attachment of ours: ROS's 33 bytes, then `tail` (our JSON object; empty: none).
    std::vector<std::uint8_t> encode_attachment(std::int64_t seq, std::int64_t source_ns, const Gid& gid,
                                                std::string_view tail = {});
    // The 33 bytes and the rest; RosError for fewer than 33 bytes or a length byte that is not 16 (rule 5.3.2).
    Attachment decode_attachment(std::span<const std::uint8_t> data);
    // A sample's rest as our JSON object of rule 5.2.2 (an object with "v" 1, nothing after it): true; else the rest
    // is not ours and is left out (rule 5.3.5).
    bool tail_is_ours(std::string_view tail);
    // a topic sample's tail: one JSON object with "v" 1 (rule 5.3.4)
    bool tail_is_frame(std::string_view tail);

    // ------------------------------------------------------------------------------------------------------ QoS

    // The QoS of a ROS entity as rmw_zenoh writes it into the token: each field empty when it is rmw_zenoh's
    // default (reliable, volatile, keep last, depth 42, durations infinite, liveliness automatic).
    struct Qos
    {
        int reliability = kReliable;
        int durability = kVolatile;
        int history = kKeepLast;
        int depth = 42;
        std::pair<std::string, std::string> deadline{};
        std::pair<std::string, std::string> lifespan{};
        std::string liveliness{};
        std::pair<std::string, std::string> lease{};

        std::string key() const;
        static Qos parse(const std::string& text);  // RosError for one rmw_zenoh would not read
        bool operator==(const Qos&) const = default;
        // A reader's queue depth (rule 13.3.1); the setting `blocking` (rule 13.3.2, named blocking as in 0.5:
        // reliable with keep-all history, BLOCK congestion control): copies with them.
        Qos with_depth(int depth) const;
        Qos blocking() const;
    };

    inline const Qos kStreamQos{.depth = 1};                                   // section 13.2: every other topic
    inline const Qos kTfQos{.depth = 100};                                     // /tf, as tf2's broadcaster
    inline const Qos kTfStaticQos{.durability = kTransientLocal, .depth = 1};  // /tf_static, as tf2's static one
    inline const Qos kTfStaticReadQos{.durability = kTransientLocal, .depth = 100};  // tf2's static listener
    inline const Qos kRaysQos{.durability = kTransientLocal, .depth = 1};      // /<base>/cloud/rays
    inline const Qos kParametersQos{.depth = 1000};                            // rmw_qos_profile_parameters

    // ---------------------------------------------------------------------------------------------------- tokens

    struct Token
    {
        int domain = 0;
        std::string zid, node_id, entity_id, kind, enclave, ns, node;
        std::optional<std::string> topic, type_name, type_hash;  // an entity's (pkg/msg/Name), not a node's
        std::optional<Qos> qos;
        std::optional<std::string> backends;  // the optional 14th part, "backends:...", escaped as on the wire

        std::string key() const;
        std::string fully_qualified_node() const;
        // The backends of the 14th part, their names and metadata unescaped ({} without one).
        std::map<std::string, std::string> backends_map() const;
        static Token parse(const std::string& key);  // RosError for one rmw_zenoh would refuse
    };

    // A backend's name or metadata as rmw_zenoh escapes it in a token: % ; : / as %25 %3B %3A %2F (rule 4.8).
    std::string escape_backend_field(std::string_view field);
    std::string unescape_backend_field(std::string_view field);
    // backends:<name>:<metadata>;... sorted by name, each field escaped (rule 4.8).
    std::string backends_part(const std::map<std::string, std::string>& backends);
    // The 14th part of a publisher of ours of a volatile buffer type: backends:cpu:;xblick:<PC id> (rule 6.1.5), with
    // this PC's id (host_id(), ring.hpp). The one place of that part.
    std::string publisher_backends(const std::string& pc_id);
    // The PC id in the token of a publisher of ours (its backend "xblick"), empty for another publisher (rule 7.3.1).
    std::string xblick_pc_of(const Token& token);

    // ------------------------------------------------------------------------------------ type hashes (RIHS01)

    // The RIHS01 hash of every type xblick carries: ROS's types (Python's ros.TYPE_HASHES) and xblick_msgs' (the
    // spec's section 8, computed from its texts by Python's ros.message_hash and ros.service_hash; C++ has no RIHS01
    // of its own). tests/test_cpp_ros.py compares the table.
    const std::map<std::string, std::string>& type_hashes();
    std::string hash_of(const std::string& type_name);  // RosError for a type without a hash here

    // Every message type of type_hashes(): true when ROS 2 Lyrical's typesupport says it has Buffer fields (Python's
    // ros.BUFFER_FIELDS, rule 6.4), xblick_msgs' by the same rule.
    const std::map<std::string, bool>& buffer_fields();
    // True for a volatile entity of a buffer type (rule 6.4): its addresses below its key, never on it (rule 6.1.1).
    bool buffered(const std::string& type_name, const Qos& qos);

    // ---------------------------------------------------------------------------------- taking part on the wire

    // How a session takes part (--ros-domain, --ros-node, --ros-params-writable, --ros-clock, --strict-hash;
    // Options::add_session_options): its node <ns>/<node>; follow_parameters: that name is a default, and the
    // program's first parameters give the node theirs (Ros::parameters_node).
    struct Options
    {
        int domain = kDefaultDomain;
        std::string node{};  // empty: node_name_of(the program), filled in by open_session
        bool params_writable = false;  // ROS clients may set parameters; by default ROS's sets are refused
        std::string ns = "/";
        bool follow_parameters = false;
        std::string clock{};  // --ros-clock: the name of ours whose clock also goes to ROS's /clock (empty: none)
        bool strict_hash = false;  // --strict-hash: every reader of the program stops at a different type hash
    };
    // A program's node when nothing is given (Python's session.default_ros_options): ROS_DOMAIN_ID's domain (else 0),
    // the node the program's name (node_name_of; empty program: left empty) in camera's namespace (namespace_of),
    // renamed after the program's first parameters. RosError for a ROS_DOMAIN_ID that is not understood.
    Options default_options(const std::string& program, const std::string& camera = "");
    // The line for an option or setting of 0.5 that 0.6 removed (--no-ros, --ros, XBLICK_ROS): every program is a ROS
    // node (the spec's section 15). default_options and options_from throw it as RosError while XBLICK_ROS is set.
    std::string removed_option(const std::string& name);
    // The options of a command line's values (Python's session.ros_options_from_args). RosError for a domain that is
    // no integer >= 0, a node name ROS does not take (NAME or /namespace/NAME). Without --ros-node:
    // default_options(program, camera).
    Options options_from(std::optional<std::int64_t> domain, const std::optional<std::string>& node,
                         bool params_writable, const std::optional<std::string>& clock, bool strict_hash,
                         const std::string& program, const std::string& camera = "");

    // A ROS node: its name, namespace and id.
    struct NodeName
    {
        std::string name;
        std::string ns = "/";
        std::string id;
        std::string fully_qualified() const;
    };

    class Subscriber;
    struct Attachment;

    namespace detail
    {
        using StaticTransform = std::tuple<std::string, std::array<double, 3>, std::array<double, 4>>;
        // Tests only: until this time (ns since the epoch, system_clock), every Graph's declarations subscriber drops
        // its samples, as if its history came late; the Graph's query of the declarations still has them.
        extern std::atomic<std::int64_t> graph_declarations_dropped_until_ns;
    }

    // A session's part in ROS 2: domain, its program's node, the entity ids (one counter per session, as rmw_zenoh's
    // per context). The program's node carries its publishers, subscribers and its first parameters' services
    // (parameters_node); another node of its fully qualified name in ROS's graph (at the start or later) is said in
    // one line, as ROS's tools only warn. Python's ros.Ros is the same.
    class Ros : public std::enable_shared_from_this<Ros>
    {
    public:
        Ros(std::string zid, const Options& options);
        ~Ros();
        Ros(const Ros&) = delete;
        Ros& operator=(const Ros&) = delete;
        int domain() const { return options_.domain; }
        const std::string& zid() const { return zid_; }
        bool params_writable() const { return options_.params_writable; }
        bool follow_parameters() const { return options_.follow_parameters; }
        bool strict_hash() const { return options_.strict_hash; }
        const std::string& clock() const { return options_.clock; }  // --ros-clock's name, empty without
        const std::string& pc_id() const { return pc_id_; }  // this PC's id (host_id())
        NodeName node() const;  // the program's node, now
        std::string next_id();
        // A new node's name and id (its token: RosNode).
        NodeName add_node(const std::string& name, const std::string& ns = "/");
        // The program's node for the parameters `name` (their xblick name) when they are its first: renamed after
        // them (node_of) when its name is a default (follow_parameters), its entities declared anew. None for further
        // parameters, which make a node of their own (RosNode).
        // `session`: the parameters' (open_session's own may have moved since).
        std::optional<NodeName> parameters_node(const std::string& name, zenoh::Session& session);
        void release_parameters();  // the program's parameters closed
        // `retire` is called with the program's first parameters (parameters_node): the node's services without
        // parameters (Parameters::serve_none) give way to theirs.
        void until_parameters(std::function<void()> retire);
        // An entity on the program's node, made as `as_made`: `rename` called with the node's new name whenever it is
        // renamed (at once when that happened meanwhile). The id for leave().
        std::uint64_t enroll(const NodeName& as_made, std::function<void(const NodeName&)> rename);
        void leave(std::uint64_t id);
        void own(const Gid& gid);  // a gid of this session's entities: its own samples
        // One error line on stderr per frame that this program gives two parents on /tf and /tf_static (tf2 takes
        // one parent per frame), and per static frame that another program sends on /tf_static with another parent
        // or transform (read while a static publisher of it lives, tf_publisher). The transforms still go out.
        void check_tf(std::span<const std::uint8_t> payload, bool is_static);
        // open_session: the node's token and the watch for a second node of its name; detach when the session goes.
        void attach(zenoh::Session& session, const std::string& program);
        void detach();
        // a sample of ROS's /tf_static (a static Publisher's companion, tf_publisher): compared with this program's
        void on_static_sample(std::span<const std::uint8_t> payload, const Attachment& attachment);
        // --ros-clock: the clock's publisher was made. Without one within kClockWaitS of attach, one warning
        // line says so (a program may still make it later: no error).
        void clock_published() { clock_published_.store(true); }
        // The program node's six services without parameters (Parameters::serve_none): one set per node name (its
        // fully qualified name), made by `make` the first time and kept with the session, as its queryables are
        // background ones (one undeclared while the session closes would wait for good); a later serve_none on the
        // same name serves that set again instead of declaring another.
        std::shared_ptr<void> parameterless(const std::string& node, const std::function<std::shared_ptr<void>()>& make);
        std::size_t parameterless_sets() const;  // how many such sets were made (one per node name)
        // The subscription of ROS's /tf_static that compares other programs' static transforms with this program's
        // (on_static_sample): one per Ros, as Python's, made by the first static publisher (tf_publisher) and shared
        // by all of them, so that it goes with the last of them, before the session.
        std::shared_ptr<Subscriber> static_reader(zenoh::Session& session);
        // One command reader of a topic per session while it takes commands (spec 9.10.5, Python's
        // Ros.check_command_reader): RosError, said in one line, when a reader of `topic` entered here still takes
        // them (`taking`); else `taking` is entered and the id for leave_command_reader() returned.
        std::uint64_t enter_command_reader(const std::string& topic, std::function<bool()> taking);
        void leave_command_reader(std::uint64_t id);

    private:
        struct Duplicates;
        void watch_duplicates(zenoh::Session& session);
        void say_static(const std::string& child, const detail::StaticTransform& mine,
                        const detail::StaticTransform& theirs);

        std::string zid_;
        Options options_;
        std::string pc_id_;
        NodeName node_;
        std::atomic<std::uint64_t> ids_{0};
        mutable std::recursive_mutex graph_mutex_;  // node_, the tokens, the enrolled entities (a rename)
        bool attached_ = false;  // attach: its session open (open_session keeps no pointer to it: it moves)
        std::string program_;
        std::optional<zenoh::LivelinessToken> node_token_;
        std::shared_ptr<Duplicates> duplicates_;
        std::map<std::uint64_t, std::function<void(const NodeName&)>> enrolled_;
        std::uint64_t enrolled_ids_ = 0;
        bool parameters_taken_ = false;
        std::function<void()> retire_;  // until_parameters
        std::set<Gid> own_gids_;
        std::mutex tf_mutex_;
        std::map<std::string, std::string> tf_parents_;
        std::vector<std::string> tf_clashes_;
        std::map<std::string, detail::StaticTransform> static_mine_, static_others_;
        std::set<std::string> static_said_;
        std::atomic<bool> clock_published_{false};
        mutable std::mutex parameterless_mutex_;  // parameterless_ (taken before graph_mutex_, never inside it)
        std::map<std::string, std::shared_ptr<void>> parameterless_;
        std::mutex static_reader_mutex_;  // static_reader_ (taken before graph_mutex_, never inside it)
        std::weak_ptr<Subscriber> static_reader_;
        std::mutex command_readers_mutex_;  // command_readers_ (its `taking` takes a reader's own lock inside it)
        std::map<std::uint64_t, std::pair<std::string, std::function<bool()>>> command_readers_;
        std::uint64_t command_reader_ids_ = 0;
        std::jthread clock_check_;  // last: it ends first (it reads the members above)
    };

    // The part in ROS 2 of `session` (opened by open_session); std::logic_error for a session that open_session did
    // not open (every one of its sessions takes part).
    std::shared_ptr<Ros> of(const zenoh::Session& session);
    // The part of `session`, or null for a session that open_session did not open.
    std::shared_ptr<Ros> find(const zenoh::Session& session);
    // our own key of `rest` on the domain of `session` (own_key)
    std::string own_key(const zenoh::Session& session, std::string_view rest);

    namespace detail
    {
        // open_session: the session takes part (its node's token lives as long as the session); an empty node name
        // becomes node_name_of(program).
        void take_part(zenoh::Session& session, const Options& options, const std::string& program);
    }

    // A node's liveliness token (a node besides the program's own: a node's parameters).
    class RosNode
    {
    public:
        RosNode(zenoh::Session& session, std::shared_ptr<Ros> ros, const std::string& name, const std::string& ns);
        const NodeName& name() const { return name_; }

    private:
        NodeName name_;
        std::optional<zenoh::LivelinessToken> token_;
    };

    // What a ROS entity is: its token, its data key, its gid.
    struct Entity
    {
        // backends: the token's 14th part ("" for none); without it the rules of 6.1.5, 6.2.5 and 6.2.6.
        Entity(const Ros& ros, const NodeName& node, std::string_view kind, const std::string& name,
               const std::string& type_name, const Qos& qos, std::string entity_id,
               std::optional<std::string> backends = std::nullopt);
        // Its node renamed (Ros::parameters_node): its token, token key and gid of the node's new name.
        void rename(const NodeName& node);
        Token token;
        std::string token_key;
        std::string key;
        Gid gid;
    };

    // Which addresses a Publisher of a buffer type declares (section 6.1): the bytes (cpu), the host ring's notes
    // (shm), the GPU ring's notes (cuda).
    struct Addresses
    {
        bool cpu = true;
        bool shm = false;
        bool cuda = false;
    };

    // A ROS publisher (section 6.1). A type that is no buffer type, or a transient-local one: on its key K. A
    // volatile buffer type: on the addresses below K that it declares (Addresses), never on K. It puts on an address
    // only while Zenoh's matching status says that a subscriber exists there (rule 6.1.2; transient local: always,
    // into its cache). Transient local (/tf_static, rays): its last `depth` samples answered to late subscribers (the
    // header's note).
    //
    // Private readers (probe of 2026-11-29, ros_ak_lyrical_c_probes.md): a reader of a buffer type whose token has a
    // backends part that is not exactly {cpu} (a stock reader with acceptable_buffer_backends, `backends:cuda:`) listens
    // only on K and K/_buf/<its gid>. A buffered publisher with the cpu address watches the topic's reader tokens and
    // puts each message's bytes on such a reader's private address as well (put on Address::Cpu), unless the message
    // reached it in another form (Message::served: GpuLink's CUDA descriptor). A reader with a 13-part token (Jazzy)
    // gets nothing.
    class Publisher
    {
    public:
        // Our JSON object of a sample (section 5.2) made with the source time of its put (rule 5.1.8); empty: none.
        using Tail = std::function<std::string(std::int64_t source_ns)>;

        Publisher(zenoh::Session& session, Ros& ros, const NodeName& node, const std::string& topic,
                  const std::string& type_name, const Qos& qos = kStreamQos, Addresses addresses = {});
        ~Publisher();
        Publisher(const Publisher&) = delete;
        Publisher& operator=(const Publisher&) = delete;

        // A subscriber on that address now (Zenoh's matching status: any Zenoh subscriber, also one on **); false for
        // an address this publisher does not have. Transient local: always true for Key.
        bool matched(Address address) const;
        // A subscriber on the address of its messages: Key, or Cpu for a buffered publisher.
        bool matched() const;
        // The address of its messages: Key, or Cpu for a buffered one (also when it declares no cpu address).
        Address data_address() const;
        bool buffered() const { return buffered_; }

        // One message (rule 5.1.7): its puts on several addresses share one sequence number, taken at its first put
        // that goes out. Not thread-safe; one at a time per publisher.
        class Message
        {
        public:
            // A put on `address` while it has a subscriber: true when it went out.
            bool put(Address address, std::vector<std::uint8_t>&& payload, const Tail& tail = {});
            bool put(Address address, std::span<const std::uint8_t> payload, const Tail& tail = {});
            // The attachment of a put of the caller's own (GpuLink's private addresses), the sequence number taken.
            std::vector<std::uint8_t> attachment(const Tail& tail = {});
            bool sent() const { return seq_.has_value(); }
            // A private reader that got this message in another form (GpuLink: a CUDA descriptor): its bytes are not
            // sent to it.
            void served(const Gid& gid) { served_.insert(gid); }
            // Somebody takes this message's bytes: a subscriber on K/_buf_cpu, or a private reader not served.
            bool wants_bytes() const;

        private:
            friend class Publisher;
            explicit Message(Publisher& publisher) : publisher_(publisher) {}
            std::int64_t seq();
            Publisher& publisher_;
            std::optional<std::int64_t> seq_;
            std::set<Gid> served_;
        };
        Message message() { return Message(*this); }
        // One message on its data address (while matched; transient local: always). True when it went out.
        bool put(std::span<const std::uint8_t> payload, const Tail& tail = {});
        bool put(std::vector<std::uint8_t>&& payload, const Tail& tail = {});

        const std::string& key() const { return entity_.key; }  // K
        // The key it puts on for `address`: a ring address is that of its own PC (rule 6.1.6).
        std::string address_key(Address address) const { return ros::address_key(entity_.key, address, pc_id_); }
        const std::string& topic() const { return *entity_.token.topic; }
        const std::string& type_name() const { return *entity_.token.type_name; }
        const Qos& qos() const { return *entity_.token.qos; }
        const Entity& entity() const { return entity_; }
        Gid current_gid() const;  // its gid now (a rename of its node changes it)
        // Called with each payload before it goes out (tf_publisher: the frames' parents).
        std::function<void(std::span<const std::uint8_t>)> check;
        // A subscription kept while this publisher lives (tf_publisher, static: ROS's /tf_static of others,
        // Ros::static_reader, shared by the program's static publishers).
        std::shared_ptr<Subscriber> companion_;

        // The private readers known now (their gids).
        std::vector<Gid> private_readers() const;

    private:
        struct Cache;
        struct Private;
        void renamed(zenoh::Session& session, const NodeName& node);
        void send_private(const zenoh::Bytes& payload, std::int64_t seq, const Tail& tail, const std::set<Gid>& served);
        zenoh::Publisher* out(Address address) const;
        void send(zenoh::Publisher& out, zenoh::Bytes&& payload, std::int64_t seq, const Tail& tail);
        Entity entity_;
        bool buffered_ = false;
        std::string pc_id_;       // the PC of its ring addresses (Ros::pc_id at its start)
        std::weak_ptr<Ros> ros_;  // enrolled: on the program's node
        std::uint64_t enrolled_ = 0;
        std::int64_t seq_ = 0;
        mutable std::mutex mutex_;  // seq_, entity_.gid
        std::optional<zenoh::Publisher> key_, cpu_, shm_, cuda_;
        std::shared_ptr<Private> private_;                // buffered with the cpu address: the private readers
        std::optional<zenoh::Subscriber<void>> readers_;  // their tokens
        std::shared_ptr<Cache> cache_;                    // transient local
        std::optional<zenoh::Queryable<void>> cache_queryable_;
        std::optional<zenoh::LivelinessToken> cache_token_;
        std::optional<zenoh::LivelinessToken> token_;     // last: undeclared first
    };

    // ------------------------------------------------------------------------- ROS cameras as ROS names them

    inline constexpr std::string_view kCompressedTopic = "compressed";   // image_transport's <image topic>/compressed
    // image_transport's <image topic>/compressedDepth (ROS's compressedDepth plugin)
    inline constexpr std::string_view kCompressedDepthTopic = "compressedDepth";
    inline constexpr std::string_view kCameraInfoTopic = "camera_info";  // image_transport's, beside the image topic
    // True for a ROS topic as ROS's tools write it (/image_raw, /resize/image): a name with a leading '/'. A name
    // without one is one of our stream bases (test/camera/color).
    bool is_topic(const std::string& name);
    // /cam/image_raw -> /cam/image_raw/compressed
    std::string compressed_topic(const std::string& image_topic);
    // /cam/depth -> /cam/depth/compressedDepth
    std::string compressed_depth_topic(const std::string& image_topic);
    // camera_info in the image topic's namespace: /cam/image_raw -> /cam/camera_info, /image_raw -> /camera_info.
    std::string camera_info_topic(const std::string& image_topic);

    // The publishers in ROS's graph on a domain, as a liveliness subscriber with history keeps their tokens (Python's
    // ros.Graph; one per subscription that looks for stock publishers). `changed` is called in Zenoh's thread when a
    // publisher came or went, or a program of ours appeared. by_xblick(zid): whether a publisher's session declared a
    // program of ours (rule 7.3.1). Known from a second liveliness subscriber with history, of every program's
    // declaration token, declared before the publishers' (not from a query per session, which, ended by its timeout
    // under load, said "not ours" for good): a program declares itself before its node's token (rule 4.10), its
    // tokens arrive in that order, and Zenoh calls the callbacks of one link one after the other. That order holds
    // for tokens that come live, not for the two subscribers' histories (each one a query of its own, whose replies
    // come in no fixed order): the publishers' tokens are held until a liveliness query of every declaration, asked
    // after both subscribers were declared, has its replies (at most kGraphHistoryTimeoutMs). A publisher in the
    // history had its program's declaration before it, so that query has it. A query ended by its timeout under load
    // gives the tokens as before: the declarations' subscriber still brings what it missed, and `changed` is called
    // then. A zid once declared stays ours. No call of `changed` once the destructor has begun.
    class Graph
    {
    public:
        Graph(zenoh::Session& session, int domain, std::function<void()> changed = {});
        ~Graph();
        Graph(const Graph&) = delete;
        Graph& operator=(const Graph&) = delete;
        // The publishers known now, of `topic` or of all, this session's own left out.
        std::vector<Token> publishers(const std::optional<std::string>& topic = std::nullopt) const;
        bool by_xblick(const std::string& zid) const;

    private:
        struct State;
        zenoh::Session& session_;
        std::shared_ptr<State> state_;
        std::optional<zenoh::Subscriber<void>> declarations_;  // declared first, undeclared last
        std::optional<zenoh::Subscriber<void>> subscriber_;
    };

    // The GPU link of one publisher of images of ours (sensor_msgs/msg/Image), as Python's ros_cuda.GpuLink: a stock
    // reader whose token names the backend cuda (rule 6.1.4) gets the frames that are in a CUDA ring as CUDA buffers
    // on its private address K/_buf/<gid> when every condition of ros_cuda.hpp holds; every other private reader gets
    // the bytes there from the Publisher (Publisher's note). plan() before each frame (none: no reader gets
    // descriptors); send_gpu with that plan, which marks the readers served in the message. Not thread-safe apart
    // from the tokens (one publisher). The settings: ros_cuda::kEnableEnv, kSocketsEnv, kShmEnv.
    class GpuLink
    {
    public:
        // RosError for another type than sensor_msgs/msg/Image or a sockets or shm directory that is none.
        GpuLink(zenoh::Session& session, Publisher& publisher, int device,
                std::optional<std::string> socket_dir = std::nullopt, std::optional<std::string> shm_dir = std::nullopt);
        ~GpuLink();
        GpuLink(const GpuLink&) = delete;
        GpuLink& operator=(const GpuLink&) = delete;

        std::optional<ros_cuda::Plan> plan();
        // The frame in slot `slot` of `ring` to the GPU readers of `plan`, as a part of `message` (its sequence
        // number; each reader marked served); the addresses it went to (none when every block is held).
        std::vector<std::string> send_gpu(const ros_cuda::Plan& plan, CudaRingWriter& ring, std::uint32_t slot,
                                          std::uint64_t nbytes, const ros_cuda::ImageHeader& header,
                                          Publisher::Message& message, const Publisher::Tail& tail = {});
        ros_cuda::LinkStats stats() const;

    private:
        struct State;
        std::shared_ptr<zenoh::Publisher> out(const std::string& key);
        std::string buf_key(const std::array<std::uint8_t, 16>& gid) const;
        void say_notes();

        zenoh::Session& session_;
        Publisher& publisher_;
        std::shared_ptr<State> state_;  // the link and the private addresses' publishers, shared with the token callback
        std::optional<zenoh::Subscriber<void>> tokens_;
    };

    // What a reader reads (section 6.2): the bytes (K*, and K*/_buf_cpu for a buffer type), a host ring's notes
    // (K*/_buf_xblick_shm only) or a GPU ring's notes (K*/_buf_xblick_cuda only).
    enum class Reads
    {
        Bytes,
        Shm,
        Cuda,
    };

    // A sample as a reader got it: ROS's attachment and our object after it (empty when it is not ours: rule
    // 5.3.5), its key, the publisher's type hash and whether it differs from the reader's (section 12).
    struct Received
    {
        Attachment attachment;
        std::string key;
        std::string hash;
        bool other_hash = false;
        // A command topic's sample: its command object (spec 9.10), checked on receipt; command_late() checks its
        // deadline again right before the effect.
        std::optional<CommandAttachment> command;
    };

    inline constexpr std::size_t kMaxSaid = 256;   // a reader's "said once" entries, at most (later ones: no line)
    inline constexpr std::size_t kMaxStarts = 4;   // a command reader's chains (starts) per publisher gid, at most
    // the publishers whose refusals go into the status, and the publishers it names in kPublishersKey, at most
    inline constexpr std::size_t kMaxStatusPublishers = 16;
    inline constexpr std::string_view kRefusedPrefix = "refused/";  // status: refused/<gid hex> = "<count> <case>"
    inline constexpr std::string_view kStoppedKey = "commands_stopped";  // status: why the reader stopped
    // status: "<count> <last case>" of the refusals of gids that no publisher token names (spec 9.10.6)
    inline constexpr std::string_view kRefusedUnannouncedKey = "refused/unannounced";
    // status: the gids (32 hex digits, space-separated, the last announced first, kMaxStatusPublishers at most, ""
    // for none) whose publisher tokens the reader knows, so that a sender waits until it is known (spec 9.10.6,
    // CommandSender::ready)
    inline constexpr std::string_view kPublishersKey = "command_publishers";
    // a gid with a command taken this recently keeps its refused/<gid> entry first (spec 9.10.6)
    inline constexpr std::chrono::milliseconds kRecentTaken{2000};

    // A command's deadline right before its effect (spec 9.10.5), on this PC's command clock: kTopicExpired or
    // kTopicAhead; empty to go on (also for a sample without a command object, which a command reader never takes).
    std::optional<CommandRefusal> command_late(const Received& received,
                                               std::int64_t max_ahead_ns = kTopicCommandMaxAheadNs);

    // A ROS subscription: callback(payload, received) for each sample, in Zenoh's thread. It subscribes with '*' in
    // place of the hash (rule 3.6; a transient-local one: the exact key) to the addresses of `reads`. A sample without
    // ROS's attachment, or with fewer than 33 bytes, is dropped with one warning line per topic (rule 5.3). A sample
    // of a publisher with another type hash (section 12): one warning line per publisher, and the sample is taken
    // (marked other_hash); on a command topic that publisher's samples are refused (one line per publisher,
    // refused() counts them) and the others' are taken; strict (--strict-hash) on any other topic: the first one is
    // dropped and the subscription stops, error() says why. A callback that throws on a sample of another hash stops
    // it as well (rule 12.5); on a sample of the same hash one line, and it goes on. Transient local (/tf_static,
    // rays): also the last `depth` samples of every publisher with a publication cache, those there at the start and
    // those that come later (zenoh-ext's AdvancedSubscriber's history; a sample can come twice).
    //
    // With a cuda_device (sensor_msgs/msg/Image, volatile; Python's RosSubscriber with cuda_device): it takes frames
    // that stock publishers have as CUDA buffers on that GPU without a copy through the CPU (ros_cuda.hpp Receiver):
    // its token says kCudaBackends and it reads K* and K*/_buf/<its gid> (rule 6.2.4); gpu_callback gets each sample
    // with the receiver, which reads a sample in the buffer form (ros_cuda::parse_image_payload) when its frame is
    // taken.
    class Subscriber
    {
    public:
        using Callback = std::function<void(std::vector<std::uint8_t>&&, const Received&)>;
        using GpuCallback = std::function<void(std::vector<std::uint8_t>&&, const Received&,
                                               const std::shared_ptr<ros_cuda::Receiver>&)>;
        // strict: none takes the program's --strict-hash; a command topic is always strict.
        Subscriber(zenoh::Session& session, Ros& ros, const NodeName& node, const std::string& topic,
                   const std::string& type_name, Callback callback, const Qos& qos = kStreamQos,
                   Reads reads = Reads::Bytes, std::optional<bool> strict = std::nullopt);
        // publishers: those of the topic known now (a Graph's): the subscription is entered in the backend's registry
        // for them before its token is announced (ros_cuda::Receiver::enter). RosError for another type than
        // sensor_msgs/msg/Image, a transient-local qos or a shm directory (ros_cuda::kShmEnv) that is none.
        Subscriber(zenoh::Session& session, Ros& ros, const NodeName& node, const std::string& topic,
                   const std::string& type_name, GpuCallback gpu_callback, int cuda_device,
                   const std::vector<Token>& publishers = {}, const Qos& qos = kStreamQos,
                   std::optional<bool> strict = std::nullopt);
        ~Subscriber();
        Subscriber(const Subscriber&) = delete;
        Subscriber& operator=(const Subscriber&) = delete;
        const std::string& key() const { return entity_.key; }  // K, with this reader's hash
        const std::string& topic() const { return *entity_.token.topic; }
        const Entity& entity() const { return entity_; }
        bool strict() const;
        // The command samples refused (a command topic: of a publisher with another type hash, without our object
        // after ROS's 33 bytes, or one whose command object breaks a rule of spec 9.10.4); one line per publisher and
        // case.
        std::uint64_t refused() const;
        // Called with the reason of each command refused (in Zenoh's thread), as Python's on_refused.
        void on_refused(std::function<void(const std::string&)> callback);
        // A command topic's limit for a deadline ahead of this PC's clock (kTopicCommandMaxAheadNs by default).
        void max_ahead_ns(std::int64_t ns);
        std::int64_t max_ahead_ns() const;
        // A command topic (spec 9.10.6): a command of publisher `gid` refused above this reader (CommandReader: its
        // deadline when taken, a full queue), in the publisher's refusals, not in refused() (its owner counts it).
        void note_refused(const Gid& gid, const std::string& kase);
        // A command topic: the hold (spec 9.10.3), right before a command's effect, after every other check: false
        // while another publisher holds the reader (the command refused kTopicBusy: counted, said, on_refused); else
        // true, and publisher `gid` holds the reader from now on (or again). A publisher whose token went since the
        // command came is refused kTopicUnknownPublisher (false). CommandReader::take() calls it; a program that acts on a plain Subscriber calls it before it acts.
        // A publisher whose commands are all refused holds nothing.
        bool hold(const Gid& gid);
        // Takes no more commands, for good: each later sample is refused kTopicStopped, status_values() says why.
        void stop_commands(const std::string& why);
        // A command topic: called with a publisher's gid when its last token went (in Zenoh's thread), after this
        // reader forgot what it kept of it; Python's RosSubscriber.on_publisher_gone.
        void on_publisher_gone(std::function<void(const Gid&)> listener);
        std::optional<std::string> stopped() const;
        // What this command reader gives its controller's status (spec 9.10.6): kRefusedPrefix + gid hex = "<count>
        // <last case>" for the kMaxStatusPublishers publishers refused last (first those with a command taken within
        // kRecentTaken), kPublishersKey = the gids whose publisher tokens it knows (the last announced first, at most
        // kMaxStatusPublishers, "" for none), kRefusedUnannouncedKey once there is one, and kStoppedKey = why, once
        // stopped. Python's RosSubscriber.status_values gives the same values in the same order.
        std::vector<std::pair<std::string, std::string>> status_values() const;
        // The refusals per announced publisher gid: (count, last case).
        std::map<Gid, std::pair<std::uint64_t, std::string>> refusals() const;
        std::size_t said() const;  // the "said once" entries kept (at most kMaxSaid)
        // The receiver of a subscription with a cuda_device, else null.
        std::shared_ptr<ros_cuda::Receiver> receiver() const;
        // Why the subscription stopped (a strict reader's different hash, a sample of another hash that its callback
        // could not take): ProtocolError (camera.hpp) naming the topic and both hashes; null while it reads.
        std::exception_ptr error() const;
        // Stops it with `error` (a reader that decodes later, rule 12.5): no further sample is taken.
        void fail(std::exception_ptr error);

    private:
        struct State;
        void declare(zenoh::Session& session, Ros& ros, const NodeName& node, Reads reads);
        void watch_publishers(zenoh::Session& session);  // a command topic: its publishers' tokens (spec 9.10.4)
        Entity entity_;
        std::weak_ptr<Ros> ros_;
        std::uint64_t enrolled_ = 0;
        std::shared_ptr<State> state_;
        std::vector<zenoh::Subscriber<void>> subscribers_;
        std::optional<zenoh::Subscriber<void>> history_;  // transient local: the publishers' cache tokens
        std::optional<zenoh::Subscriber<void>> buffer_;     // cuda_device: K*/_buf/<gid>
        std::optional<zenoh::Subscriber<void>> publishers_;  // cuda_device: the topic's publisher tokens
        std::optional<zenoh::Subscriber<void>> command_publishers_;  // a command topic: its publishers' tokens
        // (the liveliness token is the State's: with a cuda_device it is announced again from Zenoh's threads)
    };

    // ------------------------------------------------------------------ the sending side of a command topic

    inline constexpr std::chrono::milliseconds kClockFresh{2000};   // a reader's clock from a status at most this old
    inline constexpr std::chrono::milliseconds kUnsentLine{5000};  // the line about unsent commands at most this often

    // The status topic whose clock a sender of `command_topic` follows (spec 9.10.7): /<X>/command -> /<X>/status;
    // RosError for a command topic without one.
    std::string status_topic_of(const std::string& command_topic);
    // The two values that a command reader's program puts into its controller's status (spec 9.10.7): "zid", the
    // command reader's session (session.get_zid().to_string()), and "clock_ns", this PC's command_clock_ns() now.
    std::vector<std::pair<std::string, std::string>> clock_values(const std::string& zid);

    // The sending side of a command topic (spec 9.10), Python's ros.CommandSender: a publisher of the newest value
    // that drops when the network is full (kStreamQos, as 0.5), whose every sample carries the command object, meant
    // for the reader whose clock it follows on the status topic (status_topic_of), with a deadline `lead` ahead on
    // that reader's clock, this sender's start (random, start()) and the next count. `target`: that reader's session
    // when several readers' clocks come. put() puts nothing, returns false and counts it in unsent() with one warning
    // line at most every kUnsentLine, while no subscriber is matched, no reader's clock is known, several are and
    // none is named, the deadline is out of range, or the put finds no subscriber; last_unsent() says why. One
    // warning line names the readers' nodes when more than one announces a subscription. It never throws for these: a
    // high-rate stream goes on. A clock counts only from a status whose publisher's token (ROS's graph, the status
    // topic) names the status's zid; others are ignored (ignored_statuses(), one line per publisher). The reader's
    // refusals of this sender's gid in its status (spec 9.10.6) show in refused_by_reader() and one warning line per
    // reader and case, also from a status without a clock (a reader whose program holds back every command), which
    // gives no clock. Thread-safe: the count and the put of one command go together, so counts go out in order.
    // ready() waits until commands can go out and the reader knows this sender (its kPublishersKey), once at the start.
    //
    // The binding (spec 9.10.8), as Python's: the sender is bound to one reader session, `target` from the start,
    // else the reader its first command went to (the one whose clock was fresh). It never moves to another session
    // by itself. Once its first command went out, the binding ends for good when that reader's subscription token
    // goes, when its status says commands_stopped, or when it refuses this sender's commands as kTopicBusy (another
    // sender holds it): put() then returns false with a reason that names the bound session and how to go on (a new
    // sender that names the reader, or rebind() on purpose). A clock that is not fresh holds commands back only while
    // it lasts. A sender without `target` that has seen two readers' clocks fresh at once never binds by itself.
    // TODO(David): whether a softer rule is added (a reader of the same node name after the old token went, with a
    // warning line); it would go into State::successor, the one place for it.
    class CommandSender
    {
    public:
        // RosError for a lead that is not above 0 and at most kTopicCommandMaxAheadNs.
        CommandSender(zenoh::Session& session, Ros& ros, const NodeName& node, const std::string& topic,
                      const std::string& type_name, std::chrono::nanoseconds lead,
                      std::optional<std::string> target = std::nullopt);
        ~CommandSender();
        CommandSender(const CommandSender&) = delete;
        CommandSender& operator=(const CommandSender&) = delete;

        // One command: true when it went out (to the network: whether a reader took it, only its status says).
        bool put(std::span<const std::uint8_t> payload, const std::string& source = "");
        bool matched() const;                  // a subscriber of the command topic (Zenoh's matching status)
        std::vector<std::string> readers() const;  // the nodes that announce a subscription, sorted
        // The reader of the next command: (its session, the offset of its clock), or why there is none.
        std::variant<std::pair<std::string, std::int64_t>, std::string> target() const;
        std::uint64_t sent() const;
        std::uint64_t unsent() const;
        std::string last_unsent() const;
        std::int64_t count() const;            // the last count sent
        const std::string& start() const;      // this sender's start (spec 9.10.1)
        std::uint64_t ignored_statuses() const;
        // "<count> <case> (reader session <zid>)": the last refusals of this sender that its bound reader's status
        // named; empty without one.
        std::string refused_by_reader() const;
        // Binds the sender to the reader of session `node` on purpose, also after its binding ended (one line).
        void rebind(const std::string& node);
        std::optional<std::string> bound() const;  // the reader session it is bound to, none before
        std::string bound_node() const;            // that reader's node, once a command went to it
        std::string binding_ended() const;         // why the binding ended, empty while it holds
        // that reader's "<count> <last case>" of refused commands of publishers it does not know; empty without.
        std::string refused_unannounced() const;
        // Waits up to `timeout` until a command can go out (a subscriber is matched and target() names a reader) and
        // that reader knows this sender's publisher: its gid in the reader's status (kPublishersKey, spec 9.10.6);
        // before, the reader refuses its commands kTopicUnknownPublisher. True then, false at the timeout (target(),
        // known_by_reader() say what is missing). A wait once at the start, no acknowledgement per command: the
        // commands stay fire-and-forget. A reader whose status does not say which publishers it knows (an older
        // reader): true as soon as a command can go out, said in one warning line per reader session (its first
        // commands may then be refused kTopicUnknownPublisher). The reader names at most kMaxStatusPublishers
        // publishers, the last announced first: when that many other publishers were announced after this sender and
        // are still there, ready() times out although the reader knows it (fails safe). Python's CommandSender.ready.
        bool ready(std::chrono::nanoseconds timeout);
        // Whether the reader this sender is bound to, before its binding the one reader whose clock is fresh, names
        // this sender's publisher gid in its status's kPublishersKey: true, false (also when there is no such reader),
        // or none when that reader's status does not say which publishers it knows. Python's
        // CommandSender.known_by_reader (its status()["known_by_reader"]).
        std::optional<bool> known_by_reader() const;
        const Publisher& publisher() const { return *publisher_; }

    private:
        struct State;
        bool not_sent(const std::string& reason);
        std::shared_ptr<State> state_;
        std::unique_ptr<Publisher> publisher_;     // first: its token before the first command
        std::optional<zenoh::Subscriber<void>> readers_;
        std::optional<zenoh::Subscriber<void>> status_publishers_;  // the status topic's publisher tokens
        std::unique_ptr<Subscriber> status_;
    };

    // ------------------------------------------------------------------ the reading side of a command topic

    inline constexpr std::size_t kCommandQueueDepth = 64;  // CommandReader: the commands waiting to be taken, at most
    // CommandReader: a command whose stamp is a wall-clock time (after kWallClockNs, 2001) more than this off this
    // PC's clock is refused kTopicAge (Python's controller.MAX_COMMAND_AGE)
    inline constexpr std::chrono::nanoseconds kMaxCommandAge{250000000};
    inline constexpr std::int64_t kWallClockNs = 1000000000LL * 1000000000LL;  // Python's controller.WALL_CLOCK_NS

    // One command as a CommandReader gives it: the payload (the message's CDR bytes), the message it decodes to
    // (moveit_msgs/msg/RobotState, checked as Python's controller.command_of checks it), its stamp, and the sample
    // (its command object in received.command).
    struct Command
    {
        std::vector<std::uint8_t> payload;
        ros2_cdr::RobotState message;
        std::int64_t stamp_ns = 0;
        Received received;
    };

    // The reading side of a command topic (spec 9.10), Python's controller.CommandSubscriber, which is the reference:
    // one sample gets the same case in both. A Subscriber runs every check of 9.10.4 on receipt and keeps the
    // per-publisher state (tokens, chains of counts, refusals). Then, still on receipt, the payload's checks (9.10.4
    // rule 4): a payload that does not decode as moveit_msgs/msg/RobotState, or that Python's command_of refuses (two
    // stamps, a joint without its position, a joint or frame twice, poses without their frame), is refused
    // kTopicPayload, and the reader goes on; a wall-clock stamp more than `max_age` off this PC's clock kTopicAge; a
    // stamp not newer than the last one taken from its publisher (gid, forgotten with its token) kTopicStale. The
    // commands that pass wait in a queue, from which the application takes them in arrival order. take() checks the
    // deadline again right before the effect (9.10.5) and the stamp's age, then gives the hold (Subscriber::hold,
    // 9.10.3): a command that fails is refused (kTopicLate, kTopicAge, kTopicBusy) and the next one looked at; only a
    // command that passes every check holds the reader for its publisher. A command that finds `depth` commands waiting drops the
    // oldest, which is refused kTopicOverrun, and waits itself: a controller acts on the newest target, never on a
    // stale one while newer ones are refused. execute(run) takes the next command and runs it; only an exception of
    // `run`, the application's own code, stops the reader for good (stop()): check() rethrows it, the waiting
    // commands and every later one are refused (kTopicStopped), nothing is queued any more, and status_values() says
    // kStoppedKey with the error. One executor at a time: execute() from two threads runs one command after the
    // other, in arrival order (a second call waits for the first); run() must not call execute() (RosError). Every
    // refusal is counted (refused(), one line per publisher and case, on_refused) and in the publisher's refusals;
    // an exception of the on_refused callback is caught, counted (on_refused_errors()) and said once. Destroying the
    // reader refuses the commands still waiting as kTopicClosed (counted, one line, not given to on_refused); no
    // callback runs after the destructor. status_values() gives the controller's status its values: the clock
    // (clock_values) and the reader's (Subscriber::status_values); publish them from this reader's session.
    // Thread-safe.
    class CommandReader
    {
    public:
        // RosError for a topic that is no command topic, a type other than moveit_msgs/msg/RobotState, a depth of 0.
        CommandReader(zenoh::Session& session, Ros& ros, const NodeName& node, const std::string& topic,
                      const std::string& type_name, std::size_t depth = kCommandQueueDepth,
                      std::chrono::nanoseconds max_age = kMaxCommandAge);
        ~CommandReader();
        CommandReader(const CommandReader&) = delete;
        CommandReader& operator=(const CommandReader&) = delete;

        // The next command whose deadline still holds now, or none (nothing waiting, or stopped). A program that
        // takes with take() runs the command itself: take from one thread only, or use execute().
        std::optional<Command> take();
        // take(), then run(command) when there was one: true then. An exception of run stops the reader (the class's
        // note) and is rethrown.
        bool execute(const std::function<void(const Command&)>& run);
        // Takes no more commands, for good (the class's note); check() then throws a RosError naming `why`.
        void stop(const std::string& why);
        void check() const;  // rethrows what stopped the reader (execute's exception, stop()'s reason)
        std::uint64_t refused() const;  // every command refused, on receipt and when taken
        std::size_t waiting() const;    // the commands queued now
        void on_refused(std::function<void(const std::string&)> callback);  // in Zenoh's or take()'s thread
        std::uint64_t on_refused_errors() const;  // exceptions of the on_refused callback, caught
        // The controller's status values of this reader: zid and clock_ns while it takes commands (none once stopped),
        // then Subscriber::status_values: refused/<gid hex>, command_publishers, refused/unannounced, commands_stopped.
        std::vector<std::pair<std::string, std::string>> status_values() const;
        const std::string& zid() const;
        Subscriber& subscriber() { return *subscriber_; }

    private:
        struct State;
        void stop(const std::string& why, std::exception_ptr error);
        std::shared_ptr<State> state_;
        std::weak_ptr<Ros> ros_;    // its entry in Ros::enter_command_reader (none for a Ros of no session)
        std::uint64_t entered_ = 0;
        std::unique_ptr<Subscriber> subscriber_;
    };

    // A ROS service: a queryable on its exact key (rule 12.9), declared complete (ROS clients ask with target
    // ALL_COMPLETE), its queries handed to `handler` (with the service, for its reply) in Zenoh's thread; the query is
    // dropped when the handler returns. reply() answers one with ROS's attachment (the request's sequence number and
    // client gid, the reply's time) and our reply object after it (rule 5.2.5).
    class Service
    {
    public:
        using Handler = std::function<void(const zenoh::Query&, const Service&)>;
        Service(zenoh::Session& session, Ros& ros, const NodeName& node, const std::string& name,
                const std::string& type_name, Handler handler, const Qos& qos = kParametersQos);
        ~Service();
        Service(const Service&) = delete;
        Service& operator=(const Service&) = delete;
        const std::string& key() const { return entity_.key; }
        // The request's (sequence number, source ns, client gid, the rest after the 33 bytes); RosError without ROS's
        // attachment.
        static Attachment request_of(const zenoh::Query& query);
        void reply(const zenoh::Query& query, std::vector<std::uint8_t>&& payload, const Attachment& request,
                   std::string_view tail = {}) const;

    private:
        Entity entity_;
        std::weak_ptr<Ros> ros_;
        std::uint64_t enrolled_ = 0;
        std::optional<zenoh::Queryable<void>> queryable_;
        std::optional<zenoh::LivelinessToken> token_;
    };

    // A ROS service's reply on `key` with ROS's attachment: the request's sequence number and client gid, the reply's
    // time, then `tail` (Service::reply).
    void reply(const zenoh::Query& query, const std::string& key, std::vector<std::uint8_t>&& payload,
               const Attachment& request, std::string_view tail = {});

    // A ROS client of one service (its SC token, its gid): attachment() is the next request's (its own sequence
    // number and gid, rule 5.1.9; our request object after it). Its queries go to the exact key with target
    // ALL_COMPLETE (ParameterClient, camera.hpp's replies).
    class Client
    {
    public:
        Client(zenoh::Session& session, Ros& ros, const NodeName& node, const std::string& name,
               const std::string& type_name, const Qos& qos = kParametersQos);
        ~Client();
        Client(const Client&) = delete;
        Client& operator=(const Client&) = delete;
        const std::string& key() const { return entity_.key; }
        std::vector<std::uint8_t> attachment(std::string_view tail = {});

    private:
        Entity entity_;
        std::mutex mutex_;
        std::int64_t seq_ = 0;
        std::optional<zenoh::LivelinessToken> token_;
    };

    // The publisher of one of our names `name` (no leading /) of `type` on the session's node: the ROS topic
    // /<name> (topic_of); a name of --ros-clock also goes to /clock (clock_publisher). RosError for a name that is no
    // ROS name or a type without a hash.
    std::unique_ptr<Publisher> topic_publisher(zenoh::Session& session, const std::string& name,
                                               const protocol::MessageType& type, const Qos& qos = kStreamQos,
                                               Addresses addresses = {});
    // ROS's /clock for the --ros-clock name `name` (decision 4 of the spec's questions: the world's clock stays on
    // /<world>/clock and goes to /clock too); null for another name. RosError when its type is not
    // rosgraph_msgs/msg/Clock.
    std::unique_ptr<Publisher> clock_publisher(zenoh::Session& session, const std::string& name,
                                               const protocol::MessageType& type);
    // The publisher on ROS's /tf (/tf_static with is_static, transient local). Its put checks the frames
    // (Ros::check_tf).
    std::unique_ptr<Publisher> tf_publisher(zenoh::Session& session, bool is_static);
}  // namespace xblick::ros

namespace xblick::topics
{
    // ROS names from values (rule 14.4), as Python's topics.ros_part and topics.ros_topic: an integer of 0 or more
    // gives t_ and its lowercase hex digits (16282: t_3f9a); a string that is a valid part stays as it is; in any
    // other string each character other than a letter, a digit or _ becomes _, then t_ goes before it when it is
    // empty or starts with a digit.
    std::string ros_part(std::uint64_t value);
    std::string ros_part(const std::string& value);
    // "/" and the parts, each through ros_part, joined by "/", checked by rules 2.1 and 2.2 (ros::RosError).
    template <typename... Parts>
    std::string ros_topic(const Parts&... parts);
    std::string ros_topic_of(const std::vector<std::string>& parts);  // the parts, each already through ros_part

    namespace detail
    {
        inline std::string part(std::uint64_t v) { return ros_part(v); }
        inline std::string part(int v)
        {
            if (v < 0)
            {
                throw ros::RosError("ros_part: a negative integer " + std::to_string(v));
            }
            return ros_part(static_cast<std::uint64_t>(v));
        }
        inline std::string part(const std::string& v) { return ros_part(v); }
        inline std::string part(const char* v) { return ros_part(std::string(v)); }
    }

    template <typename... Parts>
    std::string ros_topic(const Parts&... parts)
    {
        return ros_topic_of({detail::part(parts)...});
    }
}  // namespace xblick::topics
