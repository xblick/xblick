// xblick-cpp-probe: a C++ subscriber that prints one JSON line per frame (encoding, size, sequence number,
// checksum of the pixels), for checking C++ against Python and as an example of the C++ API.
//
//   xblick-cpp-probe --connect host:7447 --base test/camera/color --transport auto|raw|compressed|compressed_depth|shm|cuda
//                        [--view] [--frames 10] [--timeout 10] [--camera-info] [--camera-info-topic TOPIC]
//                        [--points [--local cuda]] [--max-hz 5] [--cuda-device N] [--check-pattern]
//                        [--queue-depth N] [--local auto|shm|cuda]
//   xblick-cpp-probe --connect host:7447 --declare-topics N [--hold 1]  (the interop tests: topics at run time)
//   xblick-cpp-probe --connect host:7447 --params <namespace>/<name> [--set NAME:=VALUE]
//   xblick-cpp-probe --connect host:7447 --tf-static <camera> [--timeout 10]
//   xblick-cpp-probe --capture FILE --connect host:7447 [--seconds 5]   (the interop tests: what ** sees)
//   xblick-cpp-probe --read-capture FILE                                  (a capture as this side reads it)
//
// --params: a node's parameters (parameters.hpp, ParameterClient): with --set that change first (a line with its
// result and "checked": its node checked node and deadline), then a line per parameter (name, type, value, read_only,
// additional_constraints).
// --points: a point cloud stream (points.hpp); a line per cloud with its fields instead of the encoding.
// A --base with a leading / is a ROS 2 topic (ImageSubscriber, PointCloudSubscriber); --camera-info-topic reads the
// CameraInfo of a ROS form from that topic (SubscriberOptions::camera_info_topic). --cuda-device: the subscriber works
// on that GPU (SubscriberOptions::cuda_device; a ROS publisher's CUDA buffers come there, their counters on stderr at
// the end); --check-pattern: each frame's mismatches against the tests' pattern (frame_id "xb:<seed>").
// --queue-depth: the reader's queue depth (SubscriberOptions::queue_depth: its token states it, its frames come
// oldest first).
// --connect, --listen, --zenoh-mode peer|client: the Zenoh session (SessionOptions); none of them: the PC's router.
#include <chrono>
#include <csignal>
#include <fstream>
#include <map>
#include <mutex>
#include <thread>

#include "xblick/camera.hpp"
#include "xblick/msg.hpp"
#include "xblick/ros.hpp"
#include "xblick/version.hpp"
#include "xblick/parameters.hpp"
#include "xblick/points.hpp"
#include "tools.hpp"

namespace
{
    // The bytes of a received frame or cloud in host memory (a device copy is downloaded; a device view is not read).
    std::string sum_of(const std::uint8_t* host, std::uint64_t device_ptr, const std::shared_ptr<const void>& owner,
                       bool copy, std::uint32_t height, std::uint32_t row, std::uint32_t step)
    {
        using namespace xblick;
        if (device_ptr == 0)
        {
            return std::to_string(tools::checksum(host, height, row, step));
        }
        if (not copy)  // a view's owner is the ring, a copy's its DeviceBuffer
        {
            return "null";
        }
        auto buffer = std::static_pointer_cast<const DeviceBuffer>(owner);
        std::vector<std::uint8_t> bytes(buffer->nbytes());
        buffer->download(bytes.data());
        return std::to_string(tools::checksum(bytes.data(), height, row, row));
    }

    int probe_points(zenoh::Session& session, const xblick::tools::Args& args, xblick::Transport transport,
                     bool copy)
    {
        using namespace xblick;
        CloudSubscriberOptions options;
        options.transport = transport;
        options.local = args.get("local", "shm") == "cuda" ? Transport::Cuda : Transport::Shm;
        options.copy = copy;
        options.max_hz = std::stod(args.get("max-hz", "0"));
        options.queue_depth = std::stoul(args.get("queue-depth", "1"));
        PointCloudSubscriber clouds(session, args.get("base", "test/camera/points"), options);
        const int wanted = std::stoi(args.get("frames", "10"));
        const auto deadline = std::chrono::steady_clock::now() +
                              std::chrono::duration<double>(std::stod(args.get("timeout", "10")));
        int got = 0;
        while (got < wanted and std::chrono::steady_clock::now() < deadline)
        {
            auto cloud = clouds.latest(true, std::chrono::milliseconds(100));
            if (not cloud)
            {
                continue;
            }
            ++got;
            const std::string sum = sum_of(cloud->data(), cloud->device_ptr, cloud->owner, copy, cloud->height,
                                           cloud->row_step, cloud->row_step);
            std::string fields;
            for (const PointField& f : cloud->fields)
            {
                fields += (fields.empty() ? "\"" : ",\"") + f.name + "\"";
            }
            const auto t = clouds.transport();
            std::cout << "{\"seq\":" << cloud->seq.value_or(-1) << ",\"fields\":[" << fields
                      << "],\"point_step\":" << cloud->point_step << ",\"height\":" << cloud->height
                      << ",\"width\":" << cloud->width << ",\"is_dense\":" << (cloud->is_dense ? "true" : "false")
                      << ",\"transport\":\"" << (t ? to_string(*t) : "?") << "\",\"checksum\":" << sum
                      << ",\"source\":\"" << cloud->source << "\",\"frame_id\":\"" << cloud->header.frame_id
                      << "\",\"valid\":" << (cloud->is_valid() ? "true" : "false") << ",\"age_at_send_ns\":"
                      << (cloud->age_at_send_ns() ? std::to_string(*cloud->age_at_send_ns()) : "null") << "}"
                      << std::endl;
        }
        std::cerr << "xblick-cpp-probe: " << got << " clouds, stale " << clouds.stale() << std::endl;
        return got == wanted ? 0 : 2;
    }

    std::string quoted(const std::string& s)
    {
        std::string out = "\"";
        for (const char c : s)
        {
            out += (c == '"' or c == '\\') ? std::string("\\") + c : std::string(1, c);
        }
        return out + "\"";
    }

    // --ros-wire: what ros.hpp makes of each line of stdin (a case, its fields separated by tabs), one line per case
    // ("ERROR" for a RosError), for tests/test_cpp_ros.py's comparison with Python's xblick.ros. No session.
    int ros_wire()
    {
        namespace ros = xblick::ros;
        const auto hex = [](const std::vector<std::uint8_t>& bytes) {
            static const char* digits = "0123456789abcdef";
            std::string out;
            for (const std::uint8_t b : bytes)
            {
                out += digits[b >> 4];
                out += digits[b & 15];
            }
            return out;
        };
        const auto unhex = [](const std::string& h) {
            std::vector<std::uint8_t> out;
            for (std::size_t i = 0; i + 1 < h.size(); i += 2)
            {
                out.push_back(static_cast<std::uint8_t>(std::stoi(h.substr(i, 2), nullptr, 16)));
            }
            return out;
        };
        std::string line;
        while (std::getline(std::cin, line))
        {
            std::vector<std::string> f;
            std::size_t start = 0;
            while (true)
            {
                const std::size_t tab = line.find('\t', start);
                f.push_back(line.substr(start, tab == std::string::npos ? std::string::npos : tab - start));
                if (tab == std::string::npos)
                {
                    break;
                }
                start = tab + 1;
            }
            std::string out;
            try
            {
                const std::string& op = f.at(0);
                if (op == "topic_of")
                {
                    out = ros::topic_of(f.at(1));
                }
                else if (op == "node_name_of")
                {
                    out = ros::node_name_of(f.at(1));
                }
                else if (op == "check_node_name")
                {
                    out = ros::check_node_name(f.at(1));
                }
                else if (op == "split_node")
                {
                    const auto [ns, name] = ros::split_node(f.at(1));
                    out = ns + "\t" + name;
                }
                else if (op == "dds_type")
                {
                    out = ros::dds_type(f.at(1));
                }
                else if (op == "data_key")
                {
                    out = ros::data_key(std::stoi(f.at(1)), f.at(2), f.at(3), ros::hash_of(f.at(3)));
                }
                else if (op == "hashes")
                {
                    for (const auto& [type, hash] : ros::type_hashes())
                    {
                        out += (out.empty() ? "" : ";") + type + "=" + hash;
                    }
                }
                else if (op == "buffer_fields")
                {
                    for (const auto& [type, buffer] : ros::buffer_fields())
                    {
                        out += (out.empty() ? "" : ";") + type + "=" + (buffer ? "1" : "0");
                    }
                }
                else if (op == "attachment")
                {
                    ros::Gid gid{};
                    const std::vector<std::uint8_t> g = unhex(f.at(3));
                    std::copy(g.begin(), g.end(), gid.begin());
                    out = hex(ros::encode_attachment(std::stoll(f.at(1)), std::stoll(f.at(2)), gid));
                }
                else if (op == "decode_attachment")
                {
                    const ros::Attachment a = ros::decode_attachment(unhex(f.at(1)));
                    out = std::to_string(a.seq) + "\t" + std::to_string(a.source_ns) + "\t" +
                          hex(std::vector<std::uint8_t>(a.gid.begin(), a.gid.end()));
                }
                else if (op == "gid")
                {
                    const ros::Gid gid = ros::gid(f.at(1));
                    out = hex(std::vector<std::uint8_t>(gid.begin(), gid.end()));
                }
                else if (op == "token")
                {
                    out = ros::Token::parse(f.at(1)).key();
                }
                else if (op == "node_token")  // domain zid id ns node
                {
                    ros::Token t;
                    t.domain = std::stoi(f.at(1));
                    t.zid = f.at(2);
                    t.node_id = t.entity_id = f.at(3);
                    t.kind = std::string(ros::kNode);
                    t.enclave = "/";
                    t.ns = f.at(4);
                    t.node = ros::check_node_name(f.at(5));
                    out = t.key();
                }
                else if (op == "entity")  // domain zid node_id entity_id kind ns node name type reliability durability
                {                         // history depth: its token key and its data key
                    const ros::Options options{std::stoi(f.at(1)), "unused", false};
                    ros::Ros part(f.at(2), options);
                    const ros::NodeName node{f.at(7), f.at(6), f.at(3)};
                    const ros::Qos qos{.reliability = std::stoi(f.at(10)), .durability = std::stoi(f.at(11)),
                                       .history = std::stoi(f.at(12)), .depth = std::stoi(f.at(13))};
                    const ros::Entity e(part, node, f.at(5), f.at(8), f.at(9), qos, f.at(4));
                    out = e.token_key + "\t" + e.key;
                }
                else if (op == "qos")
                {
                    out = ros::Qos::parse(f.at(1)).key();
                }
                else if (op == "attachment_tail")  // seq source_ns gid tail: the 33 bytes and the tail
                {
                    ros::Gid gid{};
                    const std::vector<std::uint8_t> g = unhex(f.at(3));
                    std::copy(g.begin(), g.end(), gid.begin());
                    out = hex(ros::encode_attachment(std::stoll(f.at(1)), std::stoll(f.at(2)), gid, f.at(4)));
                }
                else if (op == "decode_tail")  // hex: seq, source_ns, gid, tail as the reader keeps it (rule 5.3)
                {
                    const ros::Attachment a = ros::decode_attachment(unhex(f.at(1)));
                    out = std::to_string(a.seq) + "\t" + std::to_string(a.source_ns) + "\t" +
                          hex(std::vector<std::uint8_t>(a.gid.begin(), a.gid.end())) + "\t" +
                          (ros::tail_is_ours(a.tail) ? a.tail : std::string());
                }
                else if (op == "frame_meta")  // tail: seq, publish_ns, source (rule 5.3.4)
                {
                    const xblick::FrameMeta m = xblick::parse_frame_attachment(f.at(1));
                    out = (m.seq ? std::to_string(*m.seq) : std::string("-")) + "\t" +
                          (m.publish_ns ? std::to_string(*m.publish_ns) : std::string("-")) + "\t" + m.source;
                }
                else if (op == "data_pattern")  // domain topic type
                {
                    out = ros::data_pattern(std::stoi(f.at(1)), f.at(2), f.at(3));
                }
                else if (op == "hash_in_key")
                {
                    out = ros::hash_in_key(f.at(1));
                }
                else if (op == "addresses")  // domain topic type gid PC id: K, its four addresses (the rings of
                {                            // that PC) and the private one of gid
                    const std::string k = ros::data_key(std::stoi(f.at(1)), f.at(2), f.at(3), ros::hash_of(f.at(3)));
                    ros::Gid gid{};
                    const std::vector<std::uint8_t> g = unhex(f.at(4));
                    std::copy(g.begin(), g.end(), gid.begin());
                    const std::string& pc = f.at(5);
                    out = k + "\t" + ros::address_key(k, ros::Address::Cpu) + "\t" +
                          ros::address_key(k, ros::Address::Shm, pc) + "\t" +
                          ros::address_key(k, ros::Address::Cuda, pc) + "\t" + ros::private_address(k, gid) + "\t" +
                          (ros::buffered(f.at(3), ros::kStreamQos) ? "1" : "0");
                }
                else if (op == "pc_chunk")
                {
                    out = ros::pc_chunk(f.at(1));
                }
                else if (op == "escape")
                {
                    out = ros::escape_backend_field(f.at(1));
                }
                else if (op == "unescape")
                {
                    out = ros::unescape_backend_field(f.at(1));
                }
                else if (op == "publisher_backends")  // PC id
                {
                    out = ros::publisher_backends(f.at(1));
                }
                else if (op == "backends")  // a token key: its backends, name=meta;...
                {
                    for (const auto& [name, meta] : ros::Token::parse(f.at(1)).backends_map())
                    {
                        out += (out.empty() ? "" : ";") + name + "=" + meta;
                    }
                }
                else if (op == "entity_pc")  // as entity, then PC id: a buffered publisher's token names it
                {
                    ros::Options options;
                    options.domain = std::stoi(f.at(1));
                    ros::Ros part(f.at(2), options);
                    const ros::NodeName node{f.at(7), f.at(6), f.at(3)};
                    const ros::Qos qos{.reliability = std::stoi(f.at(10)), .durability = std::stoi(f.at(11)),
                                       .history = std::stoi(f.at(12)), .depth = std::stoi(f.at(13))};
                    const std::string backends = f.at(5) == ros::kPublisher and ros::buffered(f.at(9), qos)
                                                     ? ros::publisher_backends(f.at(14))
                                                     : f.at(5) == ros::kSubscription and ros::buffered(f.at(9), qos)
                                                           ? std::string(ros::kCpuBackends)
                                                           : std::string();
                    const ros::Entity e(part, node, f.at(5), f.at(8), f.at(9), qos, f.at(4), backends);
                    out = e.token_key + "\t" + e.key + "\t" + hex(std::vector<std::uint8_t>(e.gid.begin(), e.gid.end()));
                }
                else if (op == "qos_defaults")  // the QoS parts of section 13.2, name=part;...
                {
                    for (const auto& [name, q] :
                         std::vector<std::pair<std::string, ros::Qos>>{{"stream", ros::kStreamQos},
                                                                       {"tf", ros::kTfQos},
                                                                       {"tf_static", ros::kTfStaticQos},
                                                                       {"tf_static_read", ros::kTfStaticReadQos},
                                                                       {"rays", ros::kRaysQos},
                                                                       {"parameters", ros::kParametersQos},
                                                                       {"blocking", ros::kStreamQos.blocking()}})
                    {
                        out += (out.empty() ? "" : ";") + name + "=" + q.key();
                    }
                }
                else if (op == "own_key")  // domain rest
                {
                    out = ros::own_key(std::stoi(f.at(1)), f.at(2));
                }
                else if (op == "ros_part")  // an integer (i:<n>) or a string
                {
                    const std::string& v = f.at(1);
                    out = v.rfind("i:", 0) == 0 ? xblick::topics::ros_part(static_cast<std::uint64_t>(std::stoull(v.substr(2))))
                                                : xblick::topics::ros_part(v);
                }
                else if (op == "ros_topic")  // parts, each i:<n> or a string
                {
                    std::vector<std::string> parts;
                    for (std::size_t i = 1; i < f.size(); ++i)
                    {
                        parts.push_back(f[i].rfind("i:", 0) == 0
                                            ? xblick::topics::ros_part(static_cast<std::uint64_t>(std::stoull(f[i].substr(2))))
                                            : xblick::topics::ros_part(f[i]));
                    }
                    out = xblick::topics::ros_topic_of(parts);
                }
                else if (op == "commanding")
                {
                    out = ros::commanding(f.at(1)) ? "1" : "0";
                }
                else if (op == "refuses_without_tail")
                {
                    out = ros::refuses_without_tail(f.at(1)) ? "1" : "0";
                }
                else if (op == "domain")  // the option's value, or empty: ROS_DOMAIN_ID
                {
                    out = std::to_string(ros::domain_from(
                        f.at(1).empty() ? std::nullopt : std::optional<std::int64_t>(std::stoll(f.at(1)))));
                }
                else
                {
                    throw std::invalid_argument("--ros-wire: no case " + op);
                }
            }
            catch (const ros::RosError&)
            {
                out = "ERROR";
            }
            std::cout << out << "\n";
        }
        std::cout << std::flush;
        return 0;
    }

    // --tf-static CAMERA: ROS's /tf_static (every transform there, CAMERA checked as a name), one line per transform
    // once they came, within --timeout
    int probe_tf_static(zenoh::Session& session, const xblick::tools::Args& args)
    {
        using namespace xblick;
        const auto timeout = std::chrono::duration<double>(std::stod(args.get("timeout", "10")));
        StaticTransformSubscriber fixed(session, args.get("tf-static", ""),
                                        std::chrono::duration_cast<std::chrono::milliseconds>(timeout));
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline and fixed.received() == 0)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        const auto got = fixed.latest();
        for (const TransformStamped& t : got ? got->transforms : std::vector<TransformStamped>{})
        {
            std::cout << "{\"parent\":" << ::quoted(t.header.frame_id) << ",\"child\":" << ::quoted(t.child_frame_id)
                      << ",\"x\":" << t.transform.translation.x << "}" << std::endl;
        }
        return got ? 0 : 2;
    }

    int probe_parameters(zenoh::Session& session, const xblick::tools::Args& args)
    {
        using namespace xblick;
        ParameterClient client(session, args.get("params", ""));
        if (args.flag("set"))
        {
            const std::string assignment = args.get("set", "");
            const auto sep = assignment.find(":=");
            const std::string name = assignment.substr(0, sep);
            const auto types = client.types({name});
            const auto result = client.set({Parameter{name, parameter_from_text(types.types.at(0),
                                                                                assignment.substr(sep + 2))}});
            std::cout << "{\"set\":" << ::quoted(name) << ",\"successful\":"
                      << (result.results.at(0).successful ? "true" : "false")
                      << ",\"reason\":" << ::quoted(result.results.at(0).reason)
                      << ",\"checked\":" << (client.last_checked() ? "true" : "false") << "}" << std::endl;
        }
        const auto names = client.list().names;
        const auto descriptors = client.describe(names).descriptors;
        const auto values = client.get(names).values;
        for (std::size_t i = 0; i < names.size(); ++i)
        {
            const ParameterDescriptor& d = descriptors[i];
            std::cout << "{\"name\":" << ::quoted(names[i]) << ",\"type\":" << int(d.type)
                      << ",\"value\":" << ::quoted(parameter_text(values[i]))
                      << ",\"read_only\":" << (d.read_only ? "true" : "false")
                      << ",\"constraints\":" << ::quoted(d.additional_constraints) << "}" << std::endl;
        }
        return 0;
    }

    // ---------------------------------------------------------------- the C++ half of the interop tests (spec 16.4)

    std::string hex_of(const std::vector<std::uint8_t>& bytes)
    {
        static const char* digits = "0123456789abcdef";
        std::string out;
        for (const std::uint8_t b : bytes)
        {
            out += digits[b >> 4];
            out += digits[b & 15];
        }
        return out;
    }

    std::vector<std::uint8_t> bytes_of(const std::string& h)
    {
        std::vector<std::uint8_t> out;
        for (std::size_t i = 0; i + 1 < h.size(); i += 2)
        {
            out.push_back(static_cast<std::uint8_t>(std::stoi(h.substr(i, 2), nullptr, 16)));
        }
        return out;
    }

    // --capture FILE [--seconds N]: what a plain Zenoh subscriber on ** and liveliness subscribers on ** and @ros2_lv/** see (spec
    // 16.4), one JSON line each in FILE: {"kind":"sample","key":...,"payload":"<hex>","attachment":"<hex>"|null},
    // {"kind":"token","key":...} and {"kind":"token_gone","key":...}. This session declares no program and no node of
    // its own: its tokens are none of the captured ones. The other side's half reads the file.
    int capture(const xblick::tools::Args& args)
    {
        const std::string path = args.get("capture", "");
        std::ofstream file(path);
        if (not file)
        {
            throw std::invalid_argument("--capture " + path + ": cannot be written");
        }
        zenoh::Config config = zenoh::Config::create_default();
        config.insert_json5("mode", "\"" + args.get("zenoh-mode", "peer") + "\"");
        config.insert_json5("scouting/multicast/enabled", "false");
        std::string connect;
        for (const std::string& c : args.list("connect"))
        {
            connect += (connect.empty() ? "\"" : ",\"") + xblick::endpoint(c) + "\"";
        }
        config.insert_json5("connect/endpoints", "[" + connect + "]");
        if (args.get("zenoh-mode", "peer") == "peer")
        {
            config.insert_json5("listen/endpoints", "[\"tcp/127.0.0.1:0\"]");
        }
        zenoh::Session session = zenoh::Session::open(std::move(config));
        std::mutex mutex;
        const auto line = [&](const std::string& text) {
            std::lock_guard lock(mutex);
            file << text << "\n";
            file.flush();
        };
        auto samples = session.declare_subscriber(
            zenoh::KeyExpr("**"),
            [&](const zenoh::Sample& s) {
                const auto a = s.get_attachment();
                line("{\"kind\":\"sample\",\"key\":" + ::quoted(std::string(s.get_keyexpr().as_string_view())) +
                     ",\"payload\":\"" + hex_of(s.get_payload().as_vector()) + "\",\"attachment\":" +
                     (a ? "\"" + hex_of(a->get().as_vector()) + "\"" : std::string("null")) + "}");
            },
            zenoh::closures::none);
        const auto on_token = [&](const zenoh::Sample& s) {
            line(std::string("{\"kind\":\"") + (s.get_kind() == Z_SAMPLE_KIND_PUT ? "token" : "token_gone") +
                 "\",\"key\":" + ::quoted(std::string(s.get_keyexpr().as_string_view())) + "}");
        };
        // ** matches no chunk that starts with '@', so ROS's tokens need a subscriber of their own; the two patterns
        // match no key together, so no token is captured twice
        const auto liveliness = [&](const char* pattern) {
            zenoh::Session::LivelinessSubscriberOptions options;
            options.history = true;
            return session.liveliness_declare_subscriber(zenoh::KeyExpr(pattern), on_token, zenoh::closures::none,
                                                         std::move(options));
        };
        auto tokens = liveliness("**");
        auto ros_tokens = liveliness("@ros2_lv/**");
        std::cout << "ready" << std::endl;
        const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(std::stod(args.get("seconds", "5")));
        while (std::chrono::steady_clock::now() < end)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        return 0;
    }

    // A value of a captured line: "key", "payload", "attachment", "kind" (strings or null; the capture's own format).
    std::optional<std::string> field_of(const std::string& line, const std::string& name)
    {
        const std::string tag = "\"" + name + "\":";
        const std::size_t at = line.find(tag);
        if (at == std::string::npos)
        {
            return std::nullopt;
        }
        std::size_t i = at + tag.size();
        if (line.compare(i, 4, "null") == 0)
        {
            return std::nullopt;
        }
        std::string out;
        for (++i; i < line.size() and line[i] != '"'; ++i)
        {
            if (line[i] == '\\' and i + 1 < line.size())
            {
                ++i;
            }
            out += line[i];
        }
        return out;
    }

    // --read-capture FILE: each line of a capture (of either language) as this side reads it, one JSON line each:
    // a sample's key, its type (from the DDS type in the key), the hash in the key against ours, ROS's attachment
    // (seq, source_ns, gid) and our part (rules 5.3.1 to 5.3.5: dropped, or the object this side keeps), and a summary
    // of the message (sizes, encoding, a ring note's place, the checksum of an image's bytes); a token's parts.
    int read_capture(const xblick::tools::Args& args)
    {
        namespace ros = xblick::ros;
        using namespace xblick;
        std::ifstream file(args.get("read-capture", ""));
        if (not file)
        {
            throw std::invalid_argument("--read-capture: cannot be read");
        }
        std::string text;
        while (std::getline(file, text))
        {
            const std::string kind = field_of(text, "kind").value_or("");
            const std::string key = field_of(text, "key").value_or("");
            if (kind == "token" or kind == "token_gone")
            {
                std::string out = "{\"kind\":" + ::quoted(kind) + ",\"key\":" + ::quoted(key);
                try
                {
                    const ros::Token t = ros::Token::parse(key);
                    out += ",\"entity\":" + ::quoted(t.kind) + ",\"node\":" + ::quoted(t.fully_qualified_node()) +
                           ",\"topic\":" + ::quoted(t.topic.value_or("")) + ",\"type\":" + ::quoted(t.type_name.value_or("")) +
                           ",\"qos\":" + ::quoted(t.qos ? t.qos->key() : "") + ",\"backends\":" +
                           ::quoted(t.backends.value_or("")) + ",\"xblick_pc\":" + ::quoted(ros::xblick_pc_of(t)) +
                           ",\"gid\":\"" + [&] {
                               const ros::Gid g = ros::gid(key);
                               return hex_of(std::vector<std::uint8_t>(g.begin(), g.end()));
                           }() + "\"";
                }
                catch (const ros::RosError&)
                {
                    out += ",\"entity\":null";  // one of our own keys, or another program's
                }
                std::cout << out << "}\n";
                continue;
            }
            if (kind != "sample")
            {
                continue;
            }
            std::string out = "{\"kind\":\"sample\",\"key\":" + ::quoted(key);
            const std::string hash = ros::hash_in_key(key);
            std::string type;
            {
                // the DDS type: the chunk with "::"
                std::size_t start = 0;
                while (start < key.size())
                {
                    std::size_t end = key.find('/', start);
                    end = end == std::string::npos ? key.size() : end;
                    const std::string chunk = key.substr(start, end - start);
                    if (chunk.find("::") != std::string::npos)
                    {
                        try
                        {
                            type = ros::type_of_dds(chunk);
                        }
                        catch (const ros::RosError&)
                        {
                        }
                        break;
                    }
                    start = end + 1;
                }
            }
            out += ",\"type\":" + ::quoted(type) + ",\"hash\":" + ::quoted(hash);
            if (not type.empty() and ros::type_hashes().contains(type))
            {
                out += std::string(",\"hash_equal\":") + (ros::hash_of(type) == hash ? "true" : "false");
            }
            const std::optional<std::string> a = field_of(text, "attachment");
            if (not a)
            {
                out += ",\"attachment\":\"dropped: none\"";  // rule 5.3.1
            }
            else
            {
                try
                {
                    const ros::Attachment att = ros::decode_attachment(bytes_of(*a));
                    const bool ours = ros::tail_is_ours(att.tail);
                    out += ",\"seq\":" + std::to_string(att.seq) + ",\"source_ns\":" + std::to_string(att.source_ns) +
                           ",\"gid\":\"" + hex_of(std::vector<std::uint8_t>(att.gid.begin(), att.gid.end())) +
                           "\",\"tail_bytes\":" + std::to_string(att.tail.size()) + ",\"tail\":" +
                           (ours ? ::quoted(att.tail) : std::string("null"));
                    if (ours)
                    {
                        const FrameMeta m = parse_frame_attachment(att.tail);
                        out += ",\"frame_seq\":" + (m.seq ? std::to_string(*m.seq) : std::string("null")) +
                               ",\"publish_ns\":" + (m.publish_ns ? std::to_string(*m.publish_ns) : std::string("null")) +
                               ",\"source\":" + ::quoted(m.source);
                    }
                }
                catch (const ros::RosError& e)
                {
                    out += ",\"attachment\":" + ::quoted(std::string("dropped: ") + e.what());  // rule 5.3.2
                }
            }
            const std::vector<std::uint8_t> payload = bytes_of(field_of(text, "payload").value_or(""));
            // a ring address: K/_buf_xblick_shm/<PC id> or K/_buf_xblick_cuda/<PC id> (rule 6.6)
            const auto ring = [&key](std::string_view group) {
                const std::size_t last = key.rfind('/');
                return last != std::string::npos and std::string_view(key).substr(0, last).ends_with(
                                                         "/" + std::string(group));
            };
            const bool shm = ring(protocol::kBufShm);
            const bool cuda = ring(protocol::kBufCuda);
            try
            {
                if (type == "sensor_msgs/msg/Image" and shm)
                {
                    const ShmImage d = ShmImage::deserialize(payload);
                    out += ",\"note\":\"shm\",\"host\":" + ::quoted(d.host) + ",\"segment\":" + ::quoted(d.segment) +
                           ",\"slot\":" + std::to_string(d.slot) + ",\"ring_seq\":" + std::to_string(d.seq) +
                           ",\"width\":" + std::to_string(d.width) + ",\"height\":" + std::to_string(d.height);
                }
                else if (type == "sensor_msgs/msg/Image" and cuda)
                {
                    const CudaImage d = CudaImage::deserialize(payload);
                    out += ",\"note\":\"cuda\",\"host\":" + ::quoted(d.host) + ",\"endpoint\":" + ::quoted(d.endpoint) +
                           ",\"device_uuid\":" + ::quoted(d.device_uuid) + ",\"slot\":" + std::to_string(d.slot) +
                           ",\"width\":" + std::to_string(d.width) + ",\"height\":" + std::to_string(d.height);
                }
                else if (type == "sensor_msgs/msg/PointCloud2" and (shm or cuda))
                {
                    const ShmPointCloud2 d = ShmPointCloud2::deserialize(payload);
                    out += std::string(",\"note\":\"") + (shm ? "shm" : "cuda") + "\",\"host\":" + ::quoted(d.host) +
                           ",\"width\":" + std::to_string(d.width) + ",\"height\":" + std::to_string(d.height);
                }
                else if (type == "sensor_msgs/msg/Image")
                {
                    const Image m = Image::deserialize(payload);
                    const std::uint32_t row = m.width * static_cast<std::uint32_t>(encoding_info(m.encoding).pixel_bytes());
                    out += ",\"width\":" + std::to_string(m.width) + ",\"height\":" + std::to_string(m.height) +
                           ",\"encoding\":" + ::quoted(m.encoding) + ",\"frame_id\":" + ::quoted(m.header.frame_id) +
                           ",\"checksum\":" + std::to_string(tools::checksum(m.data.data(), m.height, row, m.step));
                }
                else if (type == "sensor_msgs/msg/CompressedImage")
                {
                    const CompressedImage m = CompressedImage::deserialize(payload);
                    out += ",\"format\":" + ::quoted(m.format) + ",\"bytes\":" + std::to_string(m.data.size());
                }
                else if (type == "sensor_msgs/msg/CameraInfo")
                {
                    const CameraInfo m = CameraInfo::deserialize(payload);
                    out += ",\"width\":" + std::to_string(m.width) + ",\"height\":" + std::to_string(m.height) +
                           ",\"frame_id\":" + ::quoted(m.header.frame_id);
                }
                else if (type == "sensor_msgs/msg/PointCloud2")
                {
                    const PointCloud2 m = PointCloud2::deserialize(payload);
                    out += ",\"width\":" + std::to_string(m.width) + ",\"height\":" + std::to_string(m.height) +
                           ",\"point_step\":" + std::to_string(m.point_step);
                }
                else if (type == "tf2_msgs/msg/TFMessage")
                {
                    out += ",\"transforms\":" + std::to_string(TFMessage::deserialize(payload).transforms.size());
                }
            }
            catch (const std::exception& e)
            {
                out += ",\"decode_error\":" + ::quoted(e.what());
            }
            std::cout << out << "}\n";
        }
        std::cout << std::flush;
        return 0;
    }
}  // namespace

namespace
{
    // --declare-topics N [--hold S]: N publishers of sensor_msgs/msg/Image on /track/t_<i in hex>/mask (topics'
    // ros_topic, spec 14.4), declared one after the other, "declared" on stdout, held S s, removed, "removed" on
    // stdout, then S s more before the session closes (interop case 11, C++ to Python: the other side's graph shows
    // each one and then none).
    int declare_topics(zenoh::Session& session, const xblick::tools::Args& args)
    {
        namespace ros = xblick::ros;
        const int n = std::stoi(args.get("declare-topics", "100"));
        const auto hold = std::chrono::duration<double>(std::stod(args.get("hold", "1")));
        if (n < 1)
        {
            throw std::invalid_argument("--declare-topics " + std::to_string(n) + ": at least 1");
        }
        const std::shared_ptr<ros::Ros> part = ros::of(session);
        std::vector<std::unique_ptr<ros::Publisher>> publishers;
        for (int i = 0; i < n; ++i)
        {
            publishers.push_back(std::make_unique<ros::Publisher>(
                session, *part, part->node(), xblick::topics::ros_topic("track", i, "mask"), "sensor_msgs/msg/Image"));
        }
        std::cout << "declared" << std::endl;
        std::this_thread::sleep_for(hold);
        publishers.clear();
        std::cout << "removed" << std::endl;
        std::this_thread::sleep_for(hold);
        return 0;
    }
}  // namespace

namespace
{
    // --command-read TOPIC [--seconds S] [--max-ahead-ms MS] [--fail-at N]: a C++ command reader
    // (ros::CommandReader) of moveit_msgs/msg/RobotState on TOPIC (spec 9.10) that takes its commands every 20 ms and
    // publishes its status values (the clock, its refusals; CommandReader::status_values) in the status of
    // status_topic_of(TOPIC) every 20 ms, as a controller does; "ready" on stdout, then one JSON line per command
    // taken ({"taken":<count>,"stamp_ns":...,"late":<case or null right before the effect>}) or refused
    // ({"refused":<reason>}), for S s (interop: Python sends, C++ reads). --fail-at N: the application fails at the
    // N-th command taken (an exception in CommandReader::execute), which stops the reader ({"stopped":<error>}).
    // --take-every-ms MS: takes its commands every MS ms instead (a slow controller; the status stays at 20 ms).
    int command_read(zenoh::Session& session, const xblick::tools::Args& args)
    {
        namespace ros = xblick::ros;
        using namespace xblick;
        const std::string topic = args.get("command-read", "");
        const auto seconds = std::chrono::duration<double>(std::stod(args.get("seconds", "10")));
        const int fail_at = std::stoi(args.get("fail-at", "0"));
        const auto take_every = std::chrono::milliseconds(std::stoll(args.get("take-every-ms", "20")));
        auto next_take = std::chrono::steady_clock::now();
        const std::shared_ptr<ros::Ros> part = ros::of(session);
        std::mutex out;
        ros::CommandReader reader(session, *part, part->node(), topic, "moveit_msgs/msg/RobotState");
        if (args.flag("max-ahead-ms"))
        {
            reader.subscriber().max_ahead_ns(std::stoll(args.get("max-ahead-ms", "1000")) * 1000000LL);
        }
        reader.on_refused([&](const std::string& reason) {
            std::lock_guard lock(out);
            std::cout << "{\"refused\":" << ::quoted(reason) << "}" << std::endl;
        });
        ros::Publisher status(session, *part, part->node(), ros::status_topic_of(topic),
                              "diagnostic_msgs/msg/DiagnosticArray");
        const std::string zid = session.get_zid().to_string();
        {
            std::lock_guard lock(out);
            std::cout << "ready " << zid << std::endl;
        }
        int taken = 0;
        const auto run = [&](const ros::Command& c) {
            const RobotState& m = c.message;  // decoded and checked by the reader
            const auto late = ros::command_late(c.received);
            if (++taken == fail_at)
            {
                throw std::runtime_error("the application failed at command " + std::to_string(taken));
            }
            std::lock_guard lock(out);
            std::cout << "{\"taken\":" << *c.received.command->count << ",\"stamp_ns\":"
                      << m.joint_state.header.stamp.to_ns() << ",\"late\":"
                      << (late ? ::quoted(late->schema) : std::string("null")) << "}" << std::endl;
        };
        const auto end = std::chrono::steady_clock::now() + seconds;
        while (std::chrono::steady_clock::now() < end)
        {
            try
            {
                while (std::chrono::steady_clock::now() >= next_take and reader.execute(run))
                {
                }
                if (std::chrono::steady_clock::now() >= next_take)
                {
                    next_take = std::chrono::steady_clock::now() + take_every;
                }
            }
            catch (const std::exception& e)
            {
                std::lock_guard lock(out);
                std::cout << "{\"stopped\":" << ::quoted(e.what()) << "}" << std::endl;
            }
            DiagnosticArray a;
            DiagnosticStatus st;
            st.name = "status";
            for (const auto& [k, v] : reader.status_values())
            {
                st.values.push_back(KeyValue{k, v});
            }
            a.status.push_back(st);
            status.put(a.serialize());
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        std::lock_guard lock(out);
        std::cout << "{\"end\":true,\"refused_count\":" << reader.refused() << "}" << std::endl;
        return 0;
    }

    // --command-send TOPIC [--count N] [--node ZID] [--lead-ms MS] [--timeout S]: a C++ command sender
    // (ros::CommandSender) of moveit_msgs/msg/RobotState on TOPIC; waits up to S s until a command can go out and the
    // reader knows the sender (CommandSender::ready; else it sends anyway: those commands are not sent and counted, or
    // refused by the reader), sends N commands of one joint "j" (stamps now, 10 ms apart), waits --linger-ms MS
    // (default 0), then one JSON line {"ready":..,"known_by_reader":<true, false or null, when ready() returned>,
    // "sent":..,"unsent":..,"count":..,"last_unsent":..,"readers":[..],"start":..,"ignored_statuses":..,
    // "refused_by_reader":..}
    // (interop: C++ sends, Python reads).
    int command_send(zenoh::Session& session, const xblick::tools::Args& args)
    {
        namespace ros = xblick::ros;
        using namespace xblick;
        const std::string topic = args.get("command-send", "");
        const std::shared_ptr<ros::Ros> part = ros::of(session);
        std::optional<std::string> node;
        if (args.flag("node"))
        {
            node = args.get("node", "");
        }
        ros::CommandSender sender(session, *part, part->node(), topic, "moveit_msgs/msg/RobotState",
                                  std::chrono::milliseconds(std::stoll(args.get("lead-ms", "250"))), node);
        const bool ready = sender.ready(std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(std::stod(args.get("timeout", "5")))));
        const std::optional<bool> known = sender.known_by_reader();
        const int n = std::stoi(args.get("count", "3"));
        for (int i = 0; i < n; ++i)
        {
            RobotState m;
            const std::int64_t now = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                         std::chrono::system_clock::now().time_since_epoch())
                                         .count();
            m.joint_state.header.stamp = Time::from_ns(now);
            m.multi_dof_joint_state.header.stamp = m.joint_state.header.stamp;
            m.joint_state.name = {"j"};
            m.joint_state.position = {0.1 * i};
            sender.put(m.serialize());
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        std::string readers;
        for (const std::string& r : sender.readers())
        {
            readers += (readers.empty() ? "" : ",") + ::quoted(r);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(std::stoll(args.get("linger-ms", "0"))));
        std::cout << "{\"ready\":" << (ready ? "true" : "false") << ",\"known_by_reader\":"
                  << (known ? (*known ? "true" : "false") : "null") << ",\"sent\":" << sender.sent() << ",\"unsent\":" << sender.unsent() << ",\"count\":"
                  << sender.count() << ",\"last_unsent\":" << ::quoted(sender.last_unsent()) << ",\"readers\":["
                  << readers << "],\"start\":" << ::quoted(sender.start()) << ",\"ignored_statuses\":"
                  << sender.ignored_statuses() << ",\"refused_by_reader\":" << ::quoted(sender.refused_by_reader())
                  << "}" << std::endl;
        std::this_thread::sleep_for(std::chrono::milliseconds(300));  // the last command on its way out
        return 0;
    }
}  // namespace

int main(int argc, char** argv)
{
    using namespace xblick;
    // Ctrl-C and kill -INT end the probe also as a background job of a script, which a non-interactive shell starts
    // with SIGINT ignored: the default action, as in the foreground (the probe has no cleanup of its own)
    std::signal(SIGINT, SIG_DFL);
    tools::Args args(argc, argv);
    try
    {
        if (args.flag("capture"))
        {
            return capture(args);
        }
        if (args.flag("read-capture"))
        {
            return read_capture(args);
        }
        if (args.flag("ros-wire"))
        {
            return ros_wire();
        }
        zenoh::Session session = open_session({.connect = args.list("connect"), .listen = args.list("listen"),
                                                   .mode = args.get("zenoh-mode", "peer"), .program = "xblick-cpp-probe",
                                                   .version = XBLICK_VERSION,
                                                   .ros = tools::ros_options(args, "xblick-cpp-probe")});
        const std::string name = args.get("transport", "auto");
        const std::map<std::string, Transport> transports = {{"auto", Transport::Auto}, {"raw", Transport::Raw},
                                                             {"compressed", Transport::Compressed},
                                                             {"shm", Transport::Shm}, {"cuda", Transport::Cuda},
                                                             {"compressed_depth", Transport::CompressedDepth}};
        if (not transports.count(name))
        {
            throw std::invalid_argument("--transport " + name);
        }
        if (args.flag("points"))
        {
            return probe_points(session, args, transports.at(name), not args.flag("view"));
        }
        if (args.flag("params"))
        {
            return probe_parameters(session, args);
        }
        if (args.flag("tf-static"))
        {
            return probe_tf_static(session, args);
        }
        if (args.flag("declare-topics"))
        {
            return declare_topics(session, args);
        }
        if (args.flag("command-read"))
        {
            return command_read(session, args);
        }
        if (args.flag("command-send"))
        {
            return command_send(session, args);
        }
        SubscriberOptions options;
        options.transport = transports.at(name);
        // --local: what auto takes on the publisher's PC (SubscriberOptions::local; spec 7.3 rule 4)
        const std::string local = args.get("local", "auto");
        if (local != "auto" and local != "shm" and local != "cuda")
        {
            throw std::invalid_argument("--local " + local + ": auto, shm or cuda");
        }
        options.local = transports.at(local);
        options.copy = not args.flag("view");
        options.camera_info = args.flag("camera-info");
        options.camera_info_topic = args.get("camera-info-topic", "");
        options.max_hz = std::stod(args.get("max-hz", "0"));
        options.queue_depth = std::stoul(args.get("queue-depth", "1"));
        if (args.flag("cuda-device"))
        {
            options.cuda_device = std::stoi(args.get("cuda-device", "0"));
        }
        const bool check_pattern = args.flag("check-pattern");
        ImageSubscriber images(session, args.get("base", "test/camera/color"), options);
        const int frames = std::stoi(args.get("frames", "10"));
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(std::stod(args.get("timeout", "10")));
        int got = 0;
        while (got < frames and std::chrono::steady_clock::now() < deadline)
        {
            auto frame = images.latest(true, std::chrono::milliseconds(100));
            if (not frame)
            {
                continue;
            }
            ++got;
            const std::uint32_t row = frame->width * static_cast<std::uint32_t>(encoding_info(frame->encoding).pixel_bytes());
            const std::string sum = sum_of(frame->data(), frame->device_ptr, frame->owner, options.copy,
                                           frame->height, row, frame->step);
            std::string info = "null";
            if (options.camera_info or not options.camera_info_topic.empty())
            {
                if (auto ci = images.camera_info())
                {
                    info = "{\"width\":" + std::to_string(ci->width) + ",\"fx\":" + std::to_string(ci->k[0]) +
                           ",\"model\":" + ::quoted(ci->distortion_model) + "}";
                }
            }
            std::string pattern = "null";
            if (check_pattern)  // byte i = (i * 13 + seed) & 0xFF, seed in frame_id "xb:<seed>" (the tests' pattern)
            {
                const std::string& id = frame->header.frame_id;
                const std::uint32_t seed = id.rfind("xb:", 0) == 0 ? std::stoul(id.substr(3)) : 0;
                std::vector<std::uint8_t> bytes;
                const std::uint8_t* p = frame->data();
                const std::size_t n = static_cast<std::size_t>(row) * frame->height;
                if (frame->device_ptr != 0)
                {
                    auto buffer = std::static_pointer_cast<const DeviceBuffer>(frame->owner);
                    bytes.resize(buffer->nbytes());
                    buffer->download(bytes.data());
                    p = bytes.data();
                }
                std::uint64_t bad = 0;
                for (std::size_t i = 0; i < n; ++i)
                {
                    bad += p[i] != static_cast<std::uint8_t>((i * 13u + seed) & 0xFFu);
                }
                pattern = std::to_string(bad);
            }
            const auto t = images.transport();
            std::cout << "{\"seq\":" << frame->seq.value_or(-1) << ",\"encoding\":\"" << frame->encoding
                      << "\",\"frame_id\":" << ::quoted(frame->header.frame_id) << ",\"device\":" << frame->device
                      << ",\"mismatches\":" << pattern
                      << ",\"height\":" << frame->height << ",\"width\":" << frame->width
                      << ",\"transport\":\"" << (t ? to_string(*t) : "?") << "\",\"checksum\":" << sum
                      << ",\"source\":\"" << frame->source << "\",\"stamp_ns\":" << frame->stamp_ns()
                      << ",\"age_at_send_ns\":"
                      << (frame->age_at_send_ns() ? std::to_string(*frame->age_at_send_ns()) : "null")
                      << ",\"valid\":" << (frame->is_valid() ? "true" : "false") << ",\"camera_info\":" << info
                      << ",\"reason\":" << ::quoted(images.transport_reason()) << "}"
                      << std::endl;
        }
        if (const auto gpu = images.ros_gpu_stats())
        {
            std::cerr << "xblick-cpp-probe: ros gpu {\"copied\":" << gpu->copied << ",\"stale\":" << gpu->stale
                      << ",\"refused\":" << gpu->refused << ",\"blocks\":" << gpu->blocks
                      << ",\"registered\":" << (gpu->registered ? "true" : "false") << "}" << std::endl;
        }
        std::cerr << "xblick-cpp-probe: " << got << " frames, stale " << images.stale() << ", skipped for max-hz "
                  << images.skipped_max_hz() << std::endl;
        return got == frames ? 0 : 2;
    }
    catch (const std::exception& e)
    {
        std::cerr << "xblick-cpp-probe: " << e.what() << std::endl;
        return 1;
    }
}
