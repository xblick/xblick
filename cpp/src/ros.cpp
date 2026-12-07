// ROS 2 on rmw_zenoh in C++ (ros.hpp); Python's xblick.ros is the reference.
#include "xblick/ros.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <charconv>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <regex>
#include <shared_mutex>
#include <sstream>

#include "xblick/camera.hpp"
#include "xblick/msg.hpp"
#include "xblick/ring.hpp"
#include "json.hpp"

namespace xblick::ros
{
    namespace
    {
        const std::regex kTokenName("^[A-Za-z_][A-Za-z0-9_]*$");
        const std::regex kTypeName("^([A-Za-z_][A-Za-z0-9_]*)/(msg|srv)/([A-Za-z_][A-Za-z0-9_]*)$");
        const std::regex kDdsName("^([A-Za-z0-9_]+)::(msg|srv)::dds_::([A-Za-z0-9_]+)_$");

        std::string repr(const std::string& s)  // as Python's repr of a plain string, for the same messages
        {
            return "'" + s + "'";
        }

        std::vector<std::string> split(const std::string& text, char separator)
        {
            std::vector<std::string> out;
            std::size_t start = 0;
            while (true)
            {
                const std::size_t end = text.find(separator, start);
                out.push_back(text.substr(start, end == std::string::npos ? std::string::npos : end - start));
                if (end == std::string::npos)
                {
                    return out;
                }
                start = end + 1;
            }
        }

        std::optional<std::int64_t> integer(const std::string& text)
        {
            std::int64_t v = 0;
            const char* begin = text.data();
            if (not text.empty() and text[0] == '+')
            {
                ++begin;
            }
            const auto [end, error] = std::from_chars(begin, text.data() + text.size(), v);
            if (text.empty() or error != std::errc() or end != text.data() + text.size())
            {
                return std::nullopt;
            }
            return v;
        }

        std::string trimmed(std::string s)
        {
            const auto space = [](unsigned char c) { return std::isspace(c) != 0; };
            s.erase(s.begin(), std::find_if_not(s.begin(), s.end(), space));
            s.erase(std::find_if_not(s.rbegin(), s.rend(), space).base(), s.end());
            return s;
        }

        std::int64_t now_ns()
        {
            return std::chrono::duration_cast<std::chrono::nanoseconds>(
                       std::chrono::system_clock::now().time_since_epoch())
                .count();
        }

        void say(const std::string& line)
        {
            std::fprintf(stderr, "xblick: %s\n", line.c_str());
            std::fflush(stderr);
        }
    }  // namespace

    // -------------------------------------------------------------------------------------- names and keys

    std::string check_ros_name(const std::string& name, const std::string& what)
    {
        if (name.empty() or name[0] != '/' or name == "/")
        {
            throw RosError(what + " " + repr(name) + " is no fully qualified ROS name (/a/b)");
        }
        if (name.size() > kMaxTopicLength)
        {
            throw RosError(what + " " + repr(name.substr(0, 40) + "...") + " has " + std::to_string(name.size()) +
                           " characters, more than ROS's " + std::to_string(kMaxTopicLength));
        }
        for (const std::string& token : split(name.substr(1), '/'))
        {
            if (not std::regex_match(token, kTokenName))
            {
                throw RosError(what + " " + repr(name) + " is no ROS name: " + repr(token) +
                               " is not letters, digits and _ (not starting with a digit), as ROS requires of each "
                               "part");
            }
        }
        return name;
    }

    std::string topic_of(const std::string& key)
    {
        std::string k = key;
        k.erase(0, k.find_first_not_of('/'));
        k.erase(k.find_last_not_of('/') + 1);
        return check_ros_name("/" + k, "the ROS topic of key");
    }

    std::string check_node_name(const std::string& name)
    {
        if (not std::regex_match(name, kTokenName))
        {
            throw RosError("ROS node name " + repr(name) + ": letters, digits and _, not starting with a digit");
        }
        return name;
    }

    std::string node_name_of(const std::string& program)
    {
        std::string name;
        for (const char c : program)
        {
            const auto u = static_cast<unsigned char>(c);
            if ((u & 0xC0) == 0x80)
            {
                continue;  // a UTF-8 continuation byte: one character is one '_', as in Python
            }
            name += (u < 128 and (std::isalnum(u) or c == '_')) ? c : '_';
        }
        if (name.empty())
        {
            name = "xblick";
        }
        return std::isdigit(static_cast<unsigned char>(name[0])) ? "_" + name : name;
    }

    std::pair<std::string, std::string> split_node(const std::string& fully_qualified)
    {
        check_ros_name(fully_qualified, "node");
        const std::size_t slash = fully_qualified.rfind('/');
        const std::string ns = fully_qualified.substr(0, slash);
        return {ns.empty() ? "/" : ns, fully_qualified.substr(slash + 1)};
    }

    std::string namespace_of(const std::string& name)
    {
        std::string out;
        for (const std::string& part : split(name, '/'))
        {
            if (not part.empty())
            {
                out += "/" + node_name_of(part);
            }
        }
        return out.empty() ? "/" : out;
    }

    std::pair<std::string, std::string> node_of(const std::string& name)
    {
        std::string n = name;
        n.erase(0, n.find_first_not_of('/'));
        n.erase(n.find_last_not_of('/') + 1);
        const std::size_t slash = n.rfind('/');
        const std::string last = slash == std::string::npos ? n : n.substr(slash + 1);
        if (last.empty())
        {
            throw RosError(repr(name) + ": no node name");
        }
        return {namespace_of(slash == std::string::npos ? "" : n.substr(0, slash)), node_name_of(last)};
    }

    std::string dds_type(const std::string& type_name)
    {
        std::smatch m;
        if (not std::regex_match(type_name, m, kTypeName))
        {
            throw RosError("type " + repr(type_name) + ": <package>/msg/<Name> or <package>/srv/<Name> expected");
        }
        return m[1].str() + "::" + m[2].str() + "::dds_::" + m[3].str() + "_";
    }

    std::string type_of_dds(const std::string& dds)
    {
        std::smatch m;
        if (not std::regex_match(dds, m, kDdsName))
        {
            throw RosError(repr(dds) + " is no rmw_zenoh type name");
        }
        return m[1].str() + "/" + m[2].str() + "/" + m[3].str();
    }

    std::string data_key(int domain, const std::string& name, const std::string& type_name,
                         const std::string& type_hash)
    {
        check_ros_name(name);
        std::string inner = name;
        inner.erase(0, inner.find_first_not_of('/'));
        inner.erase(inner.find_last_not_of('/') + 1);
        return std::to_string(domain) + "/" + inner + "/" + dds_type(type_name) + "/" + type_hash;
    }

    std::string data_pattern(int domain, const std::string& name, const std::string& type_name)
    {
        return data_key(domain, name, type_name, "*");
    }

    std::string hash_in_key(std::string_view key)
    {
        std::size_t start = 0;
        while (start <= key.size())
        {
            std::size_t end = key.find('/', start);
            if (end == std::string_view::npos)
            {
                end = key.size();
            }
            if (key.substr(start, end - start).find("::") != std::string_view::npos)
            {
                if (end >= key.size())
                {
                    return "";
                }
                const std::size_t next = key.find('/', end + 1);
                return std::string(key.substr(end + 1, next == std::string_view::npos ? std::string_view::npos
                                                                                       : next - end - 1));
            }
            start = end + 1;
        }
        return "";
    }

    std::string own_key(int domain, std::string_view rest)
    {
        // every leading and trailing '/' goes, as Python's topics.own (key.strip('/'))
        while (not rest.empty() and rest.front() == '/')
        {
            rest.remove_prefix(1);
        }
        while (not rest.empty() and rest.back() == '/')
        {
            rest.remove_suffix(1);
        }
        return std::string(protocol::kOwn) + "/" + std::to_string(domain) + "/" + std::string(rest);
    }

    const char* to_string(Address address)
    {
        switch (address)
        {
            case Address::Key: return "key";
            case Address::Cpu: return "_buf_cpu";
            case Address::Shm: return "_buf_xblick_shm";
            case Address::Cuda: return "_buf_xblick_cuda";
        }
        return "?";
    }

    std::string pc_chunk(std::string_view pc_id)
    {
        if (pc_id.empty())
        {
            throw RosError("a ring address needs a PC id, not an empty one");
        }
        std::string out;
        for (const char c : pc_id)
        {
            switch (c)
            {
                case '%': out += "%25"; break;
                case ';': out += "%3B"; break;
                case ':': out += "%3A"; break;
                case '/': out += "%2F"; break;
                case '*': out += "%2A"; break;
                case '$': out += "%24"; break;
                case '#': out += "%23"; break;
                case '?': out += "%3F"; break;
                default: out += c;
            }
        }
        return out;
    }

    std::string address_key(const std::string& key, Address address, std::string_view pc_id)
    {
        const auto ring = [&](std::string_view group) {
            if (pc_id.empty())
            {
                throw RosError("the ring address " + std::string(group) + " names a PC: give its PC id");
            }
            return key + "/" + std::string(group) + "/" + pc_chunk(pc_id);
        };
        switch (address)
        {
            case Address::Key: return key;
            case Address::Cpu: return key + "/" + std::string(protocol::kBufCpu);
            case Address::Shm: return ring(protocol::kBufShm);
            case Address::Cuda: return ring(protocol::kBufCuda);
        }
        throw std::logic_error("no such address");
    }

    std::string private_address(const std::string& key, const Gid& gid)
    {
        static const char* digits = "0123456789abcdef";
        std::string out = key + "/" + std::string(protocol::kBuf) + "/";
        for (const std::uint8_t b : gid)
        {
            out += digits[b >> 4];
            out += digits[b & 15];
        }
        return out;
    }

    std::string mangle(std::string name)
    {
        std::replace(name.begin(), name.end(), '/', '%');
        return name;
    }

    std::string demangle(std::string name)
    {
        std::replace(name.begin(), name.end(), '%', '/');
        return name;
    }

    int domain_from(std::optional<std::int64_t> value)
    {
        std::string where;
        std::optional<std::int64_t> domain = value;
        if (not value)
        {
            const char* env = std::getenv(kDomainEnv);
            const std::string text = trimmed(env != nullptr ? env : "");
            where = std::string(kDomainEnv) + "=" + (text.empty() ? std::to_string(kDefaultDomain) : repr(text));
            domain = text.empty() ? std::optional<std::int64_t>(kDefaultDomain) : integer(text);
        }
        else
        {
            where = "--ros-domain " + std::to_string(*value);
        }
        if (not domain or *domain < 0 or *domain > 2147483647)
        {
            throw RosError(where + ": a ROS domain id is an integer from 0");
        }
        return static_cast<int>(*domain);
    }

    bool commanding(const std::string& name)
    {
        std::string k = name;
        k.erase(0, k.find_first_not_of('/'));
        k.erase(k.find_last_not_of('/') + 1);
        const std::vector<std::string> parts = split(k, '/');
        return std::find(parts.begin(), parts.end(), std::string(protocol::kCommand)) != parts.end();
    }

    bool refuses_without_tail(const std::string& topic)
    {
        // the rule of 0.6: a command sample of a stock ROS node (no object of ours after the 33 bytes) is refused; an
        // option to accept such commands is GitHub issue #52 of xblick/xblick (accepts_plain_command).
        return commanding(topic) and not accepts_plain_command();
    }

    bool accepts_plain_command()
    {
        return false;  // the one place of this rule, as Python's ros.accepts_plain_command
    }

    // ---------------------------------------------------------------------------------------------- attachment

    std::vector<std::uint8_t> encode_attachment(std::int64_t seq, std::int64_t source_ns, const Gid& gid,
                                                std::string_view tail)
    {
        std::vector<std::uint8_t> out(kAttachmentSize + tail.size());
        std::memcpy(out.data() + kAttachmentSize, tail.data(), tail.size());
        for (std::size_t i = 0; i < 8; ++i)  // little endian, as zenoh-ext serializes
        {
            out[i] = static_cast<std::uint8_t>(static_cast<std::uint64_t>(seq) >> (8 * i));
            out[8 + i] = static_cast<std::uint8_t>(static_cast<std::uint64_t>(source_ns) >> (8 * i));
        }
        out[16] = static_cast<std::uint8_t>(kGidSize);
        std::copy(gid.begin(), gid.end(), out.begin() + 17);
        return out;
    }

    Attachment decode_attachment(std::span<const std::uint8_t> data)
    {
        if (data.size() < kAttachmentSize or data[16] != kGidSize)
        {
            throw RosError("no rmw_zenoh attachment (" + std::to_string(data.size()) + " bytes; at least " +
                           std::to_string(kAttachmentSize) + " expected, length byte 16)");
        }
        std::uint64_t seq = 0, stamp = 0;
        for (std::size_t i = 0; i < 8; ++i)
        {
            seq |= static_cast<std::uint64_t>(data[i]) << (8 * i);
            stamp |= static_cast<std::uint64_t>(data[8 + i]) << (8 * i);
        }
        Attachment a;
        a.seq = static_cast<std::int64_t>(seq);
        a.source_ns = static_cast<std::int64_t>(stamp);
        std::copy(data.begin() + 17, data.begin() + kAttachmentSize, a.gid.begin());
        a.tail.assign(reinterpret_cast<const char*>(data.data()) + kAttachmentSize, data.size() - kAttachmentSize);
        return a;
    }

    bool tail_is_ours(std::string_view tail)
    {
        // rule 5.2: one compact JSON object, nothing after it, with "v" 1 (a sample's) or the command field (a
        // request's or reply's, rule 5.2.4 and 5.2.5)
        const std::size_t last = tail.find_last_not_of(" \t\r\n");
        if (tail.empty() or tail.front() != '{' or last == std::string_view::npos or tail[last] != '}')
        {
            return false;
        }
        try
        {
            const json::Object o = json::parse(std::string(tail));
            return json::get<std::int64_t>(o, "v") == static_cast<std::int64_t>(protocol::kAttachmentVersion) or
                   o.contains(std::string(protocol::kCommandField));
        }
        catch (const std::exception&)
        {
            return false;
        }
    }

    bool tail_is_frame(std::string_view tail)
    {
        // rule 5.3.4: a topic's sample, commands included: one JSON object with "v" 1 (Python's ros.frame_meta)
        const std::size_t last = tail.find_last_not_of(" \t\r\n");
        if (tail.empty() or tail.front() != '{' or last == std::string_view::npos or tail[last] != '}')
        {
            return false;
        }
        try
        {
            const json::Object o = json::parse(std::string(tail));
            return json::get<std::int64_t>(o, "v") == static_cast<std::int64_t>(protocol::kAttachmentVersion);
        }
        catch (const std::exception&)
        {
            return false;
        }
    }

    // ---------------------------------------------------------------------------------------------------- QoS

    std::string Qos::key() const
    {
        const Qos d;
        const std::string r = reliability == d.reliability ? "" : std::to_string(reliability);
        const std::string u = durability == d.durability ? "" : std::to_string(durability);
        const std::string h = history == d.history ? "" : std::to_string(history);
        const std::string n = depth == d.depth ? "" : std::to_string(depth);
        return r + ":" + u + ":" + h + "," + n + ":" + deadline.first + "," + deadline.second + ":" + lifespan.first +
               "," + lifespan.second + ":" + liveliness + "," + lease.first + "," + lease.second;
    }

    Qos Qos::parse(const std::string& text)
    {
        const auto refused = [&] { return RosError(repr(text) + " is no rmw_zenoh QoS"); };
        const std::vector<std::string> parts = split(text, ':');
        if (parts.size() != 6)
        {
            throw refused();
        }
        const std::vector<std::string> history = split(parts[2], ',');
        const std::vector<std::string> deadline = split(parts[3], ',');
        const std::vector<std::string> lifespan = split(parts[4], ',');
        const std::vector<std::string> liveliness = split(parts[5], ',');
        if (history.size() != 2 or deadline.size() != 2 or lifespan.size() != 2 or liveliness.size() != 3)
        {
            throw refused();
        }
        const Qos d;
        const auto field = [&](const std::string& t, int fallback) {
            if (t.empty())
            {
                return fallback;
            }
            const auto v = integer(t);
            if (not v or *v < -2147483648LL or *v > 2147483647LL)
            {
                throw refused();
            }
            return static_cast<int>(*v);
        };
        Qos q;
        q.reliability = field(parts[0], d.reliability);
        q.durability = field(parts[1], d.durability);
        q.history = field(history[0], d.history);
        q.depth = field(history[1], d.depth);
        q.deadline = {deadline[0], deadline[1]};
        q.lifespan = {lifespan[0], lifespan[1]};
        q.liveliness = liveliness[0];
        q.lease = {liveliness[1], liveliness[2]};
        return q;
    }

    Qos Qos::with_depth(int d) const
    {
        if (d < 1)
        {
            throw RosError("a queue depth of " + std::to_string(d) + ": 1 or more");
        }
        Qos q = *this;
        q.depth = d;
        return q;
    }

    Qos Qos::blocking() const
    {
        Qos q = *this;
        q.reliability = kReliable;
        q.history = kKeepAll;
        return q;
    }

    // ------------------------------------------------------------------------------------------------- tokens

    std::string Token::key() const
    {
        std::string out = std::string(kAdminSpace) + "/" + std::to_string(domain) + "/" + zid + "/" + node_id + "/" +
                          entity_id + "/" + kind + "/" + mangle(enclave) + "/" + mangle(ns) + "/" + mangle(node);
        if (kind != kNode)
        {
            if (not topic or not type_name or not type_hash or not qos)
            {
                throw std::logic_error("an entity's token needs its topic, type, hash and QoS");
            }
            out += "/" + mangle(*topic) + "/" + dds_type(*type_name) + "/" + *type_hash + "/" + qos->key();
            if (backends)
            {
                out += "/" + *backends;
            }
        }
        return out;
    }

    std::string Token::fully_qualified_node() const
    {
        std::string n = ns;
        while (not n.empty() and n.back() == '/')
        {
            n.pop_back();
        }
        return n + "/" + node;
    }

    Token Token::parse(const std::string& key)
    {
        const std::vector<std::string> parts = split(key, '/');
        const bool kind_known = parts.size() > 5 and (parts[5] == kNode or parts[5] == kPublisher or
                                                      parts[5] == kSubscription or parts[5] == kService or
                                                      parts[5] == kClient);
        if (parts.size() < 9 or parts[0] != kAdminSpace or
            std::any_of(parts.begin(), parts.end(), [](const std::string& p) { return p.empty(); }) or not kind_known)
        {
            throw RosError(repr(key) + " is no rmw_zenoh liveliness token");
        }
        const auto domain = integer(parts[1]);
        if (not domain or *domain < -2147483648LL or *domain > 2147483647LL)
        {
            throw RosError(repr(key) + ": domain " + repr(parts[1]));
        }
        Token t;
        t.domain = static_cast<int>(*domain);
        t.zid = parts[2];
        t.node_id = parts[3];
        t.entity_id = parts[4];
        t.kind = parts[5];
        t.enclave = demangle(parts[6]);
        t.ns = demangle(parts[7]);
        t.node = demangle(parts[8]);
        if (t.kind == kNode)
        {
            if (parts.size() != 9)
            {
                throw RosError(repr(key) + ": a node's token has 9 parts");
            }
            return t;
        }
        if (parts.size() != 13 and parts.size() != 14)
        {
            throw RosError(repr(key) + ": an entity's token has 13 parts, or 14 with backends");
        }
        if (parts.size() == 14 and not parts[13].starts_with("backends:"))
        {
            throw RosError(repr(key) + ": an entity's 14th token part starts with 'backends:'");
        }
        t.topic = demangle(parts[9]);
        t.type_name = type_of_dds(parts[10]);
        t.type_hash = parts[11];
        t.qos = Qos::parse(parts[12]);
        if (parts.size() == 14)
        {
            t.backends = parts[13];
        }
        return t;
    }

    std::map<std::string, std::string> Token::backends_map() const
    {
        return backends ? ros_cuda::backends_of(*backends) : std::map<std::string, std::string>{};
    }

    std::string escape_backend_field(std::string_view field)
    {
        std::string out;
        for (const char c : field)
        {
            switch (c)
            {
                case '%': out += "%25"; break;
                case ';': out += "%3B"; break;
                case ':': out += "%3A"; break;
                case '/': out += "%2F"; break;
                default: out += c;
            }
        }
        return out;
    }

    std::string unescape_backend_field(std::string_view field)
    {
        std::string out;
        for (std::size_t i = 0; i < field.size(); ++i)
        {
            if (field[i] == '%')
            {
                const std::string_view code = field.substr(i + 1, 2);
                const char c = code == "25" ? '%' : code == "3B" ? ';' : code == "3A" ? ':' : code == "2F" ? '/' : 0;
                if (c != 0)
                {
                    out += c;
                    i += 2;
                    continue;
                }
            }
            out += field[i];
        }
        return out;
    }

    std::string backends_part(const std::map<std::string, std::string>& backends)
    {
        std::string out = "backends:";
        bool first = true;
        for (const auto& [name, meta] : backends)  // a std::map: sorted by name
        {
            out += (first ? "" : ";") + escape_backend_field(name) + ":" + escape_backend_field(meta);
            first = false;
        }
        return out;
    }

    std::string publisher_backends(const std::string& pc_id)
    {
        // The one place of our publishers' 14th part (rule 6.1.5): may change after the probe of 2026-11-29.
        return backends_part({{"cpu", ""}, {"xblick", pc_id}});
    }

    std::string xblick_pc_of(const Token& token)
    {
        const auto backends = token.backends_map();
        const auto found = backends.find("xblick");
        return found == backends.end() ? std::string() : found->second;
    }

    // ---------------------------------------------------------------------------------------------- hashes

    const std::map<std::string, std::string>& type_hashes()
    {
        // Python's ros.TYPE_HASHES (ROS 2 Jazzy's share/<package>/<msg|srv>/<Name>.json, vision_msgs 4.1.1 included)
        static const std::map<std::string, std::string> table = {
            {"builtin_interfaces/msg/Time", "RIHS01_b106235e25a4c5ed35098aa0a61a3ee9c9b18d197f398b0e4206cea9acf9c197"},
            {"diagnostic_msgs/msg/DiagnosticArray",
             "RIHS01_5a8a36efb05fb25070fa0fb3810290c0e6cd4862b54a8fb975a1ee8dc55a333e"},
            {"geometry_msgs/msg/WrenchStamped",
             "RIHS01_8dc3deaf06b2ab281f9f9a742a8961c328ca7cec16e3fd6586d3a5c83fa78f77"},
            {"nav_msgs/msg/Odometry", "RIHS01_3cc97dc7fb7502f8714462c526d369e35b603cfc34d946e3f2eda2766dfec6e0"},
            {"rcl_interfaces/msg/ParameterEvent",
             "RIHS01_043e627780fcad87a22d225bc2a037361dba713fca6a6b9f4b869a5aa0393204"},
            {"rcl_interfaces/srv/DescribeParameters",
             "RIHS01_845b484d71eb0673dae682f2e3ba3c4851a65a3dcfb97bddd82c5b57e91e4cff"},
            {"rcl_interfaces/srv/GetParameterTypes",
             "RIHS01_da199c878688b3e530bdfe3ca8f74cb9fa0c303101e980a9e8f260e25e1c80ca"},
            {"rcl_interfaces/srv/GetParameters",
             "RIHS01_bf9803d5c74cf989a5de3e0c2e99444599a627c7ff75f97b8c05b01003675cbc"},
            {"rcl_interfaces/srv/ListParameters",
             "RIHS01_3e6062bfbb27bfb8730d4cef2558221f51a11646d78e7bb30a1e83afac3aad9d"},
            {"rcl_interfaces/srv/SetParameters",
             "RIHS01_56eed9a67e169f9cb6c1f987bc88f868c14a8fc9f743a263bc734c154015d7e0"},
            {"rcl_interfaces/srv/SetParametersAtomically",
             "RIHS01_0e192ef259c07fc3c07a13191d27002222e65e00ccec653ca05e856f79285fcd"},
            {"rosgraph_msgs/msg/Clock", "RIHS01_692f7a66e93a3c83e71765d033b60349ba68023a8c689a79e48078bcb5c58564"},
            {"sensor_msgs/msg/CameraInfo", "RIHS01_b3dfd68ff46c9d56c80fd3bd4ed22c7a4ddce8c8348f2f59c299e73118e7e275"},
            {"sensor_msgs/msg/CompressedImage",
             "RIHS01_15640771531571185e2efc8a100baf923961a4d15d5569652e6cb6691e8e371a"},
            {"sensor_msgs/msg/Image", "RIHS01_d31d41a9a4c4bc8eae9be757b0beed306564f7526c88ea6a4588fb9582527d47"},
            {"sensor_msgs/msg/Imu", "RIHS01_7d9a00ff131080897a5ec7e26e315954b8eae3353c3f995c55faf71574000b5b"},
            {"sensor_msgs/msg/JointState", "RIHS01_a13ee3a330e346c9d87b5aa18d24e11690752bd33a0350f11c5882bc9179260e"},
            {"sensor_msgs/msg/PointCloud2", "RIHS01_9198cabf7da3796ae6fe19c4cb3bdd3525492988c70522628af5daa124bae2b5"},
            {"std_msgs/msg/Float64MultiArray",
             "RIHS01_1025ddc6b9552d191f89ef1a8d2f60f3d373e28b283d8891ddcc974e8c55397f"},
            {"std_msgs/msg/String", "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18"},
            {"tf2_msgs/msg/TFMessage", "RIHS01_e369d0f05a23ae52508854b66f6aa0437f3449d652e8cbf22d5abe85d020f087"},
            {"vision_msgs/msg/Classification",
             "RIHS01_f74db28d0eaef3afb78f48bf2161cd709a1383a0309d3454383b25be11345143"},
            {"vision_msgs/msg/Detection2DArray",
             "RIHS01_214274120007f4a683866481336b70310268cfa107aebe9d594a6acf75bda968"},
            {"vision_msgs/msg/Detection3DArray",
             "RIHS01_793f5eab9595ac1c0da07873cc859db42eae51f0ee76056db8562515d830e018"},
            // a controller's command: Python's ros.message_hash of its text in msgdefs.py (moveit_msgs' branch ros2;
            // the spec's section 8, David's decision 2)
            {"moveit_msgs/msg/RobotState", "RIHS01_7c516dc15713e545cb2836c5ca745fbdcfcc10de4855a41c83e6b4bf1afc3f83"},
            // xblick_msgs: the spec's section 8 (rule 8.5: constants, compared with Python's computation by a test)
            {"xblick_msgs/msg/ShmImage", "RIHS01_1bb0d18e6867c519bba51bbdcb6c37aa98b4b73d8040e2cf95e30fa315796b1e"},
            {"xblick_msgs/msg/CudaImage", "RIHS01_f3bb3377002180bbe17396199728a4cf519b140ce721067c35b0f8b1c69563f6"},
            {"xblick_msgs/msg/ShmPointCloud2",
             "RIHS01_7416bea9a82942ee441c5bd24374104387c2ba9e85ac11cd69d567b934677ba2"},
            {"xblick_msgs/msg/CudaPointCloud2",
             "RIHS01_93413df7997edec69a7b4c292ca88af30e38381f9fb30cfb5e887e59c2b78654"},
            {"xblick_msgs/msg/CompressedPointCloud2",
             "RIHS01_4bf028eda97b77d5ecfa61321c5552fb02a6eb3bcf1845998d9227c5748007b1"},
            {"xblick_msgs/msg/Rays", "RIHS01_fb27c0a96089442b3cf85289402b194a7a3bd300800eca6ba0be0c8dcf904ddb"},
            {"xblick_msgs/srv/TorqueStep", "RIHS01_bec2df1879558c3293f3c801ee3a4b743a51e70f408a9daa9045092616248908"},
            {"xblick_msgs/srv/CreateController",
             "RIHS01_a35cb2f8fc1e2892a653c74e83be36d9995ff9cc54adba79c87271f518cfbd27"},
            {"xblick_msgs/srv/GetControllerConfig",
             "RIHS01_5e93a401067be8f1b67f6bffaba5189d62a727933f619978e2973ea3e3bbf8f1"},
            {"xblick_msgs/srv/GetConfigFile",
             "RIHS01_f72d342dc0d297c924ad249fc0dee0315aab43b39c09ef0fd91cf626e9a8eb7e"},
            // controller_manager_msgs: Python's ros.service_hash of our definitions in msgdefs.py (the spec's rule
            // 8.7); C++ has no controller manager, the robot bridge serves these services. tests/test_cpp_hashes.py
            // compares every constant of this table with Python's ros.TYPE_HASHES
            {"controller_manager_msgs/srv/ListControllers",
             "RIHS01_4f8e36bb1fa5afdeba45c2d56ae6a2097b1493a253f961dd6290c085033bd189"},
            {"controller_manager_msgs/srv/SwitchController",
             "RIHS01_d4ad10aa5da7808bc522d55d4123d8ef79de73d049d165639d7663ac37cc9895"},
            {"controller_manager_msgs/srv/UnloadController",
             "RIHS01_4055728e84c041348648d7f808c6681562000e3a9ce9fbb42c3350df25773f16"},
        };
        return table;
    }

    std::string hash_of(const std::string& type_name)
    {
        const auto it = type_hashes().find(type_name);
        if (it == type_hashes().end())
        {
            throw RosError(type_name + ": no ROS 2 type hash known for it, so it is not offered to ROS");
        }
        return it->second;
    }

    const std::map<std::string, bool>& buffer_fields()
    {
        // Python's ros.BUFFER_FIELDS (ROS 2 Lyrical's has_buffer_fields_<pkg>__msg__<Name>())
        static const std::map<std::string, bool> table = {
            {"builtin_interfaces/msg/Time", false},
            {"diagnostic_msgs/msg/DiagnosticArray", false},
            {"geometry_msgs/msg/WrenchStamped", false},
            {"nav_msgs/msg/Odometry", false},
            {"rcl_interfaces/msg/ParameterEvent", false},
            {"rosgraph_msgs/msg/Clock", false},
            {"sensor_msgs/msg/CameraInfo", false},
            {"sensor_msgs/msg/CompressedImage", true},
            {"sensor_msgs/msg/Image", true},
            {"sensor_msgs/msg/Imu", false},
            {"sensor_msgs/msg/JointState", false},
            {"sensor_msgs/msg/PointCloud2", true},
            {"std_msgs/msg/Float64MultiArray", false},
            {"std_msgs/msg/String", false},
            {"tf2_msgs/msg/TFMessage", false},
            {"vision_msgs/msg/Classification", false},
            {"vision_msgs/msg/Detection2DArray", false},
            {"vision_msgs/msg/Detection3DArray", false},
            {"moveit_msgs/msg/RobotState", false},
            // xblick_msgs by the same rule (rule 6.1.1): a uint8[] of its own or of a used type
            {"xblick_msgs/msg/ShmImage", false},
            {"xblick_msgs/msg/CudaImage", false},
            {"xblick_msgs/msg/ShmPointCloud2", false},
            {"xblick_msgs/msg/CudaPointCloud2", false},
            {"xblick_msgs/msg/CompressedPointCloud2", true},
            {"xblick_msgs/msg/Rays", true},
        };
        return table;
    }

    bool buffered(const std::string& type_name, const Qos& qos)
    {
        if (type_name.find("/srv/") != std::string::npos)
        {
            return false;  // a service: its key only
        }
        const auto it = buffer_fields().find(type_name);
        if (it == buffer_fields().end())
        {
            throw RosError(type_name + ": not known whether it is a buffer type (ros.BUFFER_FIELDS)");
        }
        return it->second and qos.durability != kTransientLocal;  // rmw_zenoh: the key only when transient local
    }

    // ------------------------------------------------------------------------------------------ taking part

    std::string removed_option(const std::string& name)
    {
        const std::string what = name == "XBLICK_ROS" ? "the setting XBLICK_ROS" : "--" + name;
        return what + " is gone since xblick 0.6: every program is a ROS 2 node on rmw_zenoh's keys, and there is no "
                      "other wire format (docs/integrations/ros2.md); " +
               (name == "XBLICK_ROS" ? std::string("unset it") : std::string("leave the option out"));
    }

    namespace
    {
        void refuse_removed()
        {
            if (std::getenv("XBLICK_ROS") != nullptr)
            {
                throw RosError(removed_option("XBLICK_ROS"));
            }
        }
    }  // namespace

    Options default_options(const std::string& program, const std::string& camera)
    {
        refuse_removed();
        Options o;
        o.domain = domain_from(std::nullopt);
        o.node = program.empty() ? std::string() : node_name_of(program);
        o.ns = camera.empty() ? "/" : namespace_of(camera);
        o.follow_parameters = true;
        return o;
    }

    Options options_from(std::optional<std::int64_t> domain, const std::optional<std::string>& node,
                         bool params_writable, const std::optional<std::string>& clock, bool strict_hash,
                         const std::string& program, const std::string& camera)
    {
        Options o;
        refuse_removed();
        if (node)
        {
            if (not node->empty() and node->front() == '/')
            {
                std::tie(o.ns, o.node) = split_node(*node);
            }
            else
            {
                o.node = check_node_name(*node);
            }
        }
        else
        {
            o = default_options(program, camera);
        }
        o.domain = domain_from(domain);
        o.params_writable = params_writable;
        o.strict_hash = strict_hash;
        if (clock)
        {
            std::string c = *clock;
            c.erase(0, c.find_first_not_of('/'));
            c.erase(c.find_last_not_of('/') + 1);
            check_ros_name("/" + c, "--ros-clock");
            o.clock = c;
        }
        return o;
    }

    std::string NodeName::fully_qualified() const
    {
        std::string n = ns;
        while (not n.empty() and n.back() == '/')
        {
            n.pop_back();
        }
        return n + "/" + name;
    }

    Ros::Ros(std::string zid, const Options& options) : zid_(std::move(zid)), options_(options), pc_id_(host_id())
    {
        node_ = add_node(options_.node.empty() ? std::string("xblick") : options_.node, options_.ns);
    }

    Ros::~Ros()
    {
        detach();
    }

    std::string Ros::next_id()
    {
        return std::to_string(ids_.fetch_add(1));
    }

    NodeName Ros::node() const
    {
        std::lock_guard lock(graph_mutex_);
        return node_;
    }

    NodeName Ros::add_node(const std::string& name, const std::string& ns)
    {
        if (ns != "/")
        {
            check_ros_name(ns, "namespace");
        }
        NodeName n{check_node_name(name), ns, ""};
        n.id = next_id();
        return n;
    }

    namespace
    {
        std::mutex registry_mutex;
        std::map<std::string, std::weak_ptr<Ros>> registry;  // zid -> its part in ROS, while its session is open

        // Keeps the program's Ros while its session is open (released when it closes).
        struct Holder
        {
            std::shared_ptr<Ros> ros;
        };

        Token node_token(const Ros& ros, const NodeName& node)
        {
            Token t;
            t.domain = ros.domain();
            t.zid = ros.zid();
            t.node_id = node.id;
            t.entity_id = node.id;
            t.kind = std::string(kNode);
            t.enclave = "/";
            t.ns = node.ns;
            t.node = node.name;
            return t;
        }

        // the ids of the stand-ins for zenoh-ext's publication caches: far from zenoh-ext's own counters, which start
        // at 0 per session
        std::atomic<std::uint32_t> cache_ids{3'000'000'000U};

        using detail::StaticTransform;

        StaticTransform static_of(const TransformStamped& t)
        {
            const auto& tr = t.transform.translation;
            const auto& q = t.transform.rotation;
            return {t.header.frame_id, {tr.x, tr.y, tr.z}, {q.x, q.y, q.z, q.w}};
        }

        constexpr double kTfTolerance = 1e-6;  // two static transforms of one frame that differ less are the same

        // Why two static transforms of one frame clash, or empty (q and -q are the same rotation), as Python's
        std::string static_differs(const StaticTransform& a, const StaticTransform& b)
        {
            if (std::get<0>(a) != std::get<0>(b))
            {
                return "parent " + repr(std::get<0>(b)) + " there, " + repr(std::get<0>(a)) + " here";
            }
            bool same_t = true, same_q = true, same_minus_q = true;
            for (int i = 0; i < 3; ++i)
            {
                same_t = same_t and std::abs(std::get<1>(a)[i] - std::get<1>(b)[i]) <= kTfTolerance;
            }
            for (int i = 0; i < 4; ++i)
            {
                same_q = same_q and std::abs(std::get<2>(a)[i] - std::get<2>(b)[i]) <= kTfTolerance;
                same_minus_q = same_minus_q and std::abs(std::get<2>(a)[i] + std::get<2>(b)[i]) <= kTfTolerance;
            }
            return same_t and (same_q or same_minus_q) ? ""
                                                       : "parent " + repr(std::get<0>(a)) + " in both, another transform";
        }
    }  // namespace

    // The watch for a second node of the program node's name: what its callback compares with, changed by a rename.
    struct Ros::Duplicates
    {
        std::mutex mutex;
        std::string own;   // the program node's token key
        std::string name;  // its fully qualified name
        std::set<std::string> said;
        int domain = 0;

        void seen(const std::string& key)
        {
            std::string name_now;
            {
                std::lock_guard lock(mutex);
                if (key == own)
                {
                    return;
                }
                Token t;
                try
                {
                    t = Token::parse(key);
                }
                catch (const RosError&)  // not a node token rmw_zenoh would take: no node of ROS's graph
                {
                    return;
                }
                if (t.fully_qualified_node() != name or not said.insert(name).second)
                {
                    return;
                }
                name_now = name;
            }
            say("ROS node " + name_now + " is in ROS's graph already (another program, or another session of this one, "
                "on domain " + std::to_string(domain) + "): ROS's tools then show two nodes of one name and reach one "
                "of them; give each program a node name of its own (--ros-node)");
        }
    };

    void Ros::attach(zenoh::Session& session, const std::string& program)
    {
        std::lock_guard lock(graph_mutex_);
        attached_ = true;
        program_ = program;
        node_token_.emplace(session.liveliness_declare_token(zenoh::KeyExpr(node_token(*this, node_).key())));
        duplicates_ = std::make_shared<Duplicates>();
        duplicates_->domain = domain();
        duplicates_->own = node_token(*this, node_).key();
        duplicates_->name = node_.fully_qualified();
        // a background subscriber on every node token of the domain (those there now too): Zenoh ends it with the
        // session. A subscriber of ours undeclared while the session closes (its drop callback, take_part) would wait
        // for the closing session for good.
        zenoh::Session::LivelinessSubscriberOptions options;
        options.history = true;
        session.liveliness_declare_background_subscriber(
            zenoh::KeyExpr(std::string(kAdminSpace) + "/" + std::to_string(domain()) + "/*/*/*/" + std::string(kNode) +
                           "/**"),
            [watch = duplicates_](const zenoh::Sample& sample) {
                if (sample.get_kind() == Z_SAMPLE_KIND_PUT)
                {
                    watch->seen(std::string(sample.get_keyexpr().as_string_view()));
                }
            },
            [] {}, std::move(options));
        if (not options_.clock.empty() and not clock_check_.joinable())
        {
            // one line when the clock key has no publisher by then (Python's Ros._check_clock): a key the program
            // never publishes would leave /clock empty without a word
            clock_check_ = std::jthread([this](const std::stop_token& stop) {
                std::mutex m;
                std::condition_variable_any woken;
                std::unique_lock lock(m);
                woken.wait_for(lock, stop, std::chrono::seconds(kClockWaitS), [] { return false; });
                if (not stop.stop_requested() and not clock_published_.load())
                {
                    say("--ros-clock " + options_.clock + ": this program has published no " +
                        options_.clock + " within " + std::to_string(kClockWaitS) + " s, so ROS's /clock stays " +
                        "empty until it does (ROS nodes with use_sim_time wait for it); check the key");
                }
            });
        }
    }

    void Ros::detach()
    {
        clock_check_.request_stop();  // not joined under the mutex: it takes none, and ends at once
        if (clock_check_.joinable() and clock_check_.get_id() != std::this_thread::get_id())
        {
            clock_check_.join();
        }
        std::lock_guard lock(graph_mutex_);
        node_token_.reset();  // a token may go while the session closes (it did before, take_part)
        attached_ = false;
    }

    void Ros::watch_duplicates(zenoh::Session& session)
    {
        {
            std::lock_guard lock(duplicates_->mutex);
            duplicates_->own = node_token(*this, node_).key();
            duplicates_->name = node_.fully_qualified();
        }
        // the nodes of the new name there now: the subscriber's history had those of the old one
        const std::string pattern = std::string(kAdminSpace) + "/" + std::to_string(domain()) + "/*/*/*/" +
                                    std::string(kNode) + "/*/" + mangle(node_.ns) + "/" + mangle(node_.name);
        session.liveliness_get(
            zenoh::KeyExpr(pattern),
            [watch = duplicates_](const zenoh::Reply& reply) {
                if (reply.is_ok())
                {
                    watch->seen(std::string(reply.get_ok().get_keyexpr().as_string_view()));
                }
            },
            [] {});
    }

    std::uint64_t Ros::enroll(const NodeName& as_made, std::function<void(const NodeName&)> rename)
    {
        std::lock_guard lock(graph_mutex_);
        const std::uint64_t id = ++enrolled_ids_;
        if (as_made.ns != node_.ns or as_made.name != node_.name)  // made while the node was renamed
        {
            rename(node_);
        }
        enrolled_.emplace(id, std::move(rename));
        return id;
    }

    void Ros::leave(std::uint64_t id)
    {
        std::lock_guard lock(graph_mutex_);
        enrolled_.erase(id);
    }

    void Ros::own(const Gid& gid)
    {
        std::lock_guard lock(graph_mutex_);
        own_gids_.insert(gid);
    }

    std::optional<NodeName> Ros::parameters_node(const std::string& name, zenoh::Session& session)
    {
        const auto [ns, node] = node_of(name);
        std::lock_guard lock(graph_mutex_);
        if (parameters_taken_)
        {
            return std::nullopt;
        }
        const bool rename = options_.follow_parameters and (ns != node_.ns or node != node_.name);
        if (rename)  // checked before anything changes: a name refused leaves the node as it was
        {
            check_node_name(node);
            if (ns != "/")
            {
                check_ros_name(ns, "namespace");
            }
        }
        parameters_taken_ = true;
        if (retire_)
        {
            std::exchange(retire_, {})();
        }
        if (rename)
        {
            node_.ns = ns;
            node_.name = node;
            if (attached_)
            {
                node_token_.reset();
                node_token_.emplace(session.liveliness_declare_token(zenoh::KeyExpr(node_token(*this, node_).key())));
                for (auto& [id, rename] : enrolled_)
                {
                    rename(node_);
                }
                watch_duplicates(session);
                if (not program_.empty())
                {
                    std::fprintf(stderr, "%s: in ROS 2 as node %s (the name of its parameters)\n", program_.c_str(),
                                 node_.fully_qualified().c_str());
                    std::fflush(stderr);
                }
            }
        }
        return node_;
    }

    void Ros::until_parameters(std::function<void()> retire)
    {
        std::lock_guard lock(graph_mutex_);
        retire_ = std::move(retire);
    }

    void Ros::release_parameters()
    {
        std::lock_guard lock(graph_mutex_);
        parameters_taken_ = false;
    }

    void Ros::check_tf(std::span<const std::uint8_t> payload, bool is_static)
    {
        TFMessage message;
        try
        {
            message = TFMessage::deserialize(payload);
        }
        catch (const std::exception& e)
        {
            say(std::string(is_static ? "/tf_static" : "/tf") + ": a message that is no TFMessage (" + e.what() + ")");
            return;
        }
        std::vector<std::pair<std::string, std::pair<StaticTransform, StaticTransform>>> compare;
        {
            std::lock_guard lock(tf_mutex_);
            for (const auto& t : message.transforms)
            {
                const std::string& child = t.child_frame_id;
                const std::string& parent = t.header.frame_id;
                const auto [it, added] = tf_parents_.emplace(child, parent);
                if (not added and it->second != parent and
                    std::find(tf_clashes_.begin(), tf_clashes_.end(), child) == tf_clashes_.end())
                {
                    tf_clashes_.push_back(child);
                    say("ROS tf: frame " + repr(child) + " has parent " + repr(it->second) + " and parent " +
                        repr(parent) + " in this program; tf2 takes one parent per frame: give each camera and robot "
                        "frame names of its own (--frame-id)");
                }
                if (is_static)
                {
                    static_mine_[child] = static_of(t);
                    if (const auto other = static_others_.find(child); other != static_others_.end())
                    {
                        compare.push_back({child, {static_mine_[child], other->second}});
                    }
                }
            }
        }
        for (const auto& [child, pair] : compare)
        {
            say_static(child, pair.first, pair.second);
        }
    }

    void Ros::say_static(const std::string& child, const StaticTransform& mine, const StaticTransform& theirs)
    {
        const std::string why = static_differs(mine, theirs);
        {
            std::lock_guard lock(tf_mutex_);
            if (why.empty() or not static_said_.insert(child).second)
            {
                return;
            }
        }
        say("ROS /tf_static: frame " + repr(child) + " is sent by another program too, " + why +
            "; tf2 keeps one of them: give each camera and robot frame names of its own (--frame-id)");
    }

    void Ros::on_static_sample(std::span<const std::uint8_t> payload, const Attachment& attachment)
    {
        {
            std::lock_guard lock(graph_mutex_);
            if (own_gids_.contains(attachment.gid))
            {
                return;
            }
        }
        for (const auto& t : TFMessage::deserialize(payload).transforms)
        {
            const StaticTransform theirs = static_of(t);
            std::optional<StaticTransform> mine;
            {
                std::lock_guard lock(tf_mutex_);
                static_others_[t.child_frame_id] = theirs;
                if (const auto found = static_mine_.find(t.child_frame_id); found != static_mine_.end())
                {
                    mine = found->second;
                }
            }
            if (mine)
            {
                say_static(t.child_frame_id, *mine, theirs);
            }
        }
    }

    std::shared_ptr<Ros> find(const zenoh::Session& session)
    {
        std::lock_guard lock(registry_mutex);
        const auto found = registry.find(session.get_zid().to_string());
        return found == registry.end() ? nullptr : found->second.lock();
    }

    std::shared_ptr<Ros> of(const zenoh::Session& session)
    {
        std::shared_ptr<Ros> ros = find(session);
        if (not ros)
        {
            throw std::logic_error("session " + session.get_zid().to_string() +
                                   " is no ROS node: open it with xblick::open_session (camera.hpp), which makes every "
                                   "session the program's node");
        }
        return ros;
    }

    std::string own_key(const zenoh::Session& session, std::string_view rest)
    {
        return own_key(of(session)->domain(), rest);
    }

    namespace detail
    {
        void take_part(zenoh::Session& session, const Options& options, const std::string& program)
        {
            const std::string zid = session.get_zid().to_string();
            Options o = options;
            if (o.node.empty())
            {
                o.node = node_name_of(program.empty() ? std::string("xblick") : program);
            }
            auto holder = std::make_shared<Holder>();
            holder->ros = std::make_shared<Ros>(zid, o);
            holder->ros->attach(session, program);
            const std::string key = node_token(*holder->ros, holder->ros->node()).key();
            {
                std::lock_guard lock(registry_mutex);
                registry[zid] = holder->ros;
            }
            // Kept by the session: a background liveliness subscriber on the node's own token, whose drop callback
            // (when the session closes) releases the node's tokens and its Ros (as the declaration's queryable keeps
            // the declaration's token, declaration.cpp).
            session.liveliness_declare_background_subscriber(
                zenoh::KeyExpr(key), [](const zenoh::Sample&) {},
                [holder, zid]() mutable {
                    {
                        std::lock_guard lock(registry_mutex);
                        registry.erase(zid);
                    }
                    holder->ros->detach();
                    holder.reset();
                });
        }
    }  // namespace detail

    RosNode::RosNode(zenoh::Session& session, std::shared_ptr<Ros> ros, const std::string& name, const std::string& ns)
        : name_(ros->add_node(name, ns))
    {
        token_.emplace(session.liveliness_declare_token(zenoh::KeyExpr(node_token(*ros, name_).key())));
    }

    Entity::Entity(const Ros& ros, const NodeName& node, std::string_view kind, const std::string& name,
                   const std::string& type_name, const Qos& qos, std::string entity_id,
                   std::optional<std::string> backends)
    {
        token.domain = ros.domain();
        token.zid = ros.zid();
        token.node_id = node.id;
        token.entity_id = std::move(entity_id);
        token.kind = std::string(kind);
        token.enclave = "/";
        token.ns = node.ns;
        token.node = node.name;
        token.topic = check_ros_name(name);
        token.type_name = type_name;
        token.type_hash = hash_of(type_name);
        token.qos = qos;
        if (backends)
        {
            if (not backends->empty())
            {
                token.backends = std::move(backends);
            }
        }
        else if ((kind == kPublisher or kind == kSubscription) and buffered(type_name, qos))
        {
            // rule 6.1.5 and 6.2.5: a publisher of ours offers rings, every other reader takes bytes
            token.backends = kind == kPublisher ? publisher_backends(ros.pc_id()) : std::string(kCpuBackends);
        }
        token_key = token.key();
        key = data_key(ros.domain(), name, type_name, *token.type_hash);
        if (key.empty() or not std::isdigit(static_cast<unsigned char>(key[0])))  // no key of ours starts so
        {
            throw RosError(repr(key) + " is no rmw_zenoh key");
        }
        gid = ros::gid(token_key);
        if (qos.reliability == kBestEffort)  // zenoh-c sets a publisher's reliability only with its unstable API
        {
            throw RosError(name + ": best-effort ROS entities are not offered by the C++ API");
        }
    }

    void Entity::rename(const NodeName& node)
    {
        token.ns = node.ns;
        token.node = node.name;
        token_key = token.key();
        gid = ros::gid(token_key);
    }

    namespace
    {
        // An entity made on the program's node (its id): enrolled, so that a rename of the node reaches it
        // (Ros::enroll); its gid counted as the session's own.
        template <typename Renamed>
        std::uint64_t enroll_if_program_node(Ros& ros, std::weak_ptr<Ros>& kept, const NodeName& node, const Gid& gid,
                                             Renamed renamed)
        {
            ros.own(gid);
            std::shared_ptr<Ros> shared = ros.weak_from_this().lock();
            if (not shared or node.id != ros.node().id)  // a Ros of no session (a test), or a node of its own
            {
                return 0;
            }
            kept = shared;
            return ros.enroll(node, std::move(renamed));
        }

        void leave(std::weak_ptr<Ros>& kept, std::uint64_t id)
        {
            if (const std::shared_ptr<Ros> ros = kept.lock(); ros and id != 0)
            {
                ros->leave(id);
            }
        }

        // rmw_zenoh: blocking congestion control only for reliable keep-all (rule 13.4.2)
        zenoh::CongestionControl congestion(const Qos& qos)
        {
            return qos.reliability != kBestEffort and qos.history == kKeepAll ? Z_CONGESTION_CONTROL_BLOCK
                                                                               : Z_CONGESTION_CONTROL_DROP;
        }

        bool matching(const zenoh::Publisher& publisher)
        {
            return publisher.get_matching_status().matching;
        }
    }  // namespace

    struct Publisher::Cache
    {
        std::mutex mutex;
        std::size_t depth = 1;
        std::deque<std::pair<std::vector<std::uint8_t>, std::vector<std::uint8_t>>> samples;  // payload, attachment
        std::atomic<bool> said{false};  // a failed reply said once
    };

    // The private readers of a buffered publisher (the class's note): token key -> (gid, its address's publisher).
    struct Publisher::Private
    {
        mutable std::mutex mutex;
        std::map<std::string, std::pair<Gid, std::shared_ptr<zenoh::Publisher>>> readers;
    };

    Publisher::Publisher(zenoh::Session& session, Ros& ros, const NodeName& node, const std::string& topic,
                         const std::string& type_name, const Qos& qos, Addresses addresses)
        : entity_(ros, node, kPublisher, topic, type_name, qos, ros.next_id()),
          buffered_(ros::buffered(type_name, qos)), pc_id_(ros.pc_id())
    {
        const auto declare = [&](const std::string& key) {
            zenoh::Session::PublisherOptions options;
            options.congestion_control = congestion(qos);
            return session.declare_publisher(zenoh::KeyExpr(key), std::move(options));
        };
        if (not buffered_)
        {
            key_.emplace(declare(entity_.key));
        }
        else
        {
            if (addresses.cpu)
            {
                cpu_.emplace(declare(address_key(Address::Cpu)));
            }
            // the ring addresses of this PC only: the publisher sees the ring readers of its PC only (rule 6.1.6)
            if (addresses.shm)
            {
                shm_.emplace(declare(address_key(Address::Shm)));
            }
            if (addresses.cuda)
            {
                cuda_.emplace(declare(address_key(Address::Cuda)));
            }
        }
        if (qos.durability == kTransientLocal)
        {
            // the parts of zenoh-ext's AdvancedPublisher (cache, publisher detection) that a late subscriber uses
            // (ros.hpp): its liveliness token and the cache's queryable, both <key>/@adv/pub/<zid>/<id>/_
            cache_ = std::make_shared<Cache>();
            cache_->depth = static_cast<std::size_t>(std::max(qos.depth, 1));
            const std::string cache_key = entity_.key + "/@adv/pub/" + ros.zid() + "/" +
                                          std::to_string(cache_ids.fetch_add(1)) + "/_";
            const std::string data = entity_.key;
            cache_queryable_.emplace(session.declare_queryable(
                zenoh::KeyExpr(cache_key),
                [cache = cache_, data](const zenoh::Query& query) {
                    // zenoh-ext's subscriber asks with _anyke, which lets the replies carry the data key; a query
                    // without it could take none of them: not answered (dropped at once), nothing said
                    if (query.get_parameters().find("_anyke") == std::string_view::npos)
                    {
                        return;
                    }
                    decltype(cache->samples) samples;
                    {
                        std::lock_guard lock(cache->mutex);  // copied, then replied: a put is not held up
                        samples = cache->samples;
                    }
                    try
                    {
                        for (const auto& [payload, attachment] : samples)
                        {
                            zenoh::Query::ReplyOptions reply;
                            reply.attachment = zenoh::Bytes(attachment);
                            query.reply(zenoh::KeyExpr(data), zenoh::Bytes(payload), std::move(reply));
                        }
                    }
                    catch (const std::exception& e)  // the session closing: said once per publisher
                    {
                        if (not cache->said.exchange(true))
                        {
                            say(data + ": a history query not answered: " + e.what());
                        }
                    }
                },
                zenoh::closures::none));
            cache_token_.emplace(session.liveliness_declare_token(zenoh::KeyExpr(cache_key)));
        }
        if (buffered_ and cpu_)
        {
            // the topic's readers of this type and hash whose backends are not exactly {cpu}: their private address
            private_ = std::make_shared<Private>();
            const Token& t = entity_.token;
            const std::string pattern = std::string(kAdminSpace) + "/" + std::to_string(t.domain) + "/*/*/*/" +
                                        std::string(kSubscription) + "/*/*/*/" + mangle(topic) + "/" +
                                        dds_type(type_name) + "/" + *t.type_hash + "/**";
            zenoh::Session::LivelinessSubscriberOptions options;
            options.history = true;
            const std::string key = entity_.key;
            const Qos q = qos;
            readers_.emplace(session.liveliness_declare_subscriber(
                zenoh::KeyExpr(pattern),
                [state = private_, key, q, session = &session](const zenoh::Sample& sample) {
                    const std::string token_key(sample.get_keyexpr().as_string_view());
                    if (sample.get_kind() != Z_SAMPLE_KIND_PUT)
                    {
                        std::shared_ptr<zenoh::Publisher> gone;  // undeclared outside the lock
                        std::lock_guard lock(state->mutex);
                        if (const auto found = state->readers.find(token_key); found != state->readers.end())
                        {
                            gone = std::move(found->second.second);
                            state->readers.erase(found);
                        }
                        return;
                    }
                    try
                    {
                        const Token reader = Token::parse(token_key);
                        const auto backends = reader.backends_map();
                        if (not reader.backends or
                            (backends.size() == 1 and backends.contains("cpu")))  // 13 parts, or bytes on _buf_cpu
                        {
                            return;
                        }
                        const Gid g = gid(token_key);
                        zenoh::Session::PublisherOptions options;
                        options.congestion_control = congestion(q);
                        auto out = std::make_shared<zenoh::Publisher>(
                            session->declare_publisher(zenoh::KeyExpr(private_address(key, g)), std::move(options)));
                        std::lock_guard lock(state->mutex);
                        state->readers.insert_or_assign(token_key, std::make_pair(g, std::move(out)));
                    }
                    catch (const std::exception& e)  // not a token rmw_zenoh would take, or the session closing
                    {
                        say(key + ": a reader's token not taken: " + e.what());
                    }
                },
                zenoh::closures::none, std::move(options)));
        }
        token_.emplace(session.liveliness_declare_token(zenoh::KeyExpr(entity_.token_key)));
        enrolled_ = enroll_if_program_node(ros, ros_, node, entity_.gid, [this, &session, &ros](const NodeName& n) {
            renamed(session, n);
            ros.own(entity_.gid);
        });
    }

    void Publisher::renamed(zenoh::Session& session, const NodeName& node)
    {
        std::lock_guard lock(mutex_);  // put's gid
        entity_.rename(node);
        token_.reset();
        token_.emplace(session.liveliness_declare_token(zenoh::KeyExpr(entity_.token_key)));
    }

    Publisher::~Publisher()
    {
        leave(ros_, enrolled_);
        token_.reset();
        readers_.reset();
        if (private_)
        {
            std::lock_guard lock(private_->mutex);
            private_->readers.clear();
        }
        cache_token_.reset();
        cache_queryable_.reset();
        key_.reset();
        cpu_.reset();
        shm_.reset();
        cuda_.reset();
    }

    zenoh::Publisher* Publisher::out(Address address) const
    {
        const std::optional<zenoh::Publisher>* p = nullptr;
        switch (address)
        {
            case Address::Key: p = &key_; break;
            case Address::Cpu: p = &cpu_; break;
            case Address::Shm: p = &shm_; break;
            case Address::Cuda: p = &cuda_; break;
        }
        return p != nullptr and p->has_value() ? const_cast<zenoh::Publisher*>(&**p) : nullptr;
    }

    bool Publisher::matched(Address address) const
    {
        const zenoh::Publisher* p = out(address);
        if (p == nullptr)
        {
            return false;
        }
        // transient local: always, as Python's RosPublisher.matched; its samples go into the cache for subscribers
        // that come later, whoever reads now
        return (cache_ != nullptr and address == Address::Key) or matching(*p);
    }

    Address Publisher::data_address() const
    {
        return buffered_ ? Address::Cpu : Address::Key;
    }

    bool Publisher::matched() const
    {
        if (matched(data_address()))
        {
            return true;
        }
        if (private_)
        {
            std::lock_guard lock(private_->mutex);
            return not private_->readers.empty();
        }
        return false;
    }

    std::vector<Gid> Publisher::private_readers() const
    {
        std::vector<Gid> out;
        if (private_)
        {
            std::lock_guard lock(private_->mutex);
            for (const auto& [key, reader] : private_->readers)
            {
                out.push_back(reader.first);
            }
        }
        return out;
    }

    void Publisher::send(zenoh::Publisher& to, zenoh::Bytes&& payload, std::int64_t seq, const Tail& tail)
    {
        const std::int64_t now = now_ns();  // right before the put (rule 5.1.8)
        Gid gid;
        {
            std::lock_guard lock(mutex_);
            gid = entity_.gid;
        }
        std::vector<std::uint8_t> attachment = encode_attachment(seq, now, gid, tail ? tail(now) : std::string());
        zenoh::Publisher::PutOptions options;
        options.attachment = zenoh::Bytes(std::move(attachment));
        to.put(std::move(payload), std::move(options));
    }

    void Publisher::send_private(const zenoh::Bytes& payload, std::int64_t seq, const Tail& tail,
                                 const std::set<Gid>& served)
    {
        std::vector<std::shared_ptr<zenoh::Publisher>> outs;
        {
            std::lock_guard lock(private_->mutex);
            for (const auto& [key, reader] : private_->readers)
            {
                if (not served.contains(reader.first))
                {
                    outs.push_back(reader.second);
                }
            }
        }
        for (const auto& o : outs)
        {
            send(*o, payload.clone(), seq, tail);
        }
    }

    std::int64_t Publisher::Message::seq()
    {
        if (not seq_)
        {
            std::lock_guard lock(publisher_.mutex_);
            seq_ = ++publisher_.seq_;
        }
        return *seq_;
    }

    bool Publisher::Message::wants_bytes() const
    {
        if (publisher_.matched(publisher_.data_address()))
        {
            return true;
        }
        if (publisher_.private_)
        {
            std::lock_guard lock(publisher_.private_->mutex);
            for (const auto& [key, reader] : publisher_.private_->readers)
            {
                if (not served_.contains(reader.first))
                {
                    return true;
                }
            }
        }
        return false;
    }

    bool Publisher::Message::put(Address address, std::vector<std::uint8_t>&& payload, const Tail& tail)
    {
        Publisher& p = publisher_;
        zenoh::Publisher* to = p.out(address);
        const bool here = to != nullptr and p.matched(address);
        const bool privately = address == Address::Cpu and p.private_ and wants_bytes();
        if (not here and not privately)
        {
            return false;
        }
        if (p.check and (address == Address::Key or address == Address::Cpu))
        {
            p.check(payload);
        }
        const std::int64_t n = seq();
        if (p.cache_ and address == Address::Key)
        {
            // the cache keeps what a late subscriber gets: the payload and the attachment of this put
            const std::int64_t now = now_ns();
            Gid gid;
            {
                std::lock_guard lock(p.mutex_);
                gid = p.entity_.gid;
            }
            std::vector<std::uint8_t> attachment = encode_attachment(n, now, gid, tail ? tail(now) : std::string());
            {
                std::lock_guard lock(p.cache_->mutex);
                p.cache_->samples.emplace_back(payload, attachment);
                while (p.cache_->samples.size() > p.cache_->depth)
                {
                    p.cache_->samples.pop_front();
                }
            }
            zenoh::Publisher::PutOptions options;
            options.attachment = zenoh::Bytes(std::move(attachment));
            to->put(zenoh::Bytes(std::move(payload)), std::move(options));
            return true;
        }
        if (privately)
        {
            zenoh::Bytes bytes(std::move(payload));
            p.send_private(bytes, n, tail, served_);
            if (here)
            {
                p.send(*to, std::move(bytes), n, tail);
            }
            return true;
        }
        p.send(*to, zenoh::Bytes(std::move(payload)), n, tail);
        return true;
    }

    bool Publisher::Message::put(Address address, std::span<const std::uint8_t> payload, const Tail& tail)
    {
        if (not publisher_.matched(address) and not(address == Address::Cpu and publisher_.private_ and wants_bytes()))
        {
            return false;  // no copy for nobody
        }
        return put(address, std::vector<std::uint8_t>(payload.begin(), payload.end()), tail);
    }

    std::vector<std::uint8_t> Publisher::Message::attachment(const Tail& tail)
    {
        const std::int64_t n = seq();
        const std::int64_t now = now_ns();
        Gid gid;
        {
            std::lock_guard lock(publisher_.mutex_);
            gid = publisher_.entity_.gid;
        }
        return encode_attachment(n, now, gid, tail ? tail(now) : std::string());
    }

    Gid Publisher::current_gid() const
    {
        std::lock_guard lock(mutex_);
        return entity_.gid;
    }

    bool Publisher::put(std::span<const std::uint8_t> payload, const Tail& tail)
    {
        Message m = message();
        return m.put(data_address(), payload, tail);
    }

    bool Publisher::put(std::vector<std::uint8_t>&& payload, const Tail& tail)
    {
        Message m = message();
        return m.put(data_address(), std::move(payload), tail);
    }

    // ------------------------------------------------------------------------- ROS cameras as ROS names them

    bool is_topic(const std::string& name)
    {
        return not name.empty() and name.front() == '/';
    }

    std::string compressed_topic(const std::string& image_topic)
    {
        return image_topic + "/" + std::string(kCompressedTopic);
    }

    std::string compressed_depth_topic(const std::string& image_topic)
    {
        return image_topic + "/" + std::string(kCompressedDepthTopic);
    }

    std::string camera_info_topic(const std::string& image_topic)
    {
        return image_topic.substr(0, image_topic.rfind('/')) + "/" + std::string(kCameraInfoTopic);
    }

    namespace detail
    {
        std::atomic<std::int64_t> graph_declarations_dropped_until_ns{0};
    }

    struct Graph::State
    {
        mutable std::mutex mutex;
        std::map<std::string, Token> tokens;
        std::set<std::string> xblick;  // the zids of the sessions that declared a program of ours
        // the publishers' tokens (key, put) held until the query of the declarations there are has its replies
        bool history_done = false;
        bool history_new = false;  // a reply of that query made a zid known
        std::vector<std::pair<std::string, bool>> held;
        std::function<void()> changed;
        std::string own_zid;
        std::size_t before = 0, after = 0;  // a declaration key's parts around the zid
        std::mutex calling;                 // closed and the calls of changed: none once ~Graph has begun
        bool closed = false;

        // A declaration's key: its zid known as ours (called with the mutex); true when it was new.
        bool declared(const std::string& key)
        {
            if (key.size() <= before + after)
            {
                return false;
            }
            const std::string zid = key.substr(before, key.size() - before - after);
            return zid.find('/') == std::string::npos and xblick.insert(zid).second;
        }

        // A publisher's token came (put) or went (called with the mutex); true when that changed what is known.
        bool seen(const std::string& key, bool put)
        {
            if (put)
            {
                try
                {
                    tokens.insert_or_assign(key, Token::parse(key));
                }
                catch (const RosError&)
                {
                    return false;  // not a token rmw_zenoh would take
                }
                return true;
            }
            return tokens.erase(key) != 0;
        }

        void tell()
        {
            std::lock_guard lock(calling);
            if (not closed and changed)
            {
                changed();
            }
        }
    };

    Graph::Graph(zenoh::Session& session, int domain, std::function<void()> changed)
        : session_(session), state_(std::make_shared<State>())
    {
        state_->changed = std::move(changed);
        state_->own_zid = session.get_zid().to_string();
        // the declarations first (the class's comment in ros.hpp): Zenoh calls the callbacks of one link's samples
        // one after the other, and a program's declaration comes before its ROS tokens
        const std::string all = declaration_key(domain, "*");
        state_->before = all.find('*');
        state_->after = all.size() - state_->before - 1;
        zenoh::Session::LivelinessSubscriberOptions declared;
        declared.history = true;
        declarations_.emplace(session.liveliness_declare_subscriber(
            zenoh::KeyExpr(all),
            [state = state_](const zenoh::Sample& sample) {
                if (sample.get_kind() != Z_SAMPLE_KIND_PUT)
                {
                    return;  // a zid once declared stays ours: the tokens of a program that ends go in no fixed order
                }
                if (detail::graph_declarations_dropped_until_ns.load() > now_ns())
                {
                    return;  // tests only (ros.hpp)
                }
                {
                    std::lock_guard lock(state->mutex);
                    if (not state->declared(std::string(sample.get_keyexpr().as_string_view())))
                    {
                        return;
                    }
                }
                state->tell();
            },
            zenoh::closures::none, std::move(declared)));
        const std::string pattern = std::string(kAdminSpace) + "/" + std::to_string(domain) + "/*/*/*/" +
                                    std::string(kPublisher) + "/*/*/*/**";
        zenoh::Session::LivelinessSubscriberOptions options;
        options.history = true;
        subscriber_.emplace(session.liveliness_declare_subscriber(
            zenoh::KeyExpr(pattern),
            [state = state_](const zenoh::Sample& sample) {
                const std::string key(sample.get_keyexpr().as_string_view());
                const bool put = sample.get_kind() == Z_SAMPLE_KIND_PUT;
                {
                    std::lock_guard lock(state->mutex);
                    if (not state->history_done)
                    {
                        state->held.emplace_back(key, put);  // until the declarations there are known
                        return;
                    }
                    if (not state->seen(key, put))
                    {
                        return;
                    }
                }
                state->tell();
            },
            zenoh::closures::none, std::move(options)));
        // the declarations there now, asked after both subscribers exist: the publishers' tokens are held until it
        // has its replies (the class's comment in ros.hpp)
        zenoh::Session::LivelinessGetOptions history;
        history.timeout_ms = kGraphHistoryTimeoutMs;
        session.liveliness_get(
            zenoh::KeyExpr(all),
            [state = state_](const zenoh::Reply& reply) {
                if (reply.is_ok())
                {
                    const std::string key(reply.get_ok().get_keyexpr().as_string_view());
                    std::lock_guard lock(state->mutex);
                    state->history_new = state->declared(key) or state->history_new;
                }
            },
            [state = state_] {
                bool changed = false;
                {
                    std::lock_guard lock(state->mutex);
                    changed = state->history_new;
                    for (const auto& [key, put] : state->held)
                    {
                        changed = state->seen(key, put) or changed;
                    }
                    state->held.clear();
                    state->history_done = true;
                }
                if (changed)
                {
                    state->tell();
                }
            },
            std::move(history));
    }

    Graph::~Graph()
    {
        {
            std::lock_guard lock(state_->calling);  // a call of changed under way ends first
            state_->closed = true;
        }
        subscriber_.reset();
        declarations_.reset();
    }

    std::vector<Token> Graph::publishers(const std::optional<std::string>& topic) const
    {
        std::lock_guard lock(state_->mutex);
        std::vector<Token> out;
        for (const auto& [key, t] : state_->tokens)
        {
            if ((not topic or t.topic == *topic) and t.zid != state_->own_zid)
            {
                out.push_back(t);
            }
        }
        return out;
    }

    bool Graph::by_xblick(const std::string& zid) const
    {
        std::lock_guard lock(state_->mutex);
        return state_->xblick.count(zid) != 0;
    }

    // ------------------------------------------------------------------------------------------- GpuLink

    namespace
    {
        // <key>/_buf/<gid in hex>: where a Lyrical publisher sends to one buffer-aware subscription
        std::string buffer_key(const std::string& key, const std::array<std::uint8_t, 16>& gid)
        {
            static const char* digits = "0123456789abcdef";
            std::string out = key + "/_buf/";
            for (const std::uint8_t b : gid)
            {
                out += digits[b >> 4];
                out += digits[b & 15];
            }
            return out;
        }
    }  // namespace

    struct GpuLink::State
    {
        State(const std::string& topic, int device, std::string socket_dir, std::string shm_dir)
            : link(topic, device, std::move(socket_dir), std::move(shm_dir))
        {
        }
        ros_cuda::Link link;
        std::mutex mutex;  // outs
        std::map<std::string, std::shared_ptr<zenoh::Publisher>> outs;  // buffer key -> its publisher
        std::string key;  // the publisher's data key
    };

    GpuLink::GpuLink(zenoh::Session& session, Publisher& publisher, int device, std::optional<std::string> socket_dir,
                     std::optional<std::string> shm_dir)
        : session_(session), publisher_(publisher)
    {
        if (publisher.type_name() != "sensor_msgs/msg/Image")
        {
            throw RosError(publisher.type_name() + ": the GPU link carries sensor_msgs/msg/Image");
        }
        try
        {
            state_ = std::make_shared<State>(publisher.topic(), device,
                                             socket_dir.value_or(ros_cuda::socket_dir_from_environment()),
                                             shm_dir.value_or(ros_cuda::shm_dir_from_environment()));
        }
        catch (const std::invalid_argument& error)
        {
            throw RosError(error.what());
        }
        state_->key = publisher.key();
        const Token& token = publisher.entity().token;
        const std::string pattern = std::string(kAdminSpace) + "/" + std::to_string(token.domain) + "/*/*/*/" +
                                    std::string(kSubscription) + "/*/*/*/" + mangle(publisher.topic()) + "/" +
                                    dds_type(publisher.type_name()) + "/" + *token.type_hash + "/**";
        zenoh::Session::LivelinessSubscriberOptions options;
        options.history = true;
        std::weak_ptr<State> weak = state_;
        tokens_.emplace(session.liveliness_declare_subscriber(
            zenoh::KeyExpr(pattern),
            [weak](const zenoh::Sample& sample) {
                const std::shared_ptr<State> state = weak.lock();
                if (not state)
                {
                    return;
                }
                const std::string key(sample.get_keyexpr().as_string_view());
                if (sample.get_kind() != Z_SAMPLE_KIND_PUT)
                {
                    if (const auto gid = state->link.remove(key))
                    {
                        std::shared_ptr<zenoh::Publisher> gone;
                        {
                            std::lock_guard lock(state->mutex);
                            const auto found = state->outs.find(buffer_key(state->key, *gid));
                            if (found != state->outs.end())
                            {
                                gone = std::move(found->second);
                                state->outs.erase(found);
                            }
                        }
                    }
                    return;
                }
                try
                {
                    const Token t = Token::parse(key);
                    ros_cuda::Reader reader;
                    reader.gid = gid(key);
                    reader.backends = t.backends;
                    const Qos qos = t.qos.value_or(Qos{});
                    reader.keep_all = qos.history == kKeepAll;
                    reader.depth = qos.depth;
                    reader.node = t.fully_qualified_node();
                    state->link.add(key, reader);
                }
                catch (const RosError&)
                {
                    // not a token rmw_zenoh would take: no reader
                }
            },
            zenoh::closures::none, std::move(options)));
    }

    GpuLink::~GpuLink()
    {
        tokens_.reset();
        std::lock_guard lock(state_->mutex);
        state_->outs.clear();
    }

    std::string GpuLink::buf_key(const std::array<std::uint8_t, 16>& gid) const
    {
        return buffer_key(state_->key, gid);
    }

    std::shared_ptr<zenoh::Publisher> GpuLink::out(const std::string& key)
    {
        std::lock_guard lock(state_->mutex);
        std::shared_ptr<zenoh::Publisher>& found = state_->outs[key];
        if (not found)
        {
            zenoh::Session::PublisherOptions options;
            options.congestion_control = congestion(publisher_.qos());
            found = std::make_shared<zenoh::Publisher>(
                session_.declare_publisher(zenoh::KeyExpr(key), std::move(options)));
        }
        return found;  // shared: a token that goes meanwhile drops only the map's
    }

    void GpuLink::say_notes()
    {
        for (const ros_cuda::Note& note : state_->link.notes())
        {
            say(note.text);
        }
    }

    std::optional<ros_cuda::Plan> GpuLink::plan()
    {
        std::optional<ros_cuda::Plan> plan = state_->link.plan();
        say_notes();
        return plan;
    }

    std::vector<std::string> GpuLink::send_gpu(const ros_cuda::Plan& plan, CudaRingWriter& ring, std::uint32_t slot,
                                               std::uint64_t nbytes, const ros_cuda::ImageHeader& header,
                                               Publisher::Message& message, const Publisher::Tail& tail)
    {
        auto messages = state_->link.gpu_messages(plan, ring, slot, nbytes, header);
        say_notes();
        std::vector<std::string> sent;
        for (auto& [gid, payload] : messages)
        {
            const std::string key = buf_key(gid);
            zenoh::Publisher::PutOptions options;
            options.attachment = zenoh::Bytes(message.attachment(tail));
            out(key)->put(zenoh::Bytes(std::move(payload)), std::move(options));
            message.served(gid);
            sent.push_back(key);
        }
        return sent;
    }

    ros_cuda::LinkStats GpuLink::stats() const
    {
        return state_->link.stats();
    }

    // What a subscription's callbacks share (Zenoh's threads may still call them while it goes): the reader's
    // callback, and closed, set first by ~Subscriber.
    struct Subscriber::State
    {
        Callback callback;
        GpuCallback gpu_callback;
        std::shared_ptr<ros_cuda::Receiver> receiver;  // with a cuda_device
        std::string topic;
        std::string hash;  // this reader's type hash
        std::string type_name;
        int domain = 0;
        bool strict = false;
        bool command = false;  // a command topic (commanding): a publisher of another hash is refused, not a stop
        std::atomic<std::uint64_t> refused{0};  // command samples refused (another hash, no object of ours)
        // a command topic (spec 9.10): this reader's session, the deadline's limit ahead, and under `mutex` the
        // callback of a refusal, the last count taken per publisher gid and the topic's publishers by their tokens
        std::string zid;
        std::atomic<std::int64_t> max_ahead{kTopicCommandMaxAheadNs};
        std::function<void(const std::string&)> on_refused;
        std::function<void(const Gid&)> on_gone;  // on_publisher_gone's listener
        // per publisher gid its chains (start, the last count taken), the least recently taken first, at most
        // kMaxStarts; its refusals (count, last case, when: the order of the last refusals); all go with its token
        std::map<Gid, std::vector<std::pair<std::string, std::int64_t>>> counts;
        struct Refusals
        {
            std::uint64_t count = 0;
            std::string kase;
            std::uint64_t order = 0;
        };
        std::map<Gid, Refusals> refusals;
        std::uint64_t refusal_order = 0;
        Refusals unannounced;  // the refusals of gids that no publisher token names: one total (spec 9.10.6)
        std::map<Gid, std::chrono::steady_clock::time_point> taken_at;  // when a command of the gid was last taken
        std::optional<std::string> stopped;  // why the reader takes no more commands (stop_commands)
        // the publisher this reader holds (spec 9.10.3, hold()) and when a command of it last took effect (command
        // clock); every other publisher's commands are refused kTopicBusy meanwhile
        std::optional<Gid> holder;
        std::int64_t held_ns = 0;
        std::map<Gid, std::pair<std::string, std::string>> announced;  // gid -> (zid, fully qualified node)
        std::map<std::string, Gid> announced_keys;
        // the announced gids in the order their first token came (kPublishersKey: the last announced first); a gid
        // keeps its place while one of its tokens stays (Python's insertion-ordered dict)
        std::map<Gid, std::uint64_t> announced_at;
        std::map<std::uint64_t, Gid> announced_order;
        std::uint64_t announce_count = 0;
        std::set<std::pair<std::string, Gid>> said_case;
        bool said_full = false;  // kMaxSaid reached: further ones counted without a line
        std::atomic<bool> warned{false};
        std::atomic<bool> closed{false};
        std::atomic<bool> failed{false};
        zenoh::Session* session = nullptr;
        std::mutex token_mutex;  // token, token_key
        std::optional<zenoh::LivelinessToken> token;
        std::string token_key;
        mutable std::mutex mutex;  // error, said
        std::exception_ptr error;
        std::set<Gid> said_hash, said_tail, said_refused, said_refused_hash;

        // The subscription's token declared (again: it goes and comes, and the publishers discover it anew).
        void announce()
        {
            std::lock_guard lock(token_mutex);
            if (closed.load() or session == nullptr)
            {
                return;
            }
            token.reset();
            token.emplace(session->liveliness_declare_token(zenoh::KeyExpr(token_key)));
        }

        // The receiver's look at the registry, and its lines.
        void refresh()
        {
            receiver->refresh();
            say_notes();
        }

        void say_notes()
        {
            for (const ros_cuda::Note& note : receiver->notes())
            {
                say(note.text);
            }
        }

        // What was said once, at most kMaxSaid entries in all (a line each; later ones counted without a line).
        // Under `mutex`.
        bool room_to_say()
        {
            const std::size_t said = said_case.size() + said_hash.size() + said_tail.size() + said_refused.size() +
                                     said_refused_hash.size();
            if (said < kMaxSaid)
            {
                return true;
            }
            if (not said_full)
            {
                said_full = true;
                say(topic + ": " + std::to_string(kMaxSaid) + " publishers and cases were said once already; the "
                            "refusals of further ones are counted without a line");
            }
            return false;
        }

        bool first(std::set<Gid>& said_of, const Gid& gid)
        {
            std::lock_guard lock(mutex);
            if (said_of.count(gid) or not room_to_say())
            {
                return false;
            }
            return said_of.insert(gid).second;
        }

        std::size_t said_size() const
        {
            std::lock_guard lock(mutex);
            return said_case.size() + said_hash.size() + said_tail.size() + said_refused.size() +
                   said_refused_hash.size();
        }

        // A refusal of an announced publisher's command in its refusals (the controller's status). Under `mutex`.
        void count_refusal(const Gid& gid, const std::string& kase)
        {
            if (not announced.count(gid))
            {
                ++unannounced.count;
                unannounced.kase = kase;
                return;
            }
            Refusals& r = refusals[gid];
            ++r.count;
            r.kase = kase;
            r.order = ++refusal_order;
        }

        static std::string hex_of(const Gid& gid)
        {
            std::string hex;
            for (const std::uint8_t b : gid)
            {
                hex += "0123456789abcdef"[b >> 4];
                hex += "0123456789abcdef"[b & 15];
            }
            return hex;
        }

        // A refused command counted (also in its publisher's refusals: `kase` not empty), and told to on_refused.
        void refused_one(const std::string& reason, const Gid* gid = nullptr, const std::string& kase = {})
        {
            ++refused;
            std::function<void(const std::string&)> callback;
            {
                std::lock_guard lock(mutex);
                callback = on_refused;
                if (gid != nullptr and not kase.empty())
                {
                    count_refusal(*gid, kase);
                }
            }
            if (callback)
            {
                callback(reason);
            }
        }

        // A command refused by a rule of spec 9.10.4: one line per publisher and case, every one counted.
        void refuse_command(const std::string& kase, const Gid& gid, const std::string& reason)
        {
            std::string node;
            bool say_it = false;
            {
                std::lock_guard lock(mutex);
                const auto it = announced.find(gid);
                node = it == announced.end() ? "" : ", node " + it->second.second;
                say_it = not said_case.count({kase, gid}) and room_to_say() and said_case.insert({kase, gid}).second;
            }
            if (say_it)
            {
                say(topic + ": a command of publisher " + hex_of(gid) + node + " refused (" + kase + "): " + reason +
                    "; its later ones of this case are refused without a line");
            }
            refused_one(topic + ": a command refused (" + kase + ", publisher " + hex_of(gid).substr(0, 8) +
                            "): " + reason,
                        &gid, kase);
        }

        // The checks of a command sample's object (spec 9.10.4) but the late one before the effect: its object, or
        // empty when it was refused (said and counted).
        std::optional<CommandAttachment> command_of(const Attachment& attachment)
        {
            const Gid& gid = attachment.gid;
            std::optional<std::string> stop;
            {
                std::lock_guard lock(mutex);
                stop = stopped;
            }
            if (stop)
            {
                refuse_command(std::string(kTopicStopped), gid, "this reader takes no more commands: " + *stop);
                return std::nullopt;
            }
            CommandAttachment c;
            std::optional<CommandRefusal> refusal = check_topic_command(attachment.tail, zid, c);
            if (not refusal)
            {
                std::lock_guard lock(mutex);
                const auto it = announced.find(gid);
                if (it == announced.end())
                {
                    refusal = CommandRefusal{std::string(kTopicUnknownPublisher),
                                             "no publisher token of this topic in ROS's graph has its gid (a raw "
                                             "Zenoh put, or a publisher not announced yet)"};
                }
                else if (it->second.first != *c.zid)
                {
                    refusal = CommandRefusal{std::string(kTopicUnknownPublisher),
                                             "its object names session " + *c.zid + ", its publisher's token session " +
                                                 it->second.first};
                }
            }
            if (not refusal)
            {
                refusal = topic_command_late(*c.deadline_ns, command_clock_ns(), max_ahead.load());
            }
            if (not refusal)
            {
                refusal = take_count(gid, *c.start, *c.count);
            }
            if (refusal and refusal->schema == kTopicPlain)
            {
                // an option to accept such commands: GitHub issue #52 of xblick/xblick (accepts_plain_command)
                if (first(said_refused, gid))
                {
                    say(topic + ": a command without xblick's part of the attachment (a stock ROS node's, "
                                "ros2 topic pub's) refused; its later ones are refused without a line");
                }
                refused_one(topic + ": a command without xblick's part of the attachment", &gid,
                            std::string(kTopicPlain));
                return std::nullopt;
            }
            if (refusal)
            {
                refuse_command(refusal->schema, gid, refusal->reason);
                return std::nullopt;
            }
            return c;
        }

        // kTopicBusy while the reader holds another publisher (spec 9.10.3), else none. Under `mutex`.
        std::optional<CommandRefusal> busy_for(const Gid& gid, std::int64_t now) const
        {
            if (not holder or *holder == gid or now - held_ns > kCommandHoldNs)
            {
                return std::nullopt;
            }
            const auto it = announced.find(*holder);
            const std::string node = it == announced.end() ? "" : ", node " + it->second.second;
            return CommandRefusal{std::string(kTopicBusy),
                                  "this reader takes the commands of publisher " + hex_of(*holder) + node +
                                      ": one publisher at a time, until its token goes or no command of it takes "
                                      "effect for " +
                                      std::to_string(kCommandHoldNs / 1000000000) + " s"};
        }

        // Subscriber::hold. TODO(David): whether a reader option permits several named senders at once (now: one
        // publisher at a time).
        bool hold(const Gid& gid)
        {
            std::optional<CommandRefusal> refusal;
            std::optional<Gid> took_over;
            {
                std::lock_guard lock(mutex);
                const std::int64_t now = command_clock_ns();
                refusal = busy_for(gid, now);
                if (not refusal and not announced.count(gid))  // its token went: it must not act beside a holder
                {
                    refusal = CommandRefusal{std::string(kTopicUnknownPublisher),
                                             "its publisher's token went before its effect"};
                }
                if (not refusal)
                {
                    if (not holder or *holder != gid)  // the first publisher, or one after a hold that ended
                    {
                        took_over = holder;
                        holder = gid;
                    }
                    held_ns = now;
                }
            }
            if (refusal)
            {
                refuse_command(refusal->schema, gid, refusal->reason);
                return false;
            }
            if (took_over)
            {
                say(topic + ": this reader now takes the commands of publisher " + hex_of(gid) + "; publisher " +
                    hex_of(*took_over) + ", which it held, had no command take effect for " +
                    std::to_string(kCommandHoldNs / 1000000000) + " s, and its later commands are refused busy (spec "
                    "9.10.3)");
            }
            return true;
        }

        // The count check of spec 9.10.4, and the count stored when it passes, under one lock with a look at the
        // token (one that went since the publisher check leaves nothing behind): the first count of a chain (gid,
        // start) is taken, a later one must be above the chain's last and at most kTopicMaxCountStep above it. Before
        // the count, kTopicBusy while the reader holds another publisher; the hold itself is given by hold(), right
        // before the effect.
        std::optional<CommandRefusal> take_count(const Gid& gid, const std::string& start, std::int64_t count)
        {
            std::lock_guard lock(mutex);
            if (not announced.count(gid))
            {
                return CommandRefusal{std::string(kTopicUnknownPublisher),
                                      "its publisher's token went while it was checked"};
            }
            if (auto busy = busy_for(gid, command_clock_ns()))
            {
                return busy;
            }
            auto& chains = counts[gid];
            const auto it = std::find_if(chains.begin(), chains.end(), [&](const auto& c) { return c.first == start; });
            if (it != chains.end())
            {
                const std::int64_t last = it->second;
                if (count <= last)
                {
                    return CommandRefusal{std::string(kTopicCount), "its count " + std::to_string(count) +
                                                                        " does not advance (last taken " +
                                                                        std::to_string(last) + ", start " + start +
                                                                        ")"};
                }
                if (count - last > kTopicMaxCountStep)  // last >= 1, count > last: no overflow
                {
                    return CommandRefusal{std::string(kTopicCount),
                                          "its count " + std::to_string(count) + " jumps more than " +
                                              std::to_string(kTopicMaxCountStep) + " above the last taken, " +
                                              std::to_string(last) + " (start " + start +
                                              "): no sender drops that many"};
                }
                chains.erase(it);
            }
            chains.emplace_back(start, count);  // the most recently taken last
            taken_at[gid] = std::chrono::steady_clock::now();
            if (chains.size() > kMaxStarts)
            {
                chains.erase(chains.begin());
            }
            return std::nullopt;
        }

        // A publisher token of the command topic came or went: its gid known, or forgotten with its chains, its
        // refusals and what was said of it.
        void on_publisher(const zenoh::Sample& sample)
        {
            const std::string key(sample.get_keyexpr().as_string_view());
            if (sample.get_kind() != Z_SAMPLE_KIND_PUT)
            {
                std::function<void(const Gid&)> listener;
                Gid g{};
                {
                    std::lock_guard lock(mutex);
                    const auto it = announced_keys.find(key);
                    if (it == announced_keys.end())
                    {
                        return;
                    }
                    g = it->second;
                    announced_keys.erase(it);
                    for (const auto& [k, other] : announced_keys)
                    {
                        if (other == g)
                        {
                            return;  // another token of the same gid stays
                        }
                    }
                    announced.erase(g);
                    if (const auto at = announced_at.find(g); at != announced_at.end())
                    {
                        announced_order.erase(at->second);
                        announced_at.erase(at);
                    }
                    counts.erase(g);
                    refusals.erase(g);
                    taken_at.erase(g);
                    if (holder and *holder == g)  // the hold ends with the holder's token (spec 9.10.4 rule 3)
                    {
                        holder.reset();
                    }
                    for (auto said = said_case.begin(); said != said_case.end();)
                    {
                        said = said->second == g ? said_case.erase(said) : std::next(said);
                    }
                    for (std::set<Gid>* said_of : {&said_hash, &said_tail, &said_refused, &said_refused_hash})
                    {
                        said_of->erase(g);
                    }
                    listener = on_gone;
                }
                if (listener)
                {
                    listener(g);  // outside the lock: it may take its owner's
                }
                return;
            }
            std::lock_guard lock(mutex);
            try
            {
                const Token t = Token::parse(key);
                const Gid g = ros::gid(key);
                announced_keys[key] = g;
                announced[g] = {t.zid, t.fully_qualified_node()};
                if (announced_at.emplace(g, announce_count).second)  // a gid announced again keeps its place
                {
                    announced_order.emplace(announce_count++, g);
                }
            }
            catch (const RosError&)
            {
            }
        }

        void fail(std::exception_ptr e)
        {
            std::lock_guard lock(mutex);
            if (not error)
            {
                error = std::move(e);
            }
            failed.store(true);
        }

        // One line about a publisher of another hash, naming its node when its token is known (rule 12.4): the
        // publisher tokens of that hash asked once, the line said when the query ends.
        void say_other_hash(const std::string& theirs, const Gid& gid, bool stopped)
        {
            const std::string line = topic + ": a publisher sends type hash " + theirs + ", this reader of " +
                                     type_name + " has " + hash +
                                     (stopped ? "; the reader stops (strict: --strict-hash, a command topic)"
                                              : "; its samples are decoded as this reader's type");
            if (session == nullptr)
            {
                say(line);
                return;
            }
            struct Found
            {
                std::mutex mutex;
                std::string node;
            };
            auto found = std::make_shared<Found>();
            try
            {
                session->liveliness_get(
                    zenoh::KeyExpr(std::string(kAdminSpace) + "/" + std::to_string(domain) + "/*/*/*/" +
                                   std::string(kPublisher) + "/*/*/*/" + mangle(topic) + "/" + dds_type(type_name) +
                                   "/" + theirs + "/**"),
                    [found, gid](const zenoh::Reply& reply) {
                        if (not reply.is_ok())
                        {
                            return;
                        }
                        const std::string key(reply.get_ok().get_keyexpr().as_string_view());
                        if (ros::gid(key) == gid)
                        {
                            try
                            {
                                const Token t = Token::parse(key);
                                std::lock_guard lock(found->mutex);
                                found->node = t.fully_qualified_node();
                            }
                            catch (const RosError&)
                            {
                            }
                        }
                    },
                    [found, line] {
                        std::lock_guard lock(found->mutex);
                        say(found->node.empty() ? line : line + " (publisher node " + found->node + ")");
                    });
            }
            catch (const std::exception&)  // the session closing
            {
                say(line);
            }
        }

        // A sample of the topic or of a publisher's history (rules 5.3 and 12): to the callback, else dropped with
        // one line.
        void take(const zenoh::Sample& sample)
        {
            if (closed.load() or failed.load())
            {
                return;
            }
            try
            {
                const auto a = sample.get_attachment();
                Received r;
                try
                {
                    if (not a)
                    {
                        throw RosError("no attachment");
                    }
                    r.attachment = decode_attachment(a->get().as_vector());
                }
                catch (const RosError& error)
                {
                    if (not warned.exchange(true))
                    {
                        say(topic + ": a sample dropped, as ROS drops it: " + error.what());
                    }
                    return;
                }
                r.key = std::string(sample.get_keyexpr().as_string_view());
                r.hash = hash_in_key(r.key);
                r.other_hash = r.hash != hash;  // a key without a hash is foreign too, as in Python
                const Gid& gid = r.attachment.gid;
                if (r.other_hash)
                {
                    if (command)  // rule 12.8: that publisher's commands refused, the others' still taken
                    {
                        if (first(said_refused_hash, gid))
                        {
                            say(topic + ": a publisher (" + hex_of(gid) + ") sends type hash " + r.hash +
                                ", this command reader of " + type_name + " has " + hash +
                                ": its commands are refused, those of other publishers are taken");
                        }
                        refused_one(topic + ": a command of another type (type hash " + r.hash + " there, " + hash +
                                        " here, publisher " + hex_of(gid).substr(0, 8) + ")",
                                    &gid, std::string(kTopicOtherHash));
                        return;
                    }
                    if (strict)
                    {
                        fail(std::make_exception_ptr(ProtocolError(
                            topic + ": a publisher sends type hash " + r.hash + ", this reader of " + type_name +
                            " has " + hash + " and is strict (--strict-hash, a command topic): it stopped")));
                        say_other_hash(r.hash, gid, true);
                        return;
                    }
                    if (first(said_hash, gid))
                    {
                        say_other_hash(r.hash, gid, false);
                    }
                }
                if (command and not accepts_plain_command())  // spec 9.9.3, 9.10: the one check of a command
                {
                    r.command = command_of(r.attachment);
                    if (not r.command)
                    {
                        return;
                    }
                }
                else if (not r.attachment.tail.empty() and not tail_is_frame(r.attachment.tail))
                {
                    if (first(said_tail, gid))
                    {
                        say(topic + ": a publisher's attachment has " + std::to_string(r.attachment.tail.size()) +
                            " bytes after ROS's 33 that are not ours; its samples are taken without them");
                    }
                    r.attachment.tail.clear();
                }

                try
                {
                    if (receiver)
                    {
                        refresh();  // cheap once every publisher is decided
                        gpu_callback(sample.get_payload().as_vector(), r, receiver);
                    }
                    else
                    {
                        callback(sample.get_payload().as_vector(), r);
                    }
                }
                catch (const std::exception& e)
                {
                    if (not r.other_hash)
                    {
                        throw;  // the same hash: one line, and it goes on (rule 12.5)
                    }
                    fail(std::make_exception_ptr(
                        ProtocolError(topic + ": a sample of type hash " + r.hash + " does not decode as this "
                                      "reader's " + type_name + " (" + hash + "): " + e.what())));
                    say(topic + ": a sample of type hash " + r.hash + " does not decode as " + type_name + " (" +
                        hash + "), the reader stops: " + e.what());
                }
            }
            catch (const std::exception& e)  // a bad sample must not end the subscription
            {
                say(topic + ": a sample its reader could not take: " + e.what());
            }
        }
    };

    namespace
    {
        bool strict_of(const Ros& ros, const std::string& topic, std::optional<bool> strict)
        {
            return commanding(topic) or strict.value_or(ros.strict_hash());  // rule 12.8: commands always
        }
    }

    Subscriber::Subscriber(zenoh::Session& session, Ros& ros, const NodeName& node, const std::string& topic,
                           const std::string& type_name, Callback callback, const Qos& qos, Reads reads,
                           std::optional<bool> strict)
        : entity_(ros, node, kSubscription, topic, type_name, qos, ros.next_id()), state_(std::make_shared<State>())
    {
        state_->callback = std::move(callback);
        state_->topic = topic;
        state_->type_name = type_name;
        state_->hash = *entity_.token.type_hash;
        state_->domain = ros.domain();
        state_->strict = strict_of(ros, topic, strict);
        state_->command = commanding(topic);
        state_->zid = session.get_zid().to_string();
        if (reads != Reads::Bytes and not entity_.token.backends)
        {
            throw RosError(topic + ": " + type_name + " has no ring notes (no buffer type, or transient local)");
        }
        if (state_->command)
        {
            watch_publishers(session);
        }
        declare(session, ros, node, reads);
    }

    Subscriber::Subscriber(zenoh::Session& session, Ros& ros, const NodeName& node, const std::string& topic,
                           const std::string& type_name, GpuCallback gpu_callback, int cuda_device,
                           const std::vector<Token>& publishers, const Qos& qos, std::optional<bool> strict)
        : entity_(ros, node, kSubscription, topic, type_name, qos, ros.next_id(), std::string(kCudaBackends)),
          state_(std::make_shared<State>())
    {
        if (type_name != "sensor_msgs/msg/Image")
        {
            throw RosError(type_name + ": CUDA buffers come in sensor_msgs/msg/Image");
        }
        if (qos.durability == kTransientLocal)
        {
            throw RosError(topic + ": CUDA buffers come to volatile subscriptions only");
        }
        state_->gpu_callback = std::move(gpu_callback);
        state_->topic = topic;
        state_->type_name = type_name;
        state_->hash = *entity_.token.type_hash;
        state_->domain = ros.domain();
        state_->strict = strict_of(ros, topic, strict);
        state_->command = commanding(topic);
        try
        {
            state_->receiver = std::make_shared<ros_cuda::Receiver>(topic, cuda_device,
                                                                    ros_cuda::shm_dir_from_environment(), entity_.gid);
        }
        catch (const std::invalid_argument& error)
        {
            throw RosError(error.what());
        }
        // entered in the registry for the publishers known now, before the token: a publisher decides once, when it
        // discovers the subscription (ros_cuda.hpp)
        for (const Token& known : publishers)
        {
            if (known.topic == topic and known.type_name == type_name)
            {
                const std::string key = known.key();
                state_->receiver->add_publisher(key, gid(key), known.fully_qualified_node());
            }
        }
        state_->receiver->enter();
        state_->say_notes();
        state_->zid = session.get_zid().to_string();
        if (state_->command)
        {
            watch_publishers(session);
        }
        declare(session, ros, node, Reads::Bytes);
        // the topic's publishers (their tokens): decided by the receiver from the backend's registry
        const Token& t = entity_.token;
        const std::string pattern = std::string(kAdminSpace) + "/" + std::to_string(t.domain) + "/*/*/*/" +
                                    std::string(kPublisher) + "/*/*/*/" + mangle(topic) + "/" + dds_type(type_name) +
                                    "/" + *t.type_hash + "/**";
        zenoh::Session::LivelinessSubscriberOptions options;
        options.history = true;
        std::weak_ptr<State> weak = state_;
        publishers_.emplace(session.liveliness_declare_subscriber(
            zenoh::KeyExpr(pattern),
            [weak](const zenoh::Sample& sample) {
                const std::shared_ptr<State> state = weak.lock();
                if (not state or state->closed.load())
                {
                    return;
                }
                const std::string key(sample.get_keyexpr().as_string_view());
                try
                {
                    if (sample.get_kind() != Z_SAMPLE_KIND_PUT)
                    {
                        state->receiver->remove_publisher(key);
                        return;
                    }
                    const Token publisher = Token::parse(key);
                    state->receiver->add_publisher(key, gid(key), publisher.fully_qualified_node());
                    state->refresh();
                }
                catch (const std::exception& e)  // not a token rmw_zenoh would take, or the registry: nothing escapes
                {
                    say(state->topic + ": a ROS publisher's token not taken: " + e.what());
                }
            },
            zenoh::closures::none, std::move(options)));
    }

    std::shared_ptr<ros_cuda::Receiver> Subscriber::receiver() const
    {
        return state_->receiver;
    }

    bool Subscriber::strict() const
    {
        return state_->strict;
    }

    std::uint64_t Subscriber::refused() const
    {
        return state_->refused.load();
    }

    void Subscriber::on_refused(std::function<void(const std::string&)> callback)
    {
        std::lock_guard lock(state_->mutex);
        state_->on_refused = std::move(callback);
    }

    void Subscriber::max_ahead_ns(std::int64_t ns)
    {
        if (ns <= 0)
        {
            throw RosError(state_->topic + ": a command's deadline limit ahead is above 0, not " + std::to_string(ns));
        }
        state_->max_ahead.store(ns);
    }

    std::int64_t Subscriber::max_ahead_ns() const
    {
        return state_->max_ahead.load();
    }

    void Subscriber::note_refused(const Gid& gid, const std::string& kase)
    {
        std::lock_guard lock(state_->mutex);
        state_->count_refusal(gid, kase);
    }

    bool Subscriber::hold(const Gid& gid)
    {
        return state_->hold(gid);
    }

    void Subscriber::on_publisher_gone(std::function<void(const Gid&)> listener)
    {
        std::lock_guard lock(state_->mutex);
        state_->on_gone = std::move(listener);
    }

    void Subscriber::stop_commands(const std::string& why)
    {
        {
            std::lock_guard lock(state_->mutex);
            if (state_->stopped)
            {
                return;
            }
            state_->stopped = why;
        }
        say(state_->topic + ": this reader takes no more commands: " + why);
    }

    std::optional<std::string> Subscriber::stopped() const
    {
        std::lock_guard lock(state_->mutex);
        return state_->stopped;
    }

    std::vector<std::pair<std::string, std::string>> Subscriber::status_values() const
    {
        std::lock_guard lock(state_->mutex);
        // at most kMaxStatusPublishers: first the gids with a command taken within kRecentTaken (a flood of other gids
        // cannot push a working sender's entry out), then those refused last
        const auto now = std::chrono::steady_clock::now();
        std::vector<std::pair<Gid, State::Refusals>> recent, others;
        for (const auto& entry : state_->refusals)
        {
            const auto it = state_->taken_at.find(entry.first);
            (it != state_->taken_at.end() and now - it->second <= kRecentTaken ? recent : others).push_back(entry);
        }
        const auto by_order = [](const auto& a, const auto& b) { return a.second.order < b.second.order; };
        std::sort(recent.begin(), recent.end(), by_order);
        std::sort(others.begin(), others.end(), by_order);
        if (recent.size() > kMaxStatusPublishers)
        {
            recent.erase(recent.begin(), recent.end() - static_cast<std::ptrdiff_t>(kMaxStatusPublishers));
        }
        const std::size_t room = kMaxStatusPublishers - recent.size();
        if (others.size() > room)
        {
            others.erase(others.begin(), others.end() - static_cast<std::ptrdiff_t>(room));
        }
        std::vector<std::pair<std::string, std::string>> values;
        for (const auto* chosen : {&others, &recent})
        {
            for (const auto& [gid, r] : *chosen)
            {
                values.emplace_back(std::string(kRefusedPrefix) + State::hex_of(gid),
                                    std::to_string(r.count) + " " + r.kase);
            }
        }
        // the publishers it knows, the last announced first, at most kMaxStatusPublishers (a sender waits until its
        // own gid is there, CommandSender::ready)
        std::string known;
        std::size_t named = 0;
        for (auto it = state_->announced_order.rbegin();
             it != state_->announced_order.rend() and named < kMaxStatusPublishers; ++it, ++named)
        {
            known += (known.empty() ? "" : " ") + State::hex_of(it->second);
        }
        values.emplace_back(std::string(kPublishersKey), std::move(known));
        if (state_->unannounced.count > 0)
        {
            values.emplace_back(std::string(kRefusedUnannouncedKey),
                                std::to_string(state_->unannounced.count) + " " + state_->unannounced.kase);
        }
        if (state_->stopped)
        {
            values.emplace_back(std::string(kStoppedKey), *state_->stopped);
        }
        return values;
    }

    std::map<Gid, std::pair<std::uint64_t, std::string>> Subscriber::refusals() const
    {
        std::lock_guard lock(state_->mutex);
        std::map<Gid, std::pair<std::uint64_t, std::string>> out;
        for (const auto& [gid, r] : state_->refusals)
        {
            out[gid] = {r.count, r.kase};
        }
        return out;
    }

    std::size_t Subscriber::said() const
    {
        return state_->said_size();
    }

    void Subscriber::watch_publishers(zenoh::Session& session)
    {
        // in Zenoh's thread, as the samples: a token is known when it comes, before the publisher's first command
        // (rule 4.11)
        const std::string pattern = std::string(kAdminSpace) + "/" + std::to_string(state_->domain) + "/*/*/*/" +
                                    std::string(kPublisher) + "/*/*/*/" + mangle(state_->topic) + "/**";
        zenoh::Session::LivelinessSubscriberOptions options;
        options.history = true;
        std::weak_ptr<State> weak = state_;
        command_publishers_.emplace(session.liveliness_declare_subscriber(
            zenoh::KeyExpr(pattern),
            [weak](const zenoh::Sample& sample) {
                const std::shared_ptr<State> state = weak.lock();
                if (state and not state->closed.load())
                {
                    state->on_publisher(sample);
                }
            },
            zenoh::closures::none, std::move(options)));
    }

    std::optional<CommandRefusal> command_late(const Received& received, std::int64_t max_ahead_ns)
    {
        if (not received.command or not received.command->deadline_ns)
        {
            return std::nullopt;
        }
        return topic_command_late(*received.command->deadline_ns, command_clock_ns(), max_ahead_ns);
    }

    std::exception_ptr Subscriber::error() const
    {
        std::lock_guard lock(state_->mutex);
        return state_->error;
    }

    void Subscriber::fail(std::exception_ptr error)
    {
        state_->fail(std::move(error));
    }

    void Subscriber::declare(zenoh::Session& session, Ros& ros, const NodeName& node, Reads reads)
    {
        const Qos& qos = *entity_.token.qos;
        const std::shared_ptr<State> state = state_;
        const auto subscribe = [&](const std::string& key) {
            subscribers_.push_back(session.declare_subscriber(
                zenoh::KeyExpr(key), [state](const zenoh::Sample& sample) { state->take(sample); },
                zenoh::closures::none));
        };
        if (qos.durability == kTransientLocal)
        {
            subscribe(entity_.key);  // the exact key (rule 3.6)
            // the history of every publisher of the topic with zenoh-ext's publication cache (rmw_zenoh's
            // transient-local publishers, and ours): each one's liveliness token <key>/@adv/pub/<zid>/<id>/<meta>,
            // those there now and those that come later, and a query of that key for its last `depth` samples, as
            // zenoh-ext's AdvancedSubscriber with detect_late_publishers asks it (_max, _anyke). A sample can come
            // twice (live and from the history); its reader takes it again (tf2: the same transform).
            // Every reply kept (consolidation NONE, as zenoh-ext's history queries): all of them carry the data key,
            // and Zenoh's default for a selector without _time (LATEST) would keep one sample of the `depth`.
            const std::string params = "_max=" + std::to_string(std::max(qos.depth, 1)) + ";_anyke";
            zenoh::Session::LivelinessSubscriberOptions options;
            options.history = true;
            history_.emplace(session.liveliness_declare_subscriber(
                zenoh::KeyExpr(entity_.key + "/@adv/pub/**"),
                [state, &session, params](const zenoh::Sample& token) {
                    if (state->closed.load() or token.get_kind() != Z_SAMPLE_KIND_PUT)
                    {
                        return;
                    }
                    try
                    {
                        zenoh::Session::GetOptions get;
                        get.consolidation = zenoh::QueryConsolidation(Z_CONSOLIDATION_MODE_NONE);
                        session.get(
                            token.get_keyexpr(), params,
                            [state](const zenoh::Reply& reply) {
                                if (reply.is_ok())
                                {
                                    state->take(reply.get_ok());
                                }
                            },
                            [] {}, std::move(get));
                    }
                    catch (const std::exception& e)  // the session closing
                    {
                        say(state->topic + ": a publisher's history not asked for: " + e.what());
                    }
                },
                zenoh::closures::none, std::move(options)));
        }
        else
        {
            const std::string pattern = data_pattern(ros.domain(), *entity_.token.topic, *entity_.token.type_name);
            switch (reads)
            {
                case Reads::Bytes:
                    subscribe(pattern);  // a stock publisher puts on K while it has not discovered every reader
                    if (buffered(*entity_.token.type_name, qos) and not state->receiver)
                    {
                        subscribe(address_key(pattern, Address::Cpu));
                    }
                    break;
                // a ring address of this PC only (rule 6.2.3)
                case Reads::Shm: subscribe(address_key(pattern, Address::Shm, ros.pc_id())); break;
                case Reads::Cuda: subscribe(address_key(pattern, Address::Cuda, ros.pc_id())); break;
            }
        }
        const auto declare_buffer = [this, &session, state, &ros] {
            if (state->receiver)  // where a Lyrical publisher sends to this subscription (by its gid)
            {
                buffer_.reset();
                buffer_.emplace(session.declare_subscriber(
                    zenoh::KeyExpr(private_address(
                        data_pattern(ros.domain(), *entity_.token.topic, *entity_.token.type_name), entity_.gid)),
                    [state](const zenoh::Sample& sample) { state->take(sample); }, zenoh::closures::none));
            }
        };
        declare_buffer();
        state->session = &session;
        {
            std::lock_guard lock(state->token_mutex);
            state->token_key = entity_.token_key;
        }
        state->announce();
        enrolled_ = enroll_if_program_node(ros, ros_, node, entity_.gid,
                                           [this, &ros, state, declare_buffer](const NodeName& n) {
                                               entity_.rename(n);
                                               ros.own(entity_.gid);
                                               if (state->receiver)  // the gid follows the token
                                               {
                                                   state->receiver->set_gid(entity_.gid);
                                                   declare_buffer();
                                               }
                                               {
                                                   std::lock_guard lock(state->token_mutex);
                                                   state->token_key = entity_.token_key;
                                               }
                                               state->announce();
                                           });
    }

    Subscriber::~Subscriber()
    {
        leave(ros_, enrolled_);
        {
            std::lock_guard lock(state_->token_mutex);
            state_->closed.store(true);
            state_->token.reset();
        }
        history_.reset();
        buffer_.reset();
        publishers_.reset();
        command_publishers_.reset();
        subscribers_.clear();
    }

    // ------------------------------------------------------------------ the sending side of a command topic

    std::string status_topic_of(const std::string& command_topic)
    {
        const std::size_t slash = command_topic.rfind('/');
        if (slash == std::string::npos or slash == 0 or command_topic.substr(slash + 1) != "command")
        {
            throw RosError(command_topic + ": no status topic carries the clock of its readers (only /<X>/command "
                                           "has one, /<X>/status)");
        }
        return command_topic.substr(0, slash) + "/status";
    }

    std::vector<std::pair<std::string, std::string>> clock_values(const std::string& zid)
    {
        return {{"zid", zid}, {"clock_ns", std::to_string(command_clock_ns())}};
    }

    struct CommandSender::State
    {
        std::string topic, zid, start;
        std::optional<std::string> target;
        std::int64_t lead_ns = 0;
        std::mutex put_mutex;  // the count and the put of one command
        mutable std::mutex mutex;
        std::map<Gid, std::string> status_announced;  // the status topic's publishers: gid -> its token's zid
        std::map<std::string, Gid> status_keys;
        std::set<Gid> said_ignored;
        std::set<std::pair<std::string, std::string>> said_refusal;  // (reader zid, case)
        std::uint64_t ignored = 0;
        // per reader session (spec 9.10.6): its refusals of this sender's gid, of unannounced gids, and its stop
        std::map<std::string, std::string> refused, unannounced;
        // times on the deadline's clock (command_clock_ns, CLOCK_BOOTTIME): a status from before a suspend is not
        // fresh after it
        std::map<std::string, std::pair<std::int64_t, std::string>> stopped;
        // per reader session: the gids its last status names in kPublishersKey, none: its status has no such value
        // (forgotten when a subscription token of that session comes or goes, ready())
        std::map<std::string, std::optional<std::set<std::string>>> publishers_of;
        std::set<std::string> no_publishers_said;  // reader sessions whose status has no kPublishersKey (ready())
        std::function<Gid()> own_gid;
        // per reader session: (when the status came, its clock minus this PC's), those of the last kClockFresh
        std::map<std::string, std::deque<std::pair<std::int64_t, std::int64_t>>> offsets;
        // the sessions of the first two or more readers' clocks fresh at once, kept for good (a sender that names no
        // reader then never binds by itself)
        std::vector<std::string> several;
        // the binding (spec 9.10.8, CommandSender's note): the bound reader's subscription token keys when the first
        // command went out (none before), its node, why the binding ended, and the reader's refused/<own gid> value
        // when the sender was bound (a busy before it does not end the new binding)
        std::optional<std::set<std::string>> bound_keys;
        std::string bound_node;
        std::optional<std::string> ended;
        std::optional<std::string> refused_at_bind;
        zenoh::Session* session = nullptr;  // the sender's (its routers and peers for the reason of "not matched")
        std::map<std::string, Token> tokens;  // the readers' subscription tokens
        std::set<std::string> warned_readers;
        std::uint64_t sent = 0, unsent = 0, unsent_since_line = 0;
        std::int64_t count = 0;
        std::string last_unsent;
        std::optional<std::chrono::steady_clock::time_point> line_at;
        std::atomic<bool> closed{false};

        void on_status_publisher(const zenoh::Sample& sample)
        {
            const std::string key(sample.get_keyexpr().as_string_view());
            std::lock_guard lock(mutex);
            if (sample.get_kind() != Z_SAMPLE_KIND_PUT)
            {
                const auto it = status_keys.find(key);
                if (it == status_keys.end())
                {
                    return;
                }
                const Gid g = it->second;
                status_keys.erase(it);
                for (const auto& [k, other] : status_keys)
                {
                    if (other == g)
                    {
                        return;
                    }
                }
                status_announced.erase(g);
                said_ignored.erase(g);
                return;
            }
            try
            {
                const Token t = Token::parse(key);
                const Gid g = ros::gid(key);
                status_keys[key] = g;
                status_announced[g] = t.zid;
            }
            catch (const RosError&)
            {
            }
        }

        void ignore(const Gid& gid, const std::string& reason)
        {
            bool say_it = false;
            {
                std::lock_guard lock(mutex);
                ++ignored;
                say_it = not said_ignored.count(gid) and said_ignored.size() < kMaxSaid and
                         said_ignored.insert(gid).second;
            }
            if (say_it)
            {
                say(status_topic_of(topic) + ": a status of publisher " + hex_gid(gid) +
                    " ignored as a command clock: " + reason + "; its later ones are ignored without a line");
            }
        }

        static std::string hex_gid(const Gid& gid)
        {
            std::string hex;
            for (const std::uint8_t b : gid)
            {
                hex += "0123456789abcdef"[b >> 4];
                hex += "0123456789abcdef"[b & 15];
            }
            return hex;
        }

        void on_status(std::span<const std::uint8_t> payload, const Received& received)
        {
            const std::int64_t now_ns = command_clock_ns();
            const std::int64_t at = now_ns;
            static const std::regex digits("[0-9]{1,18}");
            std::optional<std::string> token_zid;
            {
                std::lock_guard lock(mutex);
                const auto it = status_announced.find(received.attachment.gid);
                if (it != status_announced.end())
                {
                    token_zid = it->second;
                }
            }
            const std::string mine = own_gid ? std::string(kRefusedPrefix) + hex_gid(own_gid()) : std::string();
            for (const DiagnosticStatus& status : DiagnosticArray::deserialize(payload).status)
            {
                std::string zid_of, clock, unannounced_of;
                std::optional<std::string> refusals, stopped_why, publishers;
                for (const KeyValue& kv : status.values)
                {
                    if (kv.key == "zid")
                    {
                        zid_of = kv.value;
                    }
                    else if (kv.key == "clock_ns")
                    {
                        clock = kv.value;
                    }
                    else if (kv.key == kStoppedKey)
                    {
                        stopped_why = kv.value;
                    }
                    else if (kv.key == kRefusedUnannouncedKey)
                    {
                        unannounced_of = kv.value;
                    }
                    else if (kv.key == kPublishersKey)
                    {
                        publishers = kv.value;
                    }
                    else if (not mine.empty() and kv.key == mine)
                    {
                        refusals = kv.value;
                    }
                }
                if (zid_of.empty() or not std::regex_match(clock, digits))
                {
                    // no clock: a reader that stopped, or one whose program holds back every command (spec 9.10.7).
                    // Its stop and its refusals of this sender count; a clock is never taken from it
                    if (token_zid and (stopped_why or refusals))
                    {
                        reader_state(*token_zid, stopped_why, unannounced_of, refusals, publishers);
                    }
                    continue;
                }
                if (not token_zid)
                {
                    ignore(received.attachment.gid,
                           "no publisher token of the status topic in ROS's graph has its gid (a raw Zenoh put, a "
                           "playback of a recorded status, or a publisher not announced yet)");
                    continue;
                }
                if (*token_zid != zid_of)
                {
                    ignore(received.attachment.gid,
                           "it names session " + zid_of + ", its publisher's token session " + *token_zid);
                    continue;
                }
                {
                    std::lock_guard lock(mutex);
                    auto& kept = offsets[zid_of];
                    kept.emplace_back(at, std::stoll(clock) - now_ns);
                    for (auto z = offsets.begin(); z != offsets.end();)  // every clock: one that stopped is forgotten
                    {
                        while (not z->second.empty() and z->second.front().first < at - fresh_ns())
                        {
                            z->second.pop_front();
                        }
                        z = z->second.empty() ? offsets.erase(z) : std::next(z);
                    }
                    if (offsets.size() > 1 and several.empty())
                    {
                        for (const auto& [z, kept] : offsets)
                        {
                            several.push_back(z);
                        }
                    }
                }
                reader_state(zid_of, stopped_why, unannounced_of, refusals, publishers);
            }
        }

        static std::int64_t fresh_ns() { return std::chrono::nanoseconds(kClockFresh).count(); }

        // Whether the last status of the reader of session `zid` names publisher `gid` (hex) in kPublishersKey (it
        // has its token and takes its commands); none when that status has no such value (an older reader); false
        // before a status of the reader came. Under mutex.
        std::optional<bool> knows(const std::string& zid, const std::string& gid) const
        {
            const auto it = publishers_of.find(zid);
            if (it == publishers_of.end())
            {
                return false;
            }
            if (not it->second.has_value())
            {
                return std::nullopt;
            }
            return it->second->count(gid) > 0;
        }

        bool is_target(const std::string& zid) const  // under mutex
        {
            return target and zid == *target;
        }

        // The binding ends for good (CommandSender's note), said in one line. Under mutex.
        void end(const std::string& why)
        {
            if (ended or not bound_keys)
            {
                return;
            }
            ended = why;
            say(topic + ": the binding of this sender to the reader of session " + target.value_or("") +
                " ended: " + why + "; its later commands are not sent (a new sender, or rebind(node) on purpose)");
        }

        // A not-sent reason of a bound sender: the session, its node, why, and how to go on.
        std::string bound_reason(const std::string& why) const
        {
            std::string node, name;
            {
                std::lock_guard lock(mutex);
                node = target.value_or("");
                name = bound_node;
            }
            return "the sender is bound to the reader of session " + node +
                   (name.empty() ? "" : " (node " + name + ")") +
                   ": " + why + "; it never moves to another reader by itself: name the node meant in a new sender, "
                                "or rebind(node) on purpose";
        }

        // The session that a sender whose binding ended (`why`) moves to by itself: none.
        // TODO(David): a softer rule (a reader of the same fully qualified node name, after the old token went, with
        // a warning line) would return that reader's session here; target_now() then binds the sender to it.
        std::optional<std::string> successor(const std::string& why) const
        {
            (void)why;
            return std::nullopt;
        }

        // Why no subscriber is matched, as far as this session knows (spec 9.10.8).
        std::string unmatched() const
        {
            if (session != nullptr and session->get_routers_z_id().empty() and session->get_peers_z_id().empty())
            {
                return "no reader of the command topic is matched: this session is connected to no router and no "
                       "peer now (its link or its router is down)";
            }
            return "no reader of the command topic is matched: none on this ROS domain is reachable from this "
                   "session (the controller is not up, or it runs with another ROS_DOMAIN_ID)";
        }

        // A status of the reader of session zid (spec 9.10.6): its stop (its clock is forgotten at once), its count of
        // refused unannounced gids, and its refusals of this sender, kept per reader and said once per reader and
        // case; a not_target of a reader that is not this sender's target is the normal case beside a second
        // controller: kept, not said.
        void reader_state(const std::string& zid, const std::optional<std::string>& stopped_why,
                          const std::string& unannounced_of, const std::optional<std::string>& refusals,
                          const std::optional<std::string>& publishers)
        {
            bool say_refusal = false;
            std::string kase, count;
            {
                std::lock_guard lock(mutex);
                if (stopped_why)
                {
                    stopped[zid] = {command_clock_ns(), *stopped_why};
                    offsets.erase(zid);
                }
                else
                {
                    stopped.erase(zid);
                }
                unannounced[zid] = unannounced_of;
                if (publishers)
                {
                    std::set<std::string> gids;
                    std::istringstream words(*publishers);
                    for (std::string word; words >> word;)
                    {
                        gids.insert(word);
                    }
                    publishers_of[zid] = std::move(gids);
                }
                else
                {
                    publishers_of[zid] = std::nullopt;
                }
                if (refusals)
                {
                    const std::size_t space = refusals->find(' ');
                    count = refusals->substr(0, space);
                    kase = space == std::string::npos ? std::string() : refusals->substr(space + 1);
                    refused[zid] = *refusals;
                    say_refusal = (kase != "not_target" or is_target(zid)) and not said_refusal.count({zid, kase}) and
                                  said_refusal.size() < kMaxSaid and said_refusal.insert({zid, kase}).second;
                }
                if (is_target(zid) and bound_keys)  // a stop or a busy refusal of the bound reader ends the binding
                {
                    if (stopped_why)
                    {
                        end("it stopped taking commands: " + *stopped_why);
                    }
                    else if (refusals and kase == kTopicBusy and refusals != refused_at_bind)
                    {
                        end("it refuses this sender's commands as busy: it takes the commands of another sender");
                    }
                }
            }
            if (say_refusal and kase == kTopicBusy)
            {
                say(topic + ": the reader of session " + zid + " refused " + count + " command(s) of this sender as "
                            "busy: it takes the commands of another sender (spec 9.10.4); this sender sends it no "
                            "more commands (rebind() on purpose, or a new sender)");
            }
            else if (say_refusal)
            {
                say(topic + ": the reader of session " + zid + " refused " + count + " command(s) of this sender, "
                            "the last as " + kase + " (its status, spec 9.10.6)");
            }
        }

        void on_reader(const zenoh::Sample& sample)
        {
            const std::string key(sample.get_keyexpr().as_string_view());
            std::set<std::string> nodes;
            {
                std::lock_guard lock(mutex);
                if (sample.get_kind() == Z_SAMPLE_KIND_PUT)
                {
                    try
                    {
                        Token token = Token::parse(key);
                        if (not tokens.count(key))  // a reader came: what an earlier status named is not its word
                        {
                            publishers_of.erase(token.zid);
                        }
                        tokens.insert_or_assign(key, std::move(token));
                    }
                    catch (const RosError&)
                    {
                        return;
                    }
                }
                else
                {
                    if (const auto it = tokens.find(key); it != tokens.end())
                    {
                        publishers_of.erase(it->second.zid);  // a reader went: its list is not that of a later one
                        tokens.erase(it);
                    }
                    if (bound_keys and bound_keys->erase(key) and bound_keys->empty())
                    {
                        end("its subscription token went (the reader closed, or its program ended or restarted)");
                    }
                }
                for (const auto& [k, t] : tokens)
                {
                    nodes.insert(t.fully_qualified_node() + " (session " + t.zid + ")");
                }
                if (nodes.size() < 2 or nodes == warned_readers)
                {
                    return;
                }
                warned_readers = nodes;
            }
            std::string names;
            for (const std::string& n : nodes)
            {
                names += (names.empty() ? "" : ", ") + n;
            }
            say(topic + ": " + std::to_string(nodes.size()) + " readers announce a subscription to this command "
                        "topic: " + names + "; each command goes to the one whose clock it follows, and the others "
                        "refuse it (spec 9.10)");
        }

        // Why the binding ended, with how to go on; none while it holds (a successor would rebind: none, TODO above).
        std::optional<std::string> ended_reason() const
        {
            std::optional<std::string> why;
            {
                std::lock_guard lock(mutex);
                why = ended;
            }
            if (not why or successor(*why))
            {
                return std::nullopt;
            }
            return bound_reason(*why);
        }

        std::variant<std::pair<std::string, std::int64_t>, std::string> target_now() const
        {
            if (auto why = ended_reason())
            {
                return *why;
            }
            const std::int64_t at = command_clock_ns();
            std::map<std::string, std::int64_t> fresh;
            std::map<std::string, std::string> stopped_now;
            std::set<std::string> visible;  // the sessions that announce a subscription to the command topic
            std::optional<std::string> target;
            std::vector<std::string> seen_several;
            bool sent_once = false;
            {
                std::lock_guard lock(mutex);
                target = this->target;
                seen_several = several;
                sent_once = bound_keys.has_value();
                for (const auto& [z, entry] : stopped)
                {
                    if (entry.first >= at - fresh_ns())
                    {
                        stopped_now[z] = entry.second;
                    }
                }
                for (const auto& [k, t] : tokens)
                {
                    visible.insert(t.zid);
                }
                for (const auto& [z, kept] : offsets)
                {
                    if (not kept.empty() and kept.back().first >= at - fresh_ns())
                    {
                        std::int64_t best = kept.front().second;
                        for (const auto& [when, offset] : kept)
                        {
                            best = std::max(best, offset);
                        }
                        fresh[z] = best;
                    }
                }
            }
            const std::string within = std::to_string(kClockFresh.count() / 1000) + " s";
            const std::string status = status_topic_of(topic);
            // Zenoh's matching counts any subscriber (a recorder, a tap, ros2 topic echo): the target's session must
            // announce a subscription to the command topic in ROS's graph (spec 9.10.8)
            const auto bound = [&](const std::string& why) { return sent_once ? bound_reason(why) : why; };
            const auto checked = [&](const std::pair<std::string, std::int64_t>& found)
                -> std::variant<std::pair<std::string, std::int64_t>, std::string> {
                if (not visible.count(found.first))
                {
                    return bound("no subscription token of session " + found.first + " on the command topic in "
                                 "ROS's graph (its command reader is closed or not made; another subscriber does not "
                                 "count)");
                }
                return found;
            };
            if (target and stopped_now.count(*target))
            {
                return bound("the reader of session " + *target + " stopped taking commands: " + stopped_now[*target]);
            }
            if (not target and fresh.empty() and stopped_now.size() == 1)
            {
                return "the reader of session " + stopped_now.begin()->first + " stopped taking commands: " +
                       stopped_now.begin()->second;
            }
            if (target)
            {
                const auto it = fresh.find(*target);
                if (it != fresh.end())
                {
                    return checked(*it);
                }
                return bound("no clock of the reader of session " + *target + " on " + status + " within " + within +
                             " (its status stopped, or it is not up)");
            }
            if (fresh.size() == 1 and not seen_several.empty())  // one fresh clock now, two were fresh at once before
            {
                std::string zids;
                for (const std::string& z : seen_several)
                {
                    zids += (zids.empty() ? "" : ", ") + z;
                }
                return "readers' clocks of " + std::to_string(seen_several.size()) +
                       " sessions were fresh at once on " +
                       status + " (" + zids + "): a sender that names no node then never binds by itself, also when "
                       "one of them goes; name the one the commands are meant for (node)";
            }
            if (fresh.size() == 1)
            {
                return checked(*fresh.begin());
            }
            if (fresh.empty())
            {
                return "no clock of a reader on " + status + " within " + within +
                       " (no controller status with zid and clock_ns: the controller is not up, or its status stopped)";
            }
            std::string zids;
            for (const auto& [z, o] : fresh)
            {
                zids += (zids.empty() ? "" : ", ") + z;
            }
            return std::to_string(fresh.size()) + " readers' clocks on " + status + " (sessions " + zids +
                   "): name the one the commands are meant for (node)";
        }
    };

    CommandSender::CommandSender(zenoh::Session& session, Ros& ros, const NodeName& node, const std::string& topic,
                                 const std::string& type_name, std::chrono::nanoseconds lead,
                                 std::optional<std::string> target)
        : state_(std::make_shared<State>())
    {
        if (lead.count() <= 0 or lead.count() > kTopicCommandMaxAheadNs)
        {
            throw RosError(topic + ": a command's lead is above 0 and at most 1 s (a reader refuses a deadline further "
                                   "ahead), not " + std::to_string(lead.count()) + " ns");
        }
        state_->topic = topic;
        state_->zid = session.get_zid().to_string();
        state_->target = std::move(target);
        state_->lead_ns = lead.count();
        state_->session = &session;
        {
            std::random_device random;  // 64 bits: the sender's start (spec 9.10.1)
            const std::uint64_t bits = (static_cast<std::uint64_t>(random()) << 32) ^ random();
            char hex[17];
            std::snprintf(hex, sizeof hex, "%016llx", static_cast<unsigned long long>(bits));
            state_->start = hex;
        }
        const std::string status = status_topic_of(topic);
        publisher_ = std::make_unique<Publisher>(session, ros, node, topic, type_name, kStreamQos);
        Publisher* publisher = publisher_.get();
        state_->own_gid = [publisher] { return publisher->current_gid(); };
        const std::string pattern = std::string(kAdminSpace) + "/" + std::to_string(ros.domain()) + "/*/*/*/" +
                                    std::string(kSubscription) + "/*/*/*/" + mangle(topic) + "/**";
        zenoh::Session::LivelinessSubscriberOptions options;
        options.history = true;
        std::weak_ptr<State> weak = state_;
        readers_.emplace(session.liveliness_declare_subscriber(
            zenoh::KeyExpr(pattern),
            [weak](const zenoh::Sample& sample) {
                const std::shared_ptr<State> state = weak.lock();
                if (state and not state->closed.load())
                {
                    state->on_reader(sample);
                }
            },
            zenoh::closures::none, std::move(options)));
        zenoh::Session::LivelinessSubscriberOptions status_options;
        status_options.history = true;
        // before the status reader, in Zenoh's thread: a token is known when it comes, before the status it puts
        status_publishers_.emplace(session.liveliness_declare_subscriber(
            zenoh::KeyExpr(std::string(kAdminSpace) + "/" + std::to_string(ros.domain()) + "/*/*/*/" +
                           std::string(kPublisher) + "/*/*/*/" + mangle(status) + "/**"),
            [weak](const zenoh::Sample& sample) {
                const std::shared_ptr<State> state = weak.lock();
                if (state and not state->closed.load())
                {
                    state->on_status_publisher(sample);
                }
            },
            zenoh::closures::none, std::move(status_options)));
        status_ = std::make_unique<Subscriber>(
            session, ros, node, status, "diagnostic_msgs/msg/DiagnosticArray",
            [weak](std::vector<std::uint8_t>&& payload, const Received& received) {
                const std::shared_ptr<State> state = weak.lock();
                if (state and not state->closed.load())
                {
                    state->on_status(payload, received);
                }
            });
    }

    CommandSender::~CommandSender()
    {
        state_->closed.store(true);
        status_.reset();
        status_publishers_.reset();
        readers_.reset();
        publisher_.reset();
    }

    bool CommandSender::not_sent(const std::string& reason)
    {
        std::uint64_t count = 0, all = 0;
        {
            std::lock_guard lock(state_->mutex);
            ++state_->unsent;
            ++state_->unsent_since_line;
            state_->last_unsent = reason;
            const auto now = std::chrono::steady_clock::now();
            if (state_->line_at and now - *state_->line_at < kUnsentLine)
            {
                return false;
            }
            state_->line_at = now;
            count = state_->unsent_since_line;
            all = state_->unsent;
            state_->unsent_since_line = 0;
        }
        say(state_->topic + ": " + std::to_string(count) + " command(s) not sent: " + reason + " (" +
            std::to_string(all) + " unsent in all)");
        return false;
    }

    bool CommandSender::put(std::span<const std::uint8_t> payload, const std::string& source)
    {
        if (const auto why = state_->ended_reason())
        {
            return not_sent(*why);
        }
        if (not publisher_->matched())
        {
            return not_sent(state_->unmatched());
        }
        const auto target = state_->target_now();
        if (const auto* why = std::get_if<std::string>(&target))
        {
            return not_sent(*why);
        }
        const auto& [node, offset] = std::get<std::pair<std::string, std::int64_t>>(target);
        const std::int64_t deadline = command_clock_ns() + state_->lead_ns + offset;
        if (deadline < 0)
        {
            return not_sent("the deadline on the reader of session " + node + " is out of range (its clock reading "
                            "cannot be right)");
        }
        std::lock_guard put_lock(state_->put_mutex);  // two threads' commands: their counts go out in order
        std::int64_t count = 0;
        {
            std::lock_guard lock(state_->mutex);
            count = state_->count + 1;
        }
        const std::string fixed = ",\"source\":" + json::quote(source) + ",\"" + std::string(protocol::kCommandField) +
                                  "\":" + std::to_string(protocol::kCommandVersion) + ",\"node\":" + json::quote(node) +
                                  ",\"deadline_ns\":" + std::to_string(deadline) + ",\"count\":" +
                                  std::to_string(count) + ",\"start\":" + json::quote(state_->start) +
                                  ",\"zid\":" + json::quote(state_->zid) + "}";
        const std::string seq = std::to_string(count);
        const bool went = publisher_->put(payload, [&](std::int64_t source_ns) {
            return "{\"v\":" + std::to_string(protocol::kAttachmentVersion) + ",\"seq\":" + seq +
                   ",\"publish_ns\":" + std::to_string(source_ns) + fixed;
        });
        if (not went)
        {
            return not_sent("no subscriber at the put (the reader went just then)");
        }
        {
            std::lock_guard lock(state_->mutex);
            state_->count = count;
            ++state_->sent;
            if (not state_->bound_keys)  // the first command to this reader: the sender is bound to it
            {
                state_->target = node;
                std::set<std::string> keys, nodes;
                for (const auto& [k, t] : state_->tokens)
                {
                    if (t.zid == node)
                    {
                        keys.insert(k);
                        nodes.insert(t.fully_qualified_node());
                    }
                }
                for (const std::string& n : nodes)
                {
                    state_->bound_node += (state_->bound_node.empty() ? "" : ", ") + n;
                }
                state_->bound_keys = keys;
                if (keys.empty())  // the token went between target_now() and here
                {
                    state_->ended = "its subscription token went (the reader closed, or its program ended)";
                }
            }
        }
        return true;
    }

    void CommandSender::rebind(const std::string& node)
    {
        std::string old;
        {
            std::lock_guard lock(state_->mutex);
            old = state_->target.value_or("not bound");
            state_->target = node;
            state_->bound_keys.reset();
            state_->ended.reset();
            state_->bound_node.clear();
            const auto it = state_->refused.find(node);
            state_->refused_at_bind =
                it == state_->refused.end() ? std::nullopt : std::optional<std::string>(it->second);
        }
        say(state_->topic + ": the sender is bound to the reader of session " + node + " on purpose (rebind; it was " +
            old + ")");
    }

    std::optional<std::string> CommandSender::bound() const
    {
        std::lock_guard lock(state_->mutex);
        return state_->target;
    }

    std::string CommandSender::bound_node() const
    {
        std::lock_guard lock(state_->mutex);
        return state_->bound_node;
    }

    std::string CommandSender::binding_ended() const
    {
        std::lock_guard lock(state_->mutex);
        return state_->ended.value_or("");
    }

    bool CommandSender::matched() const
    {
        return publisher_->matched();
    }

    std::vector<std::string> CommandSender::readers() const
    {
        std::lock_guard lock(state_->mutex);
        std::vector<std::string> out;
        for (const auto& [k, t] : state_->tokens)
        {
            out.push_back(t.fully_qualified_node());
        }
        std::sort(out.begin(), out.end());
        return out;
    }

    std::variant<std::pair<std::string, std::int64_t>, std::string> CommandSender::target() const
    {
        return state_->target_now();
    }

    std::uint64_t CommandSender::sent() const
    {
        std::lock_guard lock(state_->mutex);
        return state_->sent;
    }

    std::uint64_t CommandSender::unsent() const
    {
        std::lock_guard lock(state_->mutex);
        return state_->unsent;
    }

    std::string CommandSender::last_unsent() const
    {
        std::lock_guard lock(state_->mutex);
        return state_->last_unsent;
    }

    std::int64_t CommandSender::count() const
    {
        std::lock_guard lock(state_->mutex);
        return state_->count;
    }

    const std::string& CommandSender::start() const
    {
        return state_->start;
    }

    std::uint64_t CommandSender::ignored_statuses() const
    {
        std::lock_guard lock(state_->mutex);
        return state_->ignored;
    }

    std::string CommandSender::refused_by_reader() const
    {
        std::lock_guard lock(state_->mutex);
        const std::optional<std::string> reader = state_->target;
        if (not reader)
        {
            return {};
        }
        const auto it = state_->refused.find(*reader);
        return it == state_->refused.end() ? std::string() : it->second + " (reader session " + *reader + ")";
    }

    std::string CommandSender::refused_unannounced() const
    {
        std::lock_guard lock(state_->mutex);
        const std::optional<std::string> reader = state_->target;
        if (not reader)
        {
            return {};
        }
        const auto it = state_->unannounced.find(*reader);
        return it == state_->unannounced.end() ? std::string() : it->second;
    }

    std::optional<bool> CommandSender::known_by_reader() const
    {
        const std::string gid = State::hex_gid(publisher_->current_gid());
        const std::int64_t at = command_clock_ns();
        std::lock_guard lock(state_->mutex);
        std::optional<std::string> zid = state_->target;
        if (not zid)  // before the binding: the one reader whose clock is fresh (Python's CommandClock.target())
        {
            std::vector<std::string> fresh;
            for (const auto& [z, kept] : state_->offsets)
            {
                if (not kept.empty() and kept.back().first >= at - State::fresh_ns())
                {
                    fresh.push_back(z);
                }
            }
            if (fresh.size() != 1)
            {
                return false;
            }
            zid = fresh.front();
        }
        return state_->knows(*zid, gid);
    }

    bool CommandSender::ready(std::chrono::nanoseconds timeout)
    {
        // a timeout past the clock's end (nanoseconds::max(): no end) waits without one, it does not overflow
        const auto now = std::chrono::steady_clock::now();
        const auto end = timeout >= std::chrono::steady_clock::time_point::max() - now
                             ? std::chrono::steady_clock::time_point::max()
                             : now + std::chrono::duration_cast<std::chrono::steady_clock::duration>(timeout);
        while (true)
        {
            // a command can go out (put()'s conditions): a subscriber matched and a reader named by target()
            if (publisher_->matched())
            {
                const auto target = state_->target_now();
                if (const auto* found = std::get_if<std::pair<std::string, std::int64_t>>(&target))
                {
                    const std::string gid = State::hex_gid(publisher_->current_gid());
                    std::optional<bool> known;
                    bool say_it = false;
                    {
                        std::lock_guard lock(state_->mutex);
                        known = state_->knows(found->first, gid);
                        say_it = not known.has_value() and state_->no_publishers_said.insert(found->first).second;
                    }
                    if (say_it)
                    {
                        say(state_->topic + ": the status of the reader of session " + found->first +
                            " does not say which publishers it knows (" + std::string(kPublishersKey) +
                            "; a reader of an older version): ready() cannot wait until it knows this sender, and "
                            "its first commands may be refused " + std::string(kTopicUnknownPublisher));
                    }
                    if (not known.has_value() or *known)
                    {
                        return true;
                    }
                }
            }
            if (std::chrono::steady_clock::now() >= end)
            {
                return false;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    }

    // ------------------------------------------------------------------ the reading side of a command topic

    namespace
    {
        // Why a decoded command is no command, as Python's controller.command_of and CommandSubscriber say; empty
        // when it is one.
        std::string payload_problem(const ros2_cdr::RobotState& m)
        {
            const auto& j = m.joint_state;
            const auto& d = m.multi_dof_joint_state;
            if (not(j.header.stamp == d.header.stamp))
            {
                return "joint_state stamped " + std::to_string(j.header.stamp.to_ns()) + ", multi_dof_joint_state " +
                       std::to_string(d.header.stamp.to_ns()) + " (one command, one stamp)";
            }
            if (j.position.size() != j.name.size())
            {
                return "joint_state needs a position per joint";
            }
            for (const auto* names : {&j.name, &d.joint_names})
            {
                std::set<std::string> seen;
                for (const std::string& n : *names)
                {
                    if (not seen.insert(n).second)
                    {
                        return std::string("a ") + (names == &j.name ? "joint" : "frame") + " twice (" + n + ")";
                    }
                }
            }
            if (d.transforms.size() != d.joint_names.size())
            {
                return "multi_dof_joint_state needs a transform per frame";
            }
            if (not d.joint_names.empty() and d.header.frame_id.empty())
            {
                return "poses without their frame (multi_dof_joint_state.header.frame_id)";
            }
            return {};
        }
    }  // namespace

    struct CommandReader::State
    {
        std::string topic, zid;
        std::size_t depth = kCommandQueueDepth;
        std::int64_t max_age_ns = kMaxCommandAge.count();
        mutable std::mutex mutex;
        std::deque<Command> queue;
        std::map<Gid, std::int64_t> last_ns;  // publisher gid -> the stamp of its last command taken (with its token)
        std::exception_ptr error;  // what stopped it
        bool closed = false;       // the reader was destroyed
        std::atomic<std::uint64_t> refused{0};  // refused here (payload, overrun, late, stopped); the subscriber's own
        std::atomic<std::uint64_t> on_refused_errors{0};
        std::function<void(const std::string&)> on_refused;
        // the subscriber, null from the start of the destructor on: a refusal in Zenoh's thread looks at it under
        // the shared lock, and the destructor clears it under the exclusive one before it frees the subscriber (m1)
        std::shared_mutex subscriber_mutex;
        Subscriber* subscriber = nullptr;
        std::set<std::pair<std::string, Gid>> said;
        std::mutex executor_mutex;  // one execute() at a time (m2)
        std::atomic<std::thread::id> executor{};

        // The on_refused callback with `reason`; its exception is caught, counted and said once (it never stops the
        // reader). Not after the destructor began, nor once stopped (as Python's: stopped ones are only counted).
        void tell(const std::string& reason)
        {
            std::function<void(const std::string&)> callback;
            {
                std::lock_guard lock(mutex);
                if (closed or error)
                {
                    return;
                }
                callback = on_refused;
            }
            if (not callback)
            {
                return;
            }
            try
            {
                callback(reason);
            }
            catch (const std::exception& e)
            {
                if (on_refused_errors.fetch_add(1) == 0)
                {
                    say(topic + ": its on_refused callback threw: " + e.what() + "; the reader goes on, later "
                                "exceptions of on_refused are counted without a line (on_refused_errors)");
                }
            }
            catch (...)
            {
                if (on_refused_errors.fetch_add(1) == 0)
                {
                    say(topic + ": its on_refused callback threw; the reader goes on, later exceptions of "
                                "on_refused are counted without a line (on_refused_errors)");
                }
            }
        }

        void note(const Gid& gid, const std::string& kase)
        {
            std::shared_lock lock(subscriber_mutex);
            if (subscriber != nullptr)
            {
                subscriber->note_refused(gid, kase);
            }
        }

        void refuse(const Gid& gid, const std::string& kase, const std::string& reason)
        {
            ++refused;
            note(gid, kase);
            bool say_it = false;
            {
                std::lock_guard lock(mutex);
                say_it = said.size() < kMaxSaid and said.insert({kase, gid}).second;
            }
            std::string hex;
            for (const std::uint8_t b : gid)
            {
                hex += "0123456789abcdef"[b >> 4];
                hex += "0123456789abcdef"[b & 15];
            }
            if (say_it)
            {
                say(topic + ": a command of publisher " + hex + " refused (" + kase + "): " + reason +
                    "; its later ones of this case are refused without a line");
            }
            tell(topic + ": a command refused (" + kase + ", publisher " + hex.substr(0, 8) + "): " + reason);
        }

        // Why a wall-clock stamp is too old or from the future, empty when it is not (or not on the wall clock).
        std::string age_of(std::int64_t stamp_ns) const
        {
            if (stamp_ns <= kWallClockNs)
            {
                return {};
            }
            const std::int64_t now = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                         std::chrono::system_clock::now().time_since_epoch())
                                         .count();
            const double off = static_cast<double>(now - stamp_ns) * 1e-9;
            if (std::abs(off) * 1e9 <= static_cast<double>(max_age_ns))
            {
                return {};
            }
            char text[64];
            std::snprintf(text, sizeof text, "%+.3f", off);
            return std::string("stamped ") + text + " s from now (more than " +
                   std::to_string(static_cast<double>(max_age_ns) * 1e-9) +
                   " s: too old, or the clocks of client and controller disagree)";
        }

        // A sample that passed the Subscriber's checks (spec 9.10.4): the payload's checks, then the queue.
        void arrived(std::vector<std::uint8_t>&& payload, const Received& received)
        {
            const Gid& gid = received.attachment.gid;
            Command command;
            std::string kase, reason;
            try
            {
                command.message = ros2_cdr::RobotState::deserialize(payload);
                reason = payload_problem(command.message);
            }
            catch (const std::exception& e)  // any payload that does not decode is refused, the reader goes on
            {
                reason = e.what();
            }
            if (not reason.empty())
            {
                kase = std::string(kTopicPayload);
            }
            else
            {
                command.stamp_ns = command.message.joint_state.header.stamp.to_ns();
            }
            std::optional<Command> dropped;
            {
                std::lock_guard lock(mutex);
                if (closed)
                {
                    ++refused;  // destroyed: counted, nothing queued, no callback
                    return;
                }
                if (error)
                {
                    kase = std::string(kTopicStopped);
                    reason = "this reader takes no more commands";
                }
                else if (kase.empty())
                {
                    reason = age_of(command.stamp_ns);
                    if (not reason.empty())
                    {
                        kase = std::string(kTopicAge);
                    }
                    else if (const auto it = last_ns.find(gid); it != last_ns.end() and command.stamp_ns <= it->second)
                    {
                        kase = std::string(kTopicStale);
                        reason = "stamp " + std::to_string(command.stamp_ns) + " is not newer than the last one "
                                 "taken from its publisher, " + std::to_string(it->second);
                    }
                    else
                    {
                        last_ns[gid] = command.stamp_ns;
                    }
                }
                if (kase.empty())
                {
                    if (queue.size() >= depth)  // the oldest goes, the newest stays
                    {
                        dropped = std::move(queue.front());
                        queue.pop_front();
                    }
                    command.payload = std::move(payload);
                    command.received = received;
                    queue.push_back(std::move(command));
                }
            }
            if (dropped)
            {
                refuse(dropped->received.attachment.gid, std::string(kTopicOverrun),
                       std::to_string(depth) + " commands waited to be taken (the application takes them too "
                                               "slowly): the oldest is dropped, the newest kept");
            }
            if (not kase.empty())
            {
                refuse(gid, kase, reason);
            }
        }

        void forget(const Gid& gid)
        {
            std::lock_guard lock(mutex);
            last_ns.erase(gid);
        }
    };

    CommandReader::CommandReader(zenoh::Session& session, Ros& ros, const NodeName& node, const std::string& topic,
                                 const std::string& type_name, std::size_t depth, std::chrono::nanoseconds max_age)
        : state_(std::make_shared<State>())
    {
        if (not commanding(topic))
        {
            throw RosError(topic + ": no command topic (a name with a part \"command\", rule 12.8)");
        }
        if (type_name != protocol::kRobotStateType.name)
        {
            throw RosError(topic + ": a command reader takes " + std::string(protocol::kRobotStateType.name) +
                           " (its payload's checks are that type's), not " + type_name);
        }
        if (depth == 0)
        {
            throw RosError(topic + ": a command reader's queue holds at least one command");
        }
        if (max_age.count() <= 0)
        {
            throw RosError(topic + ": a command's max_age is above 0");
        }
        state_->topic = topic;
        state_->zid = session.get_zid().to_string();
        state_->depth = depth;
        state_->max_age_ns = max_age.count();
        std::weak_ptr<State> weak = state_;
        // one command reader of a topic per session (spec 9.10.5): RosError while another one takes commands. An
        // entry of a reader whose construction failed later says false: its state is gone with it.
        ros_ = ros.weak_from_this();
        if (not ros_.expired())
        {
            entered_ = ros.enter_command_reader(topic, [weak] {
                const auto state = weak.lock();
                if (not state)
                {
                    return false;
                }
                std::lock_guard lock(state->mutex);
                return not state->closed and not state->error;
            });
        }
        subscriber_ = std::make_unique<Subscriber>(session, ros, node, topic, type_name,
                                                   [weak](std::vector<std::uint8_t>&& payload, const Received& r) {
                                                       if (const auto state = weak.lock())
                                                       {
                                                           state->arrived(std::move(payload), r);
                                                       }
                                                   });
        {
            std::unique_lock lock(state_->subscriber_mutex);
            state_->subscriber = subscriber_.get();
        }
        subscriber_->on_publisher_gone([weak](const Gid& gid) {
            if (const auto state = weak.lock())
            {
                state->forget(gid);
            }
        });
        subscriber_->on_refused([weak](const std::string& reason) {  // the Subscriber's refusals, through tell()
            if (const auto state = weak.lock())
            {
                state->tell(reason);
            }
        });
    }

    CommandReader::~CommandReader()
    {
        if (const auto ros = ros_.lock(); ros and entered_ != 0)
        {
            ros->leave_command_reader(entered_);
        }
        {
            std::unique_lock lock(state_->subscriber_mutex);  // waits for a refusal that looks at the subscriber
            state_->subscriber = nullptr;
        }
        {
            std::lock_guard lock(state_->mutex);
            state_->closed = true;  // no callback and nothing queued from now on
        }
        subscriber_.reset();  // undeclared; a callback still running sees the state closed
        std::deque<Command> left;
        {
            std::lock_guard lock(state_->mutex);
            left.swap(state_->queue);
        }
        if (not left.empty())
        {
            state_->refused += left.size();
            say(state_->topic + ": destroyed with " + std::to_string(left.size()) + " command(s) waiting: refused (" +
                std::string(kTopicClosed) + "), not run");
        }
    }

    std::optional<Command> CommandReader::take()
    {
        while (true)
        {
            Command command;
            {
                std::lock_guard lock(state_->mutex);
                if (state_->error or state_->queue.empty())
                {
                    return std::nullopt;
                }
                command = std::move(state_->queue.front());
                state_->queue.pop_front();
            }
            const Gid& gid = command.received.attachment.gid;
            // right before the effect (spec 9.10.5), as Python's CommandSubscriber before its callback
            if (const auto late = command_late(command.received, subscriber_->max_ahead_ns()))
            {
                state_->refuse(gid, std::string(kTopicLate), "(" + late->schema + ") right before its effect: " +
                                                                  late->reason);
                continue;
            }
            if (const std::string age = state_->age_of(command.stamp_ns); not age.empty())
            {
                state_->refuse(gid, std::string(kTopicAge), age);
                continue;
            }
            if (not subscriber_->hold(gid))  // busy: refused there (counted, said, told)
            {
                continue;
            }
            return command;
        }
    }

    bool CommandReader::execute(const std::function<void(const Command&)>& run)
    {
        if (state_->executor.load() == std::this_thread::get_id())
        {
            throw RosError(state_->topic + ": execute() called inside its own run (one command at a time)");
        }
        std::lock_guard executing(state_->executor_mutex);  // a second thread waits: one command after the other
        state_->executor.store(std::this_thread::get_id());
        struct Done
        {
            State& state;
            ~Done() { state.executor.store(std::thread::id{}); }
        } done{*state_};
        std::optional<Command> command = take();
        if (not command)
        {
            return false;
        }
        try
        {
            run(*command);
        }
        catch (const std::exception& e)
        {
            stop(std::string("its application failed: ") + e.what(), std::current_exception());
            throw;
        }
        catch (...)
        {
            stop("its application failed", std::current_exception());
            throw;
        }
        return true;
    }

    void CommandReader::stop(const std::string& why)
    {
        stop(why, std::make_exception_ptr(RosError(state_->topic + ": the command reader stopped: " + why)));
    }

    void CommandReader::stop(const std::string& why, std::exception_ptr error)
    {
        std::deque<Command> left;
        {
            std::lock_guard lock(state_->mutex);
            if (state_->error)
            {
                return;
            }
            state_->error = std::move(error);
            left.swap(state_->queue);
        }
        subscriber_->stop_commands(why);
        for (const Command& c : left)  // counted and in the publisher's refusals; not told (as Python's)
        {
            state_->refuse(c.received.attachment.gid, std::string(kTopicStopped), "this reader takes no more commands");
        }
    }

    void CommandReader::check() const
    {
        std::exception_ptr error;
        {
            std::lock_guard lock(state_->mutex);
            error = state_->error;
        }
        if (error)
        {
            std::rethrow_exception(error);
        }
        if (const auto e = subscriber_->error())
        {
            std::rethrow_exception(e);
        }
    }

    std::uint64_t CommandReader::refused() const
    {
        return state_->refused.load() + subscriber_->refused();
    }

    std::size_t CommandReader::waiting() const
    {
        std::lock_guard lock(state_->mutex);
        return state_->queue.size();
    }

    void CommandReader::on_refused(std::function<void(const std::string&)> callback)
    {
        std::lock_guard lock(state_->mutex);
        state_->on_refused = std::move(callback);
    }

    std::uint64_t CommandReader::on_refused_errors() const
    {
        return state_->on_refused_errors.load();
    }

    std::vector<std::pair<std::string, std::string>> CommandReader::status_values() const
    {
        bool stopped = false;
        {
            std::lock_guard lock(state_->mutex);
            stopped = static_cast<bool>(state_->error);
        }
        // the clock only while the reader takes commands (Python's ControllerPublisher.status, spec 9.10.7): a
        // stopped reader gives no clock, so a sender neither sends to it nor counts it among several readers' clocks
        std::vector<std::pair<std::string, std::string>> values;
        if (not stopped and not subscriber_->stopped())
        {
            values = clock_values(state_->zid);
        }
        for (auto& v : subscriber_->status_values())
        {
            values.push_back(std::move(v));
        }
        return values;
    }

    const std::string& CommandReader::zid() const
    {
        return state_->zid;
    }

    Service::Service(zenoh::Session& session, Ros& ros, const NodeName& node, const std::string& name,
                     const std::string& type_name, Handler handler, const Qos& qos)
        : entity_(ros, node, kService, name, type_name, qos, ros.next_id())
    {
        zenoh::Session::QueryableOptions options;
        options.complete = true;  // ROS clients query with target ALL_COMPLETE (ros.hpp)
        queryable_.emplace(session.declare_queryable(
            zenoh::KeyExpr(entity_.key),
            [this, handler = std::move(handler), name](const zenoh::Query& query) {
                try
                {
                    handler(query, *this);  // entity_ is set: a call during the construction can be answered
                }
                catch (const std::exception& e)  // nothing escapes into Zenoh's thread
                {
                    say(name + ": a ROS call not answered: " + e.what());
                }
                catch (...)
                {
                    say(name + ": a ROS call not answered: an unknown error");
                }
            },
            zenoh::closures::none, std::move(options)));
        token_.emplace(session.liveliness_declare_token(zenoh::KeyExpr(entity_.token_key)));
        enrolled_ = enroll_if_program_node(ros, ros_, node, entity_.gid, [this, &session, &ros](const NodeName& n) {
            entity_.rename(n);
            ros.own(entity_.gid);
            token_.reset();
            token_.emplace(session.liveliness_declare_token(zenoh::KeyExpr(entity_.token_key)));
        });
    }

    Service::~Service()
    {
        leave(ros_, enrolled_);
        token_.reset();
        queryable_.reset();
    }

    Attachment Service::request_of(const zenoh::Query& query)
    {
        const auto a = query.get_attachment();
        return decode_attachment(a ? a->get().as_vector() : std::vector<std::uint8_t>{});
    }

    void Service::reply(const zenoh::Query& query, std::vector<std::uint8_t>&& payload, const Attachment& request,
                        std::string_view tail) const
    {
        ros::reply(query, entity_.key, std::move(payload), request, tail);
    }

    void reply(const zenoh::Query& query, const std::string& key, std::vector<std::uint8_t>&& payload,
               const Attachment& request, std::string_view tail)
    {
        zenoh::Query::ReplyOptions options;
        options.attachment = zenoh::Bytes(encode_attachment(request.seq, now_ns(), request.gid, tail));
        query.reply(zenoh::KeyExpr(key), zenoh::Bytes(std::move(payload)), std::move(options));
    }

    Client::Client(zenoh::Session& session, Ros& ros, const NodeName& node, const std::string& name,
                   const std::string& type_name, const Qos& qos)
        : entity_(ros, node, kClient, name, type_name, qos, ros.next_id())
    {
        token_.emplace(session.liveliness_declare_token(zenoh::KeyExpr(entity_.token_key)));
    }

    Client::~Client()
    {
        token_.reset();
    }

    std::vector<std::uint8_t> Client::attachment(std::string_view tail)
    {
        std::lock_guard lock(mutex_);
        return encode_attachment(++seq_, now_ns(), entity_.gid, tail);
    }

    std::unique_ptr<Publisher> topic_publisher(zenoh::Session& session, const std::string& name,
                                               const protocol::MessageType& type, const Qos& qos, Addresses addresses)
    {
        const std::shared_ptr<Ros> ros = of(session);
        return std::make_unique<Publisher>(session, *ros, ros->node(), topic_of(name), std::string(type.name), qos,
                                           addresses);
    }

    std::unique_ptr<Publisher> clock_publisher(zenoh::Session& session, const std::string& name,
                                               const protocol::MessageType& type)
    {
        const std::shared_ptr<Ros> ros = of(session);
        std::string k = name;
        k.erase(0, k.find_first_not_of('/'));
        k.erase(k.find_last_not_of('/') + 1);
        if (ros->clock().empty() or k != ros->clock())
        {
            return nullptr;
        }
        if (std::string(type.name) != std::string(protocol::kClockType.name))
        {
            throw RosError("--ros-clock " + name + ": its type is " + std::string(type.name) +
                           ", not rosgraph_msgs/msg/Clock");
        }
        ros->clock_published();
        return std::make_unique<Publisher>(session, *ros, ros->node(), std::string(kClockTopic),
                                           std::string(type.name), kStreamQos);
    }

    std::unique_ptr<Publisher> tf_publisher(zenoh::Session& session, bool is_static)
    {
        const std::shared_ptr<Ros> ros = of(session);
        auto publisher = std::make_unique<Publisher>(session, *ros, ros->node(), is_static ? "/tf_static" : "/tf",
                                                     std::string(protocol::kTFMessageType.name),
                                                     is_static ? kTfStaticQos : kTfQos);
        publisher->check = [ros, is_static](std::span<const std::uint8_t> payload) { ros->check_tf(payload, is_static); };
        if (is_static)
        {
            // ROS's /tf_static of other programs, compared with this program's (Ros::check_tf): read while a static
            // publisher lives, so that it goes with an object of the program, before the session
            publisher->companion_ = ros->static_reader(session);
        }
        return publisher;
    }

    std::uint64_t Ros::enter_command_reader(const std::string& topic, std::function<bool()> taking)
    {
        std::lock_guard lock(command_readers_mutex_);
        for (const auto& [id, entry] : command_readers_)
        {
            if (entry.first == topic and entry.second())
            {
                const std::string line = topic + ": a second command reader in this session is refused: one of this "
                                                 "session takes its commands already (destroy it first; two would "
                                                 "both run every command)";
                say(line);
                throw RosError(line);
            }
        }
        command_readers_[++command_reader_ids_] = {topic, std::move(taking)};
        return command_reader_ids_;
    }

    void Ros::leave_command_reader(std::uint64_t id)
    {
        std::lock_guard lock(command_readers_mutex_);
        command_readers_.erase(id);
    }

    std::shared_ptr<Subscriber> Ros::static_reader(zenoh::Session& session)
    {
        std::lock_guard lock(static_reader_mutex_);
        if (std::shared_ptr<Subscriber> reader = static_reader_.lock())
        {
            return reader;
        }
        std::weak_ptr<Ros> weak = weak_from_this();
        auto reader = std::make_shared<Subscriber>(
            session, *this, node(), "/tf_static", std::string(protocol::kTFMessageType.name),
            [weak](std::vector<std::uint8_t>&& payload, const Received& received) {
                if (const std::shared_ptr<Ros> part = weak.lock())
                {
                    part->on_static_sample(payload, received.attachment);
                }
            },
            kTfStaticReadQos);
        static_reader_ = reader;
        return reader;
    }

    std::shared_ptr<void> Ros::parameterless(const std::string& node,
                                             const std::function<std::shared_ptr<void>()>& make)
    {
        std::lock_guard lock(parameterless_mutex_);
        if (const auto found = parameterless_.find(node); found != parameterless_.end())
        {
            return found->second;
        }
        std::shared_ptr<void> set = make();  // one that throws leaves nothing behind
        parameterless_.emplace(node, set);
        return set;
    }

    std::size_t Ros::parameterless_sets() const
    {
        std::lock_guard lock(parameterless_mutex_);
        return parameterless_.size();
    }
}  // namespace xblick::ros

namespace xblick::topics
{
    std::string ros_part(std::uint64_t value)
    {
        static const char* digits = "0123456789abcdef";
        std::string hex;
        do
        {
            hex.insert(hex.begin(), digits[value & 15]);
            value >>= 4;
        } while (value != 0);
        return "t_" + hex;
    }

    std::string ros_part(const std::string& value)
    {
        static const std::regex part("^[A-Za-z_][A-Za-z0-9_]*$");
        if (std::regex_match(value, part))
        {
            return value;
        }
        std::string out;
        for (const char c : value)
        {
            const auto u = static_cast<unsigned char>(c);
            if ((u & 0xC0) == 0x80)
            {
                continue;  // a UTF-8 continuation byte: one character is one '_', as in Python
            }
            out += (u < 128 and (std::isalnum(u) or c == '_')) ? c : '_';
        }
        if (out.empty() or std::isdigit(static_cast<unsigned char>(out[0])))
        {
            out = "t_" + out;
        }
        return out;
    }

    std::string ros_topic_of(const std::vector<std::string>& parts)
    {
        std::string out;
        for (const std::string& p : parts)
        {
            out += "/" + p;
        }
        return ros::check_ros_name(out.empty() ? "/" : out);
    }
}  // namespace xblick::topics
