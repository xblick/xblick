#include "xblick/camera.hpp"

#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <optional>
#include <set>
#include <regex>
#include <thread>

#include "xblick/parameters.hpp"
#include "xblick/protocol.hpp"
#include "xblick/version.hpp"
#include "json.hpp"
#include "stream.hpp"

namespace xblick
{
    namespace p = protocol;

    namespace detail
    {
        // declaration.cpp
        void declare_program(zenoh::Session& session, int domain, std::string program, const std::string& version);
    }

    using detail::now_ns;

    namespace
    {
        std::string json_list(const std::vector<std::string>& items)
        {
            std::string out = "[";
            for (std::size_t i = 0; i < items.size(); ++i)
            {
                out += (i ? "," : "") + json::quote(items[i]);
            }
            return out + "]";
        }

        // The host of an endpoint (after endpoint()), IPv6 without brackets; none for a locator without a host
        // (unixsock-stream/<path>, serial/...), as Python's session.host_of.
        std::optional<std::string> host_of(const std::string& locator)
        {
            const std::string e = endpoint(locator, p::kDefaultPort);
            const std::size_t slash = e.find('/');
            const std::string protocol = e.substr(0, slash);
            if (slash == std::string::npos or
                (protocol != "tcp" and protocol != "udp" and protocol != "tls" and protocol != "quic" and protocol != "ws"))
            {
                return std::nullopt;
            }
            std::string rest = e.substr(slash + 1);
            rest = rest.substr(0, rest.find('#'));
            if (not rest.empty() and rest.front() == '[')
            {
                return rest.substr(1, rest.find(']') - 1);
            }
            const std::size_t colon = rest.find(':');
            if (colon != std::string::npos and rest.find(':', colon + 1) == std::string::npos)
            {
                return rest.substr(0, colon);
            }
            return rest;  // no port, or an IPv6 address without brackets
        }

        bool named_loopback(std::string host)
        {
            std::transform(host.begin(), host.end(), host.begin(), [](unsigned char c) { return std::tolower(c); });
            const std::string suffix = ".localhost";
            return host == "localhost" or
                   (host.size() > suffix.size() and host.compare(host.size() - suffix.size(), suffix.size(), suffix) == 0);
        }

        // Each address `host` resolves to (none when it does not resolve), with whether it is a loopback address and
        // whether it is the unspecified one.
        struct Address
        {
            sockaddr_storage address{};
            socklen_t length = 0;
            bool loopback = false;
            bool unspecified = false;
        };

        std::vector<Address> addresses(const std::string& host)
        {
            addrinfo hints{};
            hints.ai_family = AF_UNSPEC;
            hints.ai_socktype = SOCK_STREAM;
            addrinfo* found = nullptr;
            if (getaddrinfo(host.c_str(), nullptr, &hints, &found) != 0)
            {
                return {};
            }
            std::vector<Address> out;
            for (addrinfo* a = found; a != nullptr; a = a->ai_next)
            {
                Address address;
                std::memcpy(&address.address, a->ai_addr, a->ai_addrlen);
                address.length = a->ai_addrlen;
                if (a->ai_family == AF_INET)
                {
                    const std::uint32_t ip = ntohl(reinterpret_cast<const sockaddr_in*>(a->ai_addr)->sin_addr.s_addr);
                    address.loopback = (ip >> 24) == 127;
                    address.unspecified = ip == 0;
                }
                else if (a->ai_family == AF_INET6)
                {
                    const in6_addr& ip = reinterpret_cast<const sockaddr_in6*>(a->ai_addr)->sin6_addr;
                    address.loopback = IN6_IS_ADDR_LOOPBACK(&ip) or
                                       (IN6_IS_ADDR_V4MAPPED(&ip) and ip.s6_addr[12] == 127);
                    address.unspecified = IN6_IS_ADDR_UNSPECIFIED(&ip);
                }
                else
                {
                    continue;
                }
                out.push_back(address);
            }
            freeaddrinfo(found);
            return out;
        }
    }  // namespace

    // ------------------------------------------------------------------------------------------- sessions

    std::string endpoint(const std::string& host, std::uint16_t port)
    {
        if (host.find('/') != std::string::npos)
        {
            return host;
        }
        if (host.find(':') != std::string::npos)
        {
            return "tcp/" + host;
        }
        return "tcp/" + host + ":" + std::to_string(port);
    }

    namespace
    {
        // Session::open, its ZException ("Failed to open session(Error code: -4 )") turned into one line that says
        // why (Python's session.open_error_text): in client mode a network error means that no connect endpoint
        // answered.
        zenoh::Session open_or_say_why(zenoh::Config config, const std::string& mode,
                                       const std::vector<std::string>& connect)
        {
            try
            {
                return zenoh::Session::open(std::move(config));
            }
            catch (const zenoh::ZException& e)
            {
                if (mode == "client" and e.e == Z_ENETWORK)
                {
                    std::string endpoints;
                    for (const auto& c : connect)
                    {
                        endpoints += (endpoints.empty() ? "" : " ") + endpoint(c, p::kDefaultPort);
                    }
                    throw std::runtime_error("could not connect to " + endpoints +
                                             ": a session in client mode needs its router there. Start xblick router "
                                             "(or zenohd) on that PC, or check the address and the port");
                }
                throw std::runtime_error("could not open the Zenoh session (Zenoh error code " + std::to_string(e.e) +
                                         ")");
            }
        }
    }  // namespace

    namespace
    {
        // A session just opened: its program's declaration (before its node's token, rule 4.10), its node in ROS 2
        // with one line on stderr, as Python's open_from_args says it.
        void take_part(zenoh::Session& session, const SessionOptions& o)
        {
            if (o.declare)
            {
                detail::declare_program(session, o.ros.domain, o.program, o.version);
            }
            ros::detail::take_part(session, o.ros, o.program);
            const std::shared_ptr<ros::Ros> part = ros::of(session);
            Parameters::serve_none(session, part);  // the node's services until its first Parameters
            if (not o.program.empty())  // a program's session (Options::session_options), as Python's
            {
                const std::string clock = part->clock().empty() ? "" : "; " + part->clock() + " also on /clock";
                std::fprintf(stderr, "%s: in ROS 2 as node %s on domain %d%s\n", o.program.c_str(),
                             part->node().fully_qualified().c_str(), part->domain(), clock.c_str());
                std::fflush(stderr);
            }
        }
    }  // namespace

    zenoh::Session open_session(const SessionOptions& o)
    {
        if (not o.config_file.empty())
        {
            if (not o.connect.empty() or not o.listen.empty())
            {
                throw std::invalid_argument("give either a Zenoh config file or connect/listen endpoints, not both");
            }
            zenoh::Session session = open_or_say_why(zenoh::Config::from_file(o.config_file), "", {});
            take_part(session, o);
            return session;
        }
        if (o.mode != "peer" and o.mode != "client")
        {
            throw std::invalid_argument("mode '" + o.mode + "': peer or client");
        }
        std::vector<std::string> connect = o.connect, listen = o.listen;
        if (o.local_router and connect.empty() and listen.empty())
        {
            connect = {"tcp/127.0.0.1:" + std::to_string(p::kDefaultPort)};
            if (o.mode == "peer")
            {
                listen = {"tcp/127.0.0.1:0"};
            }
        }
        else if (o.mode == "peer" and not connect.empty() and listen.empty())
        {
            // A peer always listens: behind a Zenoh 1.10 router peers reach each other only by connecting directly
            // (gossip scouting); the router does not route between them (as session.py).
            listen = {"tcp/127.0.0.1:0"};
        }
        if (o.mode == "client" and connect.empty())
        {
            throw std::invalid_argument("client mode needs an endpoint to connect to (a router or a peer)");
        }
        if (not o.program.empty())
        {
            const std::vector<std::string> across = across_pcs(o);
            if (not across.empty())
            {
                std::fprintf(stderr, "%s: %s\n", o.program.c_str(), across_pcs_text(across).c_str());
                std::fflush(stderr);
            }
        }
        auto endpoints = [](const std::vector<std::string>& hosts) {
            std::vector<std::string> out;
            for (const auto& h : hosts)
            {
                out.push_back(endpoint(h, p::kDefaultPort));
            }
            return json_list(out);
        };
        zenoh::Config config = zenoh::Config::create_default();
        config.insert_json5("mode", json::quote(o.mode));
        config.insert_json5("scouting/multicast/enabled", o.multicast_scouting ? "true" : "false");
        config.insert_json5("connect/endpoints", endpoints(connect));
        if (o.mode == "peer")
        {
            config.insert_json5("listen/endpoints", endpoints(listen));
        }
        zenoh::Session session = open_or_say_why(std::move(config), o.mode, connect);
        take_part(session, o);
        return session;
    }

    bool this_pc(const std::string& host)
    {
        if (named_loopback(host))
        {
            return true;
        }
        for (const Address& a : addresses(host))
        {
            if (a.loopback or a.unspecified)
            {
                return true;
            }
            const int s = ::socket(a.address.ss_family, SOCK_STREAM, 0);
            if (s < 0)
            {
                continue;
            }
            const bool bound = ::bind(s, reinterpret_cast<const sockaddr*>(&a.address), a.length) == 0;  // port 0
            ::close(s);
            if (bound)
            {
                return true;
            }
        }
        return false;
    }

    bool loopback(const std::string& host)
    {
        if (named_loopback(host))
        {
            return true;
        }
        const std::vector<Address> found = addresses(host);
        return not found.empty() and std::all_of(found.begin(), found.end(), [](const Address& a) { return a.loopback; });
    }

    std::vector<std::string> across_pcs(const SessionOptions& o)
    {
        if (not o.config_file.empty() or o.mode != "peer" or o.connect.empty())
        {
            return {};
        }
        std::vector<std::string> endpoints;
        for (const std::string& c : o.connect)
        {
            const std::optional<std::string> host = host_of(c);
            if (not host or this_pc(*host))
            {
                return {};
            }
            endpoints.push_back(endpoint(c, p::kDefaultPort));
        }
        for (const std::string& l : o.listen)
        {
            const std::optional<std::string> host = host_of(l);
            if (host and not loopback(*host))
            {
                return {};
            }
        }
        return endpoints;
    }

    std::string across_pcs_text(const std::vector<std::string>& endpoints)
    {
        std::string given;
        for (const std::string& e : endpoints)
        {
            given += (given.empty() ? "" : " ") + e;
        }
        return "connecting as a peer to another PC (" + given + "): programs there usually cannot reach this one, "
               "which listens on loopback only. Use --zenoh-mode client, or start a router on this PC with: xblick "
               "router --connect " + given + ", and this program without --connect, or make this program reachable from there "
               "with --listen tcp/0.0.0.0:0 (any program on the network can then connect to it)";
    }

    std::string check_name(const std::string& path)
    {
        static const std::regex token("^[A-Za-z_][A-Za-z0-9_]*$");
        std::string trimmed = path;
        trimmed.erase(0, trimmed.find_first_not_of('/'));
        trimmed.erase(trimmed.find_last_not_of('/') + 1);
        std::size_t start = 0;
        while (true)
        {
            const std::size_t end = trimmed.find('/', start);
            const std::string part = trimmed.substr(start, end == std::string::npos ? std::string::npos : end - start);
            if (not std::regex_match(part, token))
            {
                throw std::invalid_argument("'" + path + "': '" + part +
                                            "' is not a valid ROS name token ([A-Za-z_][A-Za-z0-9_]*)");
            }
            if (end == std::string::npos)
            {
                return trimmed;
            }
            start = end + 1;
        }
    }

    std::string stream_base(const std::string& ns, const std::string& camera, const std::string& stream)
    {
        return check_name(ns + "/" + camera + "/" + stream);
    }

    // ------------------------------------------------------------------------------------------ publisher

    namespace
    {
        // PublisherOptions::transports checked; all (cuda with cuda_device) if it is empty
        std::vector<std::string> offered_transports(const PublisherOptions& o)
        {
            if (o.transports.empty())
            {
                std::vector<std::string> all = {"raw", "compressed", "shm"};
                if (o.cuda_device)
                {
                    all.push_back("cuda");
                }
                return all;
            }
            std::vector<std::string> out;
            for (const std::string& t : o.transports)
            {
                if (t != "raw" and t != "compressed" and t != "shm" and t != "cuda")
                {
                    throw std::invalid_argument("transport '" + t + "': raw, compressed, shm or cuda");
                }
                if (t == "cuda" and not o.cuda_device)
                {
                    throw std::invalid_argument("transport cuda needs cuda_device");
                }
                if (std::find(out.begin(), out.end(), t) != out.end())
                {
                    throw std::invalid_argument("transport '" + t + "' given twice");
                }
                out.push_back(t);
            }
            return out;
        }
    }  // namespace

    struct CameraPublisher::Impl
    {
        PublisherOptions o;
        EncodingInfo enc{};
        std::string host;
        // /<base>/image_raw: its bytes (raw), its host ring's notes (shm), its GPU ring's notes (cuda), as offered
        std::unique_ptr<ros::Publisher> raw;
        // /<base>/image_raw/compressed (JPEG, PNG) or /<base>/image_raw/compressedDepth (RVL: spec section 10)
        std::unique_ptr<ros::Publisher> compressed;
        std::unique_ptr<ros::Publisher> camera_info;
        bool rvl = false;
        detail::RingWriters rings;
        std::int64_t seq = 0;
        std::vector<std::string> offered;  // PublisherOptions::transports, checked (all if it was empty)
        // the GPU link of `raw` (ros.hpp GpuLink): with cuda_device, stock readers that accept CUDA buffers get the
        // frames in the CUDA ring as such (null: none); after raw, so destroyed before it
        std::unique_ptr<ros::GpuLink> gpu;
        // Last, so destroyed first, also when the constructor throws: Zenoh's threads answer <base>/info from the
        // members above, and undeclaring waits for a callback that runs (zenoh-c 1.10). Declared before them, a
        // query during the destruction read freed members (a CUDA ring's server takes up to 200 ms to stop;
        // xblick-relay 0.2.1 stopped with std::length_error).
        std::optional<zenoh::Queryable<void>> info_queryable;
        std::optional<zenoh::LivelinessToken> alive;  // tells subscribers that this publisher came (and went)

        // each put takes its own publish_ns: after its encoding or ring copy
        detail::FrameAttachment attachment() const
        {
            return detail::frame_attachment(seq, o.source);
        }

        bool matched(ros::Address a) const { return raw and raw->matched(a); }
        // somebody takes the image's bytes (K/_buf_cpu, or a private reader)
        bool wants_raw() const { return raw and raw->matched(); }
        bool wants_compressed() const { return compressed and compressed->matched(); }

        static void note(std::vector<std::string>& sent, const ros::Publisher& p, ros::Address a)
        {
            sent.push_back(p.address_key(a));
        }

        void check_jpeg(std::span<const std::uint8_t> jpeg) const
        {
            if (not jpeg.empty() and o.codec != kJpeg)
            {
                throw std::invalid_argument("a JPEG frame needs a publisher with codec jpeg, not " + o.codec);
            }
        }

        void fill(RingImage& d, const Header& header, std::uint32_t height, std::uint32_t width, std::uint32_t step,
                  const Written& w) const
        {
            d.header = header;
            d.height = height;
            d.width = width;
            d.encoding = o.encoding;
            d.step = step;
            d.host = host;
            d.slot = w.slot;
            d.seq = w.seq;
        }

        // The frame in the CUDA ring's slot `w` to the GPU link's readers when it is on (served in `message`).
        void to_gpu_readers(const Written& w, std::uint32_t height, std::uint32_t width, const Header& header,
                            ros::Publisher::Message& message, const ros::Publisher::Tail& tail,
                            std::vector<std::string>& sent)
        {
            if (not gpu)
            {
                return;
            }
            const std::optional<ros_cuda::Plan> plan = gpu->plan();
            if (not plan)
            {
                return;
            }
            const std::uint32_t row = width * static_cast<std::uint32_t>(enc.pixel_bytes());
            const ros_cuda::ImageHeader h{header.stamp.sec, header.stamp.nanosec, header.frame_id, height, width,
                                          o.encoding, 0, row};
            for (std::string& key : gpu->send_gpu(*plan, *rings.cuda, w.slot, static_cast<std::uint64_t>(row) * height,
                                                  h, message, tail))
            {
                sent.push_back(std::move(key));
            }
        }

        // Host forms of a frame (rows packed if the image has padding where a ring needs none). With `in_shm`, the
        // frame is already in the host ring's slot `*in_shm` (image points there): only its note goes out.
        void publish_host(const HostImage& image, const Header& header, const detail::FrameAttachment& attachment,
                          ros::Publisher::Message* message, std::vector<std::string>& sent,
                          std::span<const std::uint8_t> jpeg, const Written* in_shm = nullptr)
        {
            const ros::Publisher::Tail tail = attachment.tail();
            const std::uint32_t row = image.width * static_cast<std::uint32_t>(enc.pixel_bytes());
            const std::uint32_t step = image.step == 0 ? row : image.step;
            if (step < row)
            {
                throw EncodingError("step " + std::to_string(step) + " is smaller than a row of " +
                                    std::to_string(row) + " bytes");
            }
            const auto* pixels = static_cast<const std::uint8_t*>(image.data);
            if (message != nullptr and (in_shm or matched(ros::Address::Shm)))
            {
                Written w{};
                if (in_shm)
                {
                    w = *in_shm;
                }
                else
                {
                    std::vector<std::uint8_t> packed;
                    const std::uint8_t* tight = pixels;
                    if (step != row)
                    {
                        packed.resize(static_cast<std::size_t>(row) * image.height);
                        for (std::uint32_t y = 0; y < image.height; ++y)
                        {
                            std::memcpy(packed.data() + static_cast<std::size_t>(y) * row,
                                        pixels + static_cast<std::size_t>(y) * step, row);
                        }
                        tight = packed.data();
                    }
                    const std::uint64_t nbytes = static_cast<std::uint64_t>(row) * image.height;
                    w = rings.host_ring(o.slots, nbytes).write(tight, nbytes);
                }
                ShmImage d;
                fill(d, header, image.height, image.width, row, w);
                d.segment = rings.host->name();
                if (message->put(ros::Address::Shm, d.serialize(), tail))
                {
                    note(sent, *raw, ros::Address::Shm);
                }
            }
            if (message != nullptr and message->wants_bytes())
            {
                Image m;
                m.header = header;
                m.height = image.height;
                m.width = image.width;
                m.encoding = o.encoding;
                m.step = step;
                m.data = std::span<const std::uint8_t>(pixels, static_cast<std::size_t>(step) * image.height);
                if (message->put(ros::Address::Cpu, m.serialize(), tail))
                {
                    note(sent, *raw, ros::Address::Cpu);
                }
            }
            if (wants_compressed())
            {
                send_compressed((jpeg.empty() ? compress(image, o.encoding, o.codec, o.jpeg_quality, header)
                                              : jpeg_message(jpeg, o.encoding, header))
                                    .serialize(),
                                attachment, sent);
            }
        }

        void send_compressed(std::vector<std::uint8_t>&& payload, const detail::FrameAttachment& attachment,
                             std::vector<std::string>& sent)
        {
            if (compressed->put(std::move(payload), attachment.tail()))
            {
                note(sent, *compressed, compressed->data_address());
            }
        }

        std::vector<std::string> publish_host_frame(const HostImage& image, const Header& header,
                                                    const detail::FrameAttachment& attachment,
                                                    std::span<const std::uint8_t> jpeg);
        std::vector<std::string> publish_device_frame(const DeviceImage& image, const Header& header,
                                                      const detail::FrameAttachment& attachment,
                                                      std::span<const std::uint8_t> jpeg);

        CudaRingWriter& cuda_ring(std::uint64_t nbytes)
        {
            return rings.cuda_ring(*o.cuda_device, o.slots, nbytes);
        }

        void publish_cuda_note(const Written& w, std::uint32_t height, std::uint32_t width, const Header& header,
                               const detail::FrameAttachment& attachment, ros::Publisher::Message& message,
                               std::vector<std::string>& sent)
        {
            CudaImage d;
            fill(d, header, height, width, width * static_cast<std::uint32_t>(enc.pixel_bytes()), w);
            d.endpoint = rings.cuda->endpoint();
            d.device_uuid = rings.cuda->device_uuid();
            if (message.put(ros::Address::Cuda, d.serialize(), attachment.tail()))
            {
                note(sent, *raw, ros::Address::Cuda);
            }
        }

        void publish_camera_info(const Header& header, const detail::FrameAttachment& attachment,
                                 std::vector<std::string>& sent)
        {
            if (camera_info and camera_info->matched())
            {
                CameraInfo info = *o.camera_info;
                info.header = header;  // each frame's camera_info with the image's header
                if (camera_info->put(info.serialize(), attachment.tail()))
                {
                    note(sent, *camera_info, ros::Address::Key);
                }
            }
        }
    };

    CameraPublisher::CameraPublisher(zenoh::Session& session, const std::string& base, PublisherOptions options)
        : base_(check_name(base)), impl_(std::make_unique<Impl>())
    {
        add_name(session, base_.substr(0, base_.rfind('/') == std::string::npos ? 0 : base_.rfind('/')));  // its camera
        Impl& m = *impl_;
        m.o = std::move(options);
        m.enc = encoding_info(m.o.encoding);
        m.host = host_id();
        m.offered = offered_transports(m.o);
        m.rvl = m.o.codec == kRvl;
        const auto offers = [&m](const char* t) {
            return std::find(m.offered.begin(), m.offered.end(), t) != m.offered.end();
        };
        if (offers("cuda"))
        {
            detail::ring_gpu(base_, *m.o.cuda_device);  // the CUDA driver, now
        }
        if (offers("raw") or offers("shm") or offers("cuda"))
        {
            m.raw = ros::topic_publisher(session, detail::topic(base_, p::kImageRaw).substr(1), p::kImageType,
                                         ros::kStreamQos,
                                         ros::Addresses{.cpu = offers("raw"), .shm = offers("shm"),
                                                        .cuda = offers("cuda")});
        }
        if (offers("compressed"))
        {
            m.compressed = ros::topic_publisher(
                session, detail::topic(base_, m.rvl ? p::kCompressedDepth : p::kCompressed).substr(1),
                p::kCompressedImageType);
        }
        if (m.o.camera_info)
        {
            m.camera_info = ros::topic_publisher(session, detail::topic(base_, p::kCameraInfo).substr(1),
                                                 p::kCameraInfoType);
        }
        bool gpu_link = false;
        try
        {
            gpu_link = m.raw and offers("raw") and m.o.cuda_device and ros_cuda::enabled_by_environment();
        }
        catch (const std::invalid_argument& error)
        {
            throw ros::RosError(error.what());
        }
        if (gpu_link)
        {
            // frames in the CUDA ring go to stock readers that accept CUDA buffers as such (ros.hpp GpuLink)
            m.gpu = std::make_unique<ros::GpuLink>(session, *m.raw, *m.o.cuda_device);
        }
        const std::string info_key = detail::own(session, base_, p::kInfo);
        m.info_queryable = session.declare_queryable(
            zenoh::KeyExpr(info_key),
            [this, info_key](const zenoh::Query& query) { query.reply(zenoh::KeyExpr(info_key), info_record()); },
            zenoh::closures::none);
        m.alive.emplace(
            session.liveliness_declare_token(zenoh::KeyExpr(detail::alive_key(session, base_, m.host))));
    }

    CameraPublisher::~CameraPublisher() = default;  // Impl's queryable and token go first (its last members)

    ImuPublisher::ImuPublisher(zenoh::Session& session, const std::string& camera)
        : publisher_(ros::topic_publisher(session, check_name(camera) + "/" + std::string(p::kImu), p::kImuType))
    {
    }

    bool ImuPublisher::subscribed() const
    {
        return publisher_->matched();
    }

    void ImuPublisher::publish(const Imu& sample)
    {
        publisher_->put(sample.serialize());
    }

    DiagnosticsPublisher::DiagnosticsPublisher(zenoh::Session& session, const std::string& camera)
        : publisher_(std::make_unique<ros::Publisher>(session, *ros::of(session), ros::of(session)->node(),
                                                      "/" + std::string(p::kDiagnostics),
                                                      std::string(p::kDiagnosticArrayType.name))),
          camera_(check_name(camera)),
          zid_(session.get_zid().to_string())
    {
    }

    void DiagnosticsPublisher::publish(const DiagnosticArray& diagnostics)
    {
        DiagnosticArray a = diagnostics;
        for (DiagnosticStatus& s : a.status)
        {
            if (s.hardware_id.empty())
            {
                s.hardware_id = camera_;  // the spec's section 9.3: a reader of one camera keeps its statuses
            }
        }
        detail::FrameAttachment attachment{++seq_, "", 0, zid_};
        publisher_->put(a.serialize(), attachment.tail());
    }

    MessagePublisher::MessagePublisher(zenoh::Session& session, const std::string& key,
                                       const protocol::MessageType& type)
        : publisher_(ros::topic_publisher(session, check_name(key), type)),
          clock_(ros::clock_publisher(session, check_name(key), type))
    {
    }

    bool MessagePublisher::subscribed() const
    {
        return publisher_->matched() or (clock_ and clock_->matched());
    }

    void MessagePublisher::put(const std::vector<std::uint8_t>& payload)
    {
        const detail::FrameAttachment attachment = detail::frame_attachment(++seq_, "");
        if (clock_)
        {
            clock_->put(std::span<const std::uint8_t>(payload), attachment.tail());
        }
        publisher_->put(std::span<const std::uint8_t>(payload), attachment.tail());
    }

    TransformPublisher::TransformPublisher(zenoh::Session& session, const std::string& camera)
        : publisher_((check_name(camera), ros::tf_publisher(session, false)))
    {
    }

    void TransformPublisher::publish(const TFMessage& transforms)
    {
        publisher_->put(transforms.serialize());
    }

    RobotStatePublisher::RobotStatePublisher(zenoh::Session& session, const std::string& robot)
        : session_(session),
          robot_(check_name(robot)),
          joint_states_(ros::topic_publisher(session, robot_ + "/" + std::string(p::kJointStates), p::kJointStateType)),
          tf_(ros::tf_publisher(session, false)),
          odom_(ros::topic_publisher(session, robot_ + "/" + std::string(p::kOdom), p::kOdometryType))
    {
    }

    void RobotStatePublisher::joint_states(const JointState& message)
    {
        joint_states_->put(message.serialize());
    }

    void RobotStatePublisher::tf(const TFMessage& message)
    {
        tf_->put(message.serialize());
    }

    void RobotStatePublisher::odom(const Odometry& message)
    {
        odom_->put(message.serialize());
    }

    void RobotStatePublisher::wrench(const std::string& sensor, const WrenchStamped& message)
    {
        auto it = wrenches_.find(sensor);
        if (it == wrenches_.end())
        {
            const std::string name = check_name(robot_ + "/" + std::string(p::kWrench) + "/" + sensor);
            it = wrenches_.emplace(sensor, ros::topic_publisher(session_, name, p::kWrenchStampedType)).first;
        }
        it->second->put(message.serialize());
    }

    StaticTransformPublisher::StaticTransformPublisher(zenoh::Session& session, const std::string& camera,
                                                       TFMessage transforms)
        : publisher_((check_name(camera), ros::tf_publisher(session, true)))
    {
        publisher_->put(transforms.serialize());  // kept in its cache for later readers
    }

    const std::string& StaticTransformPublisher::key() const
    {
        return publisher_->key();
    }

    struct StaticTransformSubscriber::Impl
    {
        mutable std::mutex mutex;
        std::optional<TFMessage> transforms;
        std::uint64_t received = 0;
        std::unique_ptr<ros::Subscriber> subscriber;  // ROS's /tf_static

        void deliver(std::vector<std::uint8_t> payload)
        {
            TFMessage message = TFMessage::deserialize(payload);  // a failure: ros::Subscriber's rules (12.5)
            std::lock_guard lock(mutex);
            if (transforms)  // every transform received, the newest per child frame
            {
                for (TransformStamped& t : message.transforms)
                {
                    auto& known = transforms->transforms;
                    const auto same = std::find_if(known.begin(), known.end(), [&](const TransformStamped& k) {
                        return k.child_frame_id == t.child_frame_id;
                    });
                    same == known.end() ? known.push_back(std::move(t)) : void(*same = std::move(t));
                }
            }
            else
            {
                transforms = std::move(message);
            }
            ++received;
        }
    };

    StaticTransformSubscriber::StaticTransformSubscriber(zenoh::Session& session, const std::string& camera,
                                                         std::chrono::milliseconds)
        : impl_(std::make_unique<Impl>())
    {
        if (not camera.empty())
        {
            check_name(camera);
        }
        const std::shared_ptr<ros::Ros> part = ros::of(session);
        Impl* self = impl_.get();
        impl_->subscriber = std::make_unique<ros::Subscriber>(
            session, *part, part->node(), "/" + std::string(p::kTfStatic), std::string(p::kTFMessageType.name),
            [self](std::vector<std::uint8_t>&& payload, const ros::Received&) { self->deliver(std::move(payload)); },
            ros::kTfStaticReadQos);
    }

    StaticTransformSubscriber::~StaticTransformSubscriber()
    {
        impl_->subscriber.reset();
    }

    std::optional<TFMessage> StaticTransformSubscriber::latest() const
    {
        if (const std::exception_ptr error = impl_->subscriber->error())
        {
            std::rethrow_exception(error);
        }
        std::lock_guard lock(impl_->mutex);
        return impl_->transforms;
    }

    std::uint64_t StaticTransformSubscriber::received() const
    {
        std::lock_guard lock(impl_->mutex);
        return impl_->received;
    }

    namespace
    {
        // p_a = R p_b + t composed: (R1, t1) after (R2, t2)
        RigidTransform compose(const RigidTransform& a, const RigidTransform& b)
        {
            RigidTransform out;
            const auto& r1 = a.rotation;
            const auto& r2 = b.rotation;
            for (int i = 0; i < 3; ++i)
            {
                for (int j = 0; j < 3; ++j)
                {
                    out.rotation[3 * i + j] =
                        r1[3 * i] * r2[j] + r1[3 * i + 1] * r2[3 + j] + r1[3 * i + 2] * r2[6 + j];
                }
            }
            const Vector3& t2 = b.translation;
            out.translation = {r1[0] * t2.x + r1[1] * t2.y + r1[2] * t2.z + a.translation.x,
                               r1[3] * t2.x + r1[4] * t2.y + r1[5] * t2.z + a.translation.y,
                               r1[6] * t2.x + r1[7] * t2.y + r1[8] * t2.z + a.translation.z};
            return out;
        }

        RigidTransform inverse(const RigidTransform& a)
        {
            RigidTransform out;
            for (int i = 0; i < 3; ++i)
            {
                for (int j = 0; j < 3; ++j)
                {
                    out.rotation[3 * i + j] = a.rotation[3 * j + i];
                }
            }
            const Vector3& t = a.translation;
            const auto& r = out.rotation;
            out.translation = {-(r[0] * t.x + r[1] * t.y + r[2] * t.z), -(r[3] * t.x + r[4] * t.y + r[5] * t.z),
                               -(r[6] * t.x + r[7] * t.y + r[8] * t.z)};
            return out;
        }

        RigidTransform pose_of(const Transform& t)
        {
            const Quaternion& q = t.rotation;
            const double n = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
            const double x = q.x / n, y = q.y / n, z = q.z / n, w = q.w / n;
            RigidTransform out;
            out.rotation = {1 - 2 * (y * y + z * z), 2 * (x * y - z * w),     2 * (x * z + y * w),
                            2 * (x * y + z * w),     1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
                            2 * (x * z - y * w),     2 * (y * z + x * w),     1 - 2 * (x * x + y * y)};
            out.translation = t.translation;
            return out;
        }

        // The pose of `frame` in the root of its tree (the frame without a parent), and that root.
        std::pair<RigidTransform, std::string> in_root(const TFMessage& transforms, const std::string& frame)
        {
            RigidTransform pose;
            std::string current = frame;
            for (std::size_t hops = 0; hops <= transforms.transforms.size(); ++hops)
            {
                const auto parent =
                    std::find_if(transforms.transforms.begin(), transforms.transforms.end(),
                                 [&](const TransformStamped& t) { return t.child_frame_id == current; });
                if (parent == transforms.transforms.end())
                {
                    return {pose, current};
                }
                pose = compose(pose_of(parent->transform), pose);
                current = parent->header.frame_id;
            }
            throw std::runtime_error("tf_static: the transforms of " + frame + " form a cycle");
        }
    }  // namespace

    std::optional<RigidTransform> lookup(const TFMessage& transforms, const std::string& parent,
                                         const std::string& child)
    {
        const auto [parent_pose, parent_root] = in_root(transforms, parent);
        const auto [child_pose, child_root] = in_root(transforms, child);
        if (parent_root != child_root)
        {
            return std::nullopt;
        }
        return compose(inverse(parent_pose), child_pose);
    }

    bool CameraPublisher::subscribed() const
    {
        const Impl& m = *impl_;
        // a camera_info reader counts too: its message is each frame's, with the frame's header (stamp), so a frame
        // must be published for it; needs_pixels() leaves it out, and publish() then encodes no image
        return m.wants_raw() or m.wants_compressed() or m.matched(ros::Address::Shm) or
               m.matched(ros::Address::Cuda) or (m.camera_info and m.camera_info->matched());
    }

    std::optional<ros_cuda::LinkStats> CameraPublisher::ros_gpu_stats() const
    {
        const Impl& m = *impl_;
        return m.gpu ? std::optional<ros_cuda::LinkStats>(m.gpu->stats()) : std::nullopt;
    }

    std::string CameraPublisher::info_record() const
    {
        const Impl& m = *impl_;
        std::vector<std::string> transports = m.offered;
        if (m.rvl)  // the spec's section 9.1: RVL goes on compressedDepth
        {
            std::replace(transports.begin(), transports.end(), std::string("compressed"),
                         std::string("compressed_depth"));
        }
        // the ring's GPU, also before a reader made the ring exist (a subscriber's local Auto compares it with its own)
        std::string cuda_uuid = m.rings.uuid();
        if (cuda_uuid.empty() and m.o.cuda_device)
        {
            cuda_uuid = cuda_device_uuid(*m.o.cuda_device);
        }
        const json::Value uuid = cuda_uuid.empty() ? json::Value(nullptr) : json::Value(cuda_uuid);
        return json::write({{"v", static_cast<std::int64_t>(p::kInfoVersion)},
                            {"kind", std::string("image")},
                            {"xblick", std::string(XBLICK_VERSION)},
                            {"host", m.host},
                            {"transports", transports},
                            {"encoding", m.o.encoding},
                            {"frame_id", m.o.frame_id},
                            {"source", m.o.source},
                            {"cuda_device_uuid", uuid},
                            {"relayed_from", m.o.relayed_from.empty() ? json::Value(nullptr)
                                                                       : json::Value(m.o.relayed_from)}});
    }

    std::vector<std::string> CameraPublisher::publish(const HostImage& image, std::optional<std::int64_t> stamp_ns)
    {
        return publish(image, stamp_ns, {});
    }

    std::vector<std::string> CameraPublisher::publish(const HostImage& image, std::optional<std::int64_t> stamp_ns,
                                                      std::span<const std::uint8_t> jpeg)
    {
        Impl& m = *impl_;
        m.check_jpeg(jpeg);
        const Header header{Time::from_ns(stamp_ns.value_or(now_ns())), m.o.frame_id};
        ++m.seq;
        return m.publish_host_frame(image, header, m.attachment(), jpeg);
    }

    std::vector<std::string> CameraPublisher::publish(const HostImage& image, const Origin& origin)
    {
        Impl& m = *impl_;
        m.seq = origin.seq;
        return m.publish_host_frame(image, origin.header, detail::frame_attachment(origin.seq, origin.source), {});
    }

    std::vector<std::string> CameraPublisher::Impl::publish_host_frame(const HostImage& image, const Header& header,
                                                                       const detail::FrameAttachment& attachment,
                                                                       std::span<const std::uint8_t> jpeg)
    {
        Impl& m = *this;
        std::vector<std::string> sent;
        std::optional<ros::Publisher::Message> message;
        if (m.raw)
        {
            message.emplace(m.raw->message());  // one sequence number for the notes and the bytes (rule 5.1.7)
        }
        if (m.matched(ros::Address::Cuda))
        {
            const std::uint32_t row = image.width * static_cast<std::uint32_t>(m.enc.pixel_bytes());
            if (image.step != 0 and image.step != row)
            {
                throw EncodingError("frames for the CUDA ring need rows without padding");
            }
            const std::uint64_t nbytes = static_cast<std::uint64_t>(row) * image.height;
            const Written w = m.cuda_ring(nbytes).write_host(image.data, nbytes);
            m.publish_cuda_note(w, image.height, image.width, header, attachment, *message, sent);
            // in the CUDA ring anyway: the GPU link's readers get it from there (as Python's publisher)
            m.to_gpu_readers(w, image.height, image.width, header, *message, attachment.tail(), sent);
        }
        m.publish_host(image, header, attachment, message ? &*message : nullptr, sent, jpeg);
        m.publish_camera_info(header, attachment, sent);
        return sent;
    }

    std::vector<std::string> CameraPublisher::publish(const DeviceImage& image, std::optional<std::int64_t> stamp_ns)
    {
        return publish(image, stamp_ns, {});
    }

    std::vector<std::string> CameraPublisher::publish(const DeviceImage& image, std::optional<std::int64_t> stamp_ns,
                                                      std::span<const std::uint8_t> jpeg)
    {
        Impl& m = *impl_;
        m.check_jpeg(jpeg);
        if (not m.o.cuda_device)
        {
            throw std::invalid_argument("a device image needs a publisher with cuda_device");
        }
        const Header header{Time::from_ns(stamp_ns.value_or(now_ns())), m.o.frame_id};
        ++m.seq;
        return m.publish_device_frame(image, header, m.attachment(), jpeg);
    }

    std::vector<std::string> CameraPublisher::publish(const DeviceImage& image, const Origin& origin)
    {
        Impl& m = *impl_;
        if (not m.o.cuda_device)
        {
            throw std::invalid_argument("a device image needs a publisher with cuda_device");
        }
        m.seq = origin.seq;
        return m.publish_device_frame(image, origin.header, detail::frame_attachment(origin.seq, origin.source), {});
    }

    std::vector<std::string> CameraPublisher::Impl::publish_device_frame(const DeviceImage& image,
                                                                         const Header& header,
                                                                         const detail::FrameAttachment& attachment,
                                                                         std::span<const std::uint8_t> jpeg)
    {
        Impl& m = *this;
        std::vector<std::string> sent;
        const std::uint64_t nbytes =
            static_cast<std::uint64_t>(image.width) * image.height * static_cast<std::uint64_t>(m.enc.pixel_bytes());
        CudaRingWriter& ring = m.cuda_ring(nbytes);
        const Written w = ring.write_device(image.ptr, nbytes, image.stream);
        std::optional<ros::Publisher::Message> message;
        if (m.raw)
        {
            message.emplace(m.raw->message());
        }
        if (m.matched(ros::Address::Cuda))
        {
            m.publish_cuda_note(w, image.height, image.width, header, attachment, *message, sent);
        }
        // the GPU link (ros.hpp GpuLink): stock readers that accept CUDA buffers get the frame as one; their bytes
        // then not
        if (message)
        {
            m.to_gpu_readers(w, image.height, image.width, header, *message, attachment.tail(), sent);
        }
        ros::Publisher::Message* msg = message ? &*message : nullptr;
        if (m.matched(ros::Address::Shm))
        {
            // one download, straight into the host ring's next slot; the other CPU forms read it there
            HostRingWriter& host_ring = m.rings.pinned_host_ring(m.o.slots, nbytes);
            std::uint8_t* slot = host_ring.loan();
            try
            {
                ring.read_host(w.slot, slot, nbytes);
            }
            catch (...)
            {
                host_ring.commit(0);
                throw;
            }
            const Written in_shm = host_ring.commit(nbytes);
            m.publish_host(HostImage{slot, image.height, image.width, 0}, header, attachment, msg, sent, jpeg,
                           &in_shm);
        }
        else if ((msg != nullptr and msg->wants_bytes()) or (m.wants_compressed() and jpeg.empty()))
        {
            std::vector<std::uint8_t> host(nbytes);  // one download for every CPU form
            ring.read_host(w.slot, host.data(), nbytes);
            m.publish_host(HostImage{host.data(), image.height, image.width, 0}, header, attachment, msg, sent, jpeg);
        }
        else if (m.wants_compressed())
        {
            m.send_compressed(jpeg_message(jpeg, m.o.encoding, header).serialize(), attachment, sent);
        }
        m.publish_camera_info(header, attachment, sent);
        return sent;
    }

    bool CameraPublisher::needs_pixels() const
    {
        const Impl& m = *impl_;
        return m.wants_raw() or m.matched(ros::Address::Shm) or m.matched(ros::Address::Cuda);
    }

    std::vector<std::string> CameraPublisher::publish_jpeg(std::span<const std::uint8_t> jpeg,
                                                           std::optional<std::int64_t> stamp_ns)
    {
        Impl& m = *impl_;
        if (jpeg.empty())
        {
            throw std::invalid_argument("publish_jpeg needs the JPEG bytes");
        }
        m.check_jpeg(jpeg);
        const Header header{Time::from_ns(stamp_ns.value_or(now_ns())), m.o.frame_id};
        ++m.seq;
        const detail::FrameAttachment attachment = m.attachment();
        std::vector<std::string> sent;
        if (m.wants_compressed())
        {
            m.send_compressed(jpeg_message(jpeg, m.o.encoding, header).serialize(), attachment, sent);
        }
        m.publish_camera_info(header, attachment, sent);
        return sent;
    }

    // ----------------------------------------------------------------------------------------- subscriber

    const char* to_string(Transport transport)
    {
        switch (transport)
        {
            case Transport::Auto: return "auto";
            case Transport::Compressed: return "compressed";
            case Transport::Raw: return "raw";
            case Transport::Shm: return "shm";
            case Transport::Cuda: return "cuda";
            case Transport::CompressedDepth: return "compressed_depth";
        }
        return "?";
    }

    namespace
    {
        std::atomic<std::uint64_t> not_finalized{0};
        std::mutex said_mutex;
        std::set<std::string> said;  // selectors said once
    }

    std::uint64_t queries_not_finalized()
    {
        return not_finalized.load();
    }

    namespace
    {
        // replies() with the query's attachment (a command's node and deadline); ros_service: a ROS service call
        // (rule 9.5), which reaches complete queryables only (Z_QUERY_TARGET_ALL_COMPLETE); a key of ours (a command
        // on <name>/control) has queryables that are not complete and is asked with Zenoh's default target
        std::vector<zenoh::Reply> replies_with(const zenoh::Session& session, const std::string& selector,
                                               std::chrono::milliseconds timeout,
                                               const std::optional<std::vector<std::uint8_t>>& payload,
                                               const std::optional<std::vector<std::uint8_t>>& attachment,
                                               bool ros_service);
    }

    std::vector<zenoh::Reply> replies(const zenoh::Session& session, const std::string& selector,
                                      std::chrono::milliseconds timeout,
                                      const std::optional<std::vector<std::uint8_t>>& payload)
    {
        return replies_with(session, selector, timeout, payload, std::nullopt, false);
    }

    namespace
    {
    std::vector<zenoh::Reply> replies_with(const zenoh::Session& session, const std::string& selector,
                                           std::chrono::milliseconds timeout,
                                           const std::optional<std::vector<std::uint8_t>>& payload,
                                           const std::optional<std::vector<std::uint8_t>>& attachment,
                                           bool ros_service)
    {
        struct State
        {
            std::mutex mutex;
            std::condition_variable cv;
            std::vector<zenoh::Reply> replies;
            bool done = false;
        };
        auto state = std::make_shared<State>();  // the callbacks may come after a deadline: they keep it
        zenoh::Session::GetOptions options;
        options.timeout_ms = static_cast<std::uint64_t>(timeout.count());
        // every reply, not one per key: several publishers answer a stream's info key (a source and its relays),
        // several nodes may answer one service key (a caller that expects one counts them)
        options.consolidation = zenoh::QueryConsolidation(Z_CONSOLIDATION_MODE_NONE);
        if (payload)
        {
            options.payload = zenoh::Bytes(*payload);
        }
        if (attachment)
        {
            options.attachment = zenoh::Bytes(*attachment);
        }
        if (ros_service)
        {
            options.target = Z_QUERY_TARGET_ALL_COMPLETE;  // a ROS service call (rule 9.5): every complete queryable
        }
        session.get(
            zenoh::KeyExpr(selector), "",
            [state](zenoh::Reply& reply) {
                std::lock_guard lock(state->mutex);
                state->replies.push_back(std::move(reply));
            },
            [state] {
                std::lock_guard lock(state->mutex);
                state->done = true;
                state->cv.notify_all();
            },
            std::move(options));
        const auto deadline = timeout + std::max(std::chrono::milliseconds(500), timeout);
        std::unique_lock lock(state->mutex);
        if (not state->cv.wait_for(lock, deadline, [&] { return state->done; }))
        {
            ++not_finalized;
            std::lock_guard said_lock(said_mutex);
            if (said.insert(selector).second)
            {
                std::fprintf(stderr, "xblick: query %s not finalized by Zenoh after %lld ms (its timeout %lld ms): "
                                     "going on with the %zu replies that came\n",
                             selector.c_str(), static_cast<long long>(deadline.count()),
                             static_cast<long long>(timeout.count()), state->replies.size());
            }
        }
        return std::move(state->replies);
    }
    }  // namespace

    std::vector<zenoh::Reply> ask(const zenoh::Session& session, const std::string& selector,
                                  std::chrono::milliseconds timeout,
                                  const std::optional<std::vector<std::uint8_t>>& payload)
    {
        return ask(session, selector, timeout, payload, Attach{});
    }

    std::vector<zenoh::Reply> ask(const zenoh::Session& session, const std::string& selector,
                                  std::chrono::milliseconds timeout,
                                  const std::optional<std::vector<std::uint8_t>>& payload, const Attach& attach)
    {
        using clock = std::chrono::steady_clock;
        const auto end = clock::now() + timeout;
        while (true)
        {
            const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(end - clock::now());
            std::vector<zenoh::Reply> answers =
                replies_with(session, selector, std::max(left, std::chrono::milliseconds(10)), payload,
                             // a read of ours carries our read object (spec 5.2.4, Python's session.READ_OBJECT)
                             attach ? std::optional<std::vector<std::uint8_t>>(attach(R"({"xblick_command":1})"))
                                    : std::nullopt,
                             static_cast<bool>(attach));
            if (not answers.empty() or clock::now() >= end)
            {
                return answers;
            }
            std::this_thread::sleep_for(std::min<clock::duration>(std::chrono::milliseconds(250), end - clock::now()));
        }
    }

    bool timed_out(const zenoh::Reply& reply)
    {
        return not reply.is_ok() and reply.get_err().get_payload().as_string() == "Timeout";
    }

    namespace
    {
        // Waits at most `timeout` until the session knows a queryable of `selector` (NotReached: nothing sent), with
        // the target the query will have (replies_with): a ROS service's complete queryables, else any queryable.
        void wait_reached(const zenoh::Session& session, const std::string& selector,
                          std::chrono::steady_clock::time_point end, std::chrono::milliseconds timeout,
                          bool ros_service)
        {
            zenoh::Session::QuerierOptions options;
            if (ros_service)
            {
                options.target = Z_QUERY_TARGET_ALL_COMPLETE;  // the match of a ROS service call, as it is sent
            }
            zenoh::Querier querier = session.declare_querier(zenoh::KeyExpr(selector), std::move(options));
            while (not querier.get_matching_status().matching)
            {
                if (std::chrono::steady_clock::now() >= end)
                {
                    throw NotReached("not sent: no node serves " + selector + " (none became known within " +
                                     std::to_string(timeout.count()) + " ms)");
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
        }
    }  // namespace

    std::vector<zenoh::Reply> ask_once(const zenoh::Session& session, const std::string& selector,
                                       std::chrono::milliseconds timeout,
                                       const std::optional<std::vector<std::uint8_t>>& payload)
    {
        return ask_once(session, selector, timeout, payload, std::nullopt, Attach{});
    }

    // ------------------------------------------------------------------- a command's node and deadline (0.5.13)

    namespace
    {
        // The command object in an attachment: the rest after ROS's 33 bytes (rule 5.2). An attachment that is no
        // ROS attachment but names the command field cannot be read (invalid); any other is none.
        CommandAttachment attachment_of(const std::optional<std::reference_wrapper<const zenoh::Bytes>>& a,
                                        bool ros_head = true, bool request = false)
        {
            if (not a)
            {
                if (request and ros_head)  // a ROS request always has ROS's attachment (Python's _parse_attachment)
                {
                    CommandAttachment invalid;
                    invalid.kind = CommandAttachment::Kind::invalid;
                    invalid.problem = "its attachment is no ROS attachment: no attachment";
                    return invalid;
                }
                return CommandAttachment{};
            }
            const std::vector<std::uint8_t> bytes = a->get().as_vector();
            if (not ros_head)  // a key of ours: the attachment is our object alone
            {
                return parse_command_attachment(
                    std::string_view(reinterpret_cast<const char*>(bytes.data()), bytes.size()));
            }
            try
            {
                return parse_command_attachment(ros::decode_attachment(bytes).tail);
            }
            catch (const ros::RosError& error)
            {
                const std::string text(bytes.begin(), bytes.end());
                if (not request and
                    text.find(std::string("\"") + std::string(p::kCommandField) + "\"") == std::string::npos)
                {
                    return CommandAttachment{};
                }
                CommandAttachment invalid;
                invalid.kind = CommandAttachment::Kind::invalid;
                invalid.problem = std::string("its attachment is no ROS attachment: ") + error.what();
                return invalid;
            }
        }

        std::string error_schema(const zenoh::Reply& reply)
        {
            if (reply.is_ok())
            {
                return "";
            }
            const std::string encoding = reply.get_err().get_encoding().as_string();
            const auto semicolon = encoding.find(';');
            return semicolon == std::string::npos ? "" : encoding.substr(semicolon + 1);
        }
    }

    std::int64_t command_clock_ns()
    {
        timespec t{};
        if (clock_gettime(CLOCK_BOOTTIME, &t) != 0)
        {
            throw std::runtime_error(std::string("clock_gettime(CLOCK_BOOTTIME): ") + std::strerror(errno));
        }
        return static_cast<std::int64_t>(t.tv_sec) * 1000000000 + t.tv_nsec;
    }

    std::int64_t CommandTarget::deadline_ns(std::chrono::milliseconds timeout) const
    {
        const std::int64_t budget = std::chrono::duration_cast<std::chrono::nanoseconds>(timeout).count();
        if (budget < 0 or budget > p::kCommandMaxAheadNs)
        {
            throw std::invalid_argument("a command's timeout is between 0 and 24 h (a receiver refuses a deadline "
                                        "further ahead)");
        }
        std::int64_t deadline = 0;
        if (__builtin_add_overflow(command_clock_ns(), budget, &deadline) or
            __builtin_add_overflow(deadline, offset_ns, &deadline) or deadline < 0)
        {
            throw std::runtime_error("not sent: the deadline on the node of session " + node +
                                     " is out of range (its clock reading cannot be right)");
        }
        return deadline;
    }

    std::optional<CommandTarget> target_of(const zenoh::Reply& reply, std::int64_t answered_ns, bool ros_head)
    {
        if (not reply.is_ok())
        {
            return std::nullopt;
        }
        const CommandAttachment a = attachment_of(reply.get_ok().get_attachment(), ros_head);
        if (a.kind == CommandAttachment::Kind::none)
        {
            return std::nullopt;
        }
        if (a.kind != CommandAttachment::Kind::ours or a.version != static_cast<std::int64_t>(p::kCommandVersion) or
            not a.zid or a.zid->empty() or not a.clock_ns or *a.clock_ns < 0 or answered_ns < 0)
        {
            const std::string key(reply.get_ok().get_keyexpr().as_string_view());
            throw std::runtime_error("not sent: the answer of " + key + " has a " + std::string(p::kCommandField) +
                                     " attachment this program cannot read");
        }
        return CommandTarget{*a.zid, *a.clock_ns - answered_ns};  // both >= 0: no overflow
    }

    std::vector<zenoh::Reply> ask_once(const zenoh::Session& session, const std::string& selector,
                                       std::chrono::milliseconds timeout,
                                       const std::optional<std::vector<std::uint8_t>>& payload,
                                       const std::optional<CommandTarget>& to)
    {
        return ask_once(session, selector, timeout, payload, to, Attach{});
    }

    std::vector<zenoh::Reply> ask_once(const zenoh::Session& session, const std::string& selector,
                                       std::chrono::milliseconds timeout,
                                       const std::optional<std::vector<std::uint8_t>>& payload,
                                       const std::optional<CommandTarget>& to, const Attach& attach)
    {
        // as replies(): the attachment taken last, so that the deadline is never later than the time Zenoh ends the
        // query
        const auto end = std::chrono::steady_clock::now() + timeout;
        // an Attach writes ROS's 33 bytes before the tail: a ROS service call; without it, a key of ours
        const bool ros_service = static_cast<bool>(attach);
        wait_reached(session, selector, end, timeout, ros_service);
        std::string tail;
        if (to)
        {
            tail = json::write({{std::string(p::kCommandField), static_cast<std::int64_t>(p::kCommandVersion)},
                                {"node", to->node},
                                {"deadline_ns", to->deadline_ns(timeout)}});
        }
        std::optional<std::vector<std::uint8_t>> attachment;
        if (attach)
        {
            attachment = attach(tail);
        }
        else if (not tail.empty())
        {
            attachment = std::vector<std::uint8_t>(tail.begin(), tail.end());
        }
        return replies_with(session, selector, timeout, payload, attachment, ros_service);
    }

    bool expired(const zenoh::Reply& reply)
    {
        return error_schema(reply) == p::kExpired;
    }

    bool not_target(const zenoh::Reply& reply)
    {
        return error_schema(reply) == p::kNotTarget;
    }

    bool checked(const zenoh::Reply& reply, const std::optional<CommandTarget>& to, bool ros_head)
    {
        if (not to or not reply.is_ok())
        {
            return false;
        }
        const CommandAttachment a = attachment_of(reply.get_ok().get_attachment(), ros_head);
        if (a.kind != CommandAttachment::Kind::ours or a.version != static_cast<std::int64_t>(p::kCommandVersion) or
            a.zid != to->node or not a.checked)
        {
            return false;
        }
        const auto& list = *a.checked;
        return std::find(list.begin(), list.end(), "node") != list.end() and
               std::find(list.begin(), list.end(), "deadline") != list.end();
    }

    std::string answer_attachment(const std::string& zid, const std::vector<std::string>& checked)
    {
        return json::write({{std::string(p::kCommandField), static_cast<std::int64_t>(p::kCommandVersion)},
                            {"zid", zid},
                            {"clock_ns", command_clock_ns()},
                            {"checked", checked}});
    }

    CommandQuery::CommandQuery(const zenoh::Query& query, std::string zid, std::string what, bool ros_head,
                               bool command)
        : zid_(std::move(zid)), what_(std::move(what))
    {
        try
        {
            attachment_ = attachment_of(query.get_attachment(), ros_head, true);
        }
        catch (const std::exception& e)  // no input may end a receiver: refused as unreadable
        {
            attachment_.kind = CommandAttachment::Kind::invalid;
            attachment_.problem = std::string("its attachment cannot be read: ") + e.what();
        }
        if (command and attachment_.kind == CommandAttachment::Kind::none and not ros::accepts_plain_command())
        {
            attachment_.kind = CommandAttachment::Kind::invalid;
            attachment_.problem = std::string("it carries no ") + std::string(p::kCommandField) +
                                  " object (node and deadline): a command service takes commands from xblick's "
                                  "API only";
            std::fprintf(stderr, "xblick: %s: a request without xblick's command object (a stock ROS client?) is "
                                 "refused: commands come from xblick's API (docs/integrations/ros2.md#commands)\n",
                         what_.c_str());
        }
    }

    void CommandQuery::check_node()
    {
        if (const auto refusal = refuse_on_receipt(attachment_, zid_))
        {
            throw CommandRefused(refusal->schema, what_ + ": not executed" +
                                                      (refusal->schema == p::kNotTarget ? " here: " : ": ") +
                                                      refusal->reason);
        }
    }

    void CommandQuery::check_deadline()
    {
        check_node();  // cheap, and a check_deadline alone is then complete
        if (const auto refusal = refuse_at_effect(attachment_, command_clock_ns()))
        {
            throw CommandRefused(refusal->schema, what_ + ": not executed: " + refusal->reason);
        }
        if (attachment_.kind == CommandAttachment::Kind::ours)
        {
            checked_ = {"node", "deadline"};
        }
    }

    void refuse(const zenoh::Query& query, const CommandRefused& refused)
    {
        zenoh::Query::ReplyErrOptions options;
        options.encoding = zenoh::Encoding("text/plain;" + refused.schema);
        query.reply_err(zenoh::Bytes(std::string(refused.what())), std::move(options));
    }

    std::vector<std::string> query_info(zenoh::Session& session, const std::string& base,
                                        std::chrono::milliseconds timeout)
    {
        std::vector<std::string> records;
        for (const auto& reply : replies(session, detail::own(session, check_name(base), p::kInfo), timeout))
        {
            if (reply.is_ok())
            {
                records.push_back(reply.get_ok().get_payload().as_string());
            }
        }
        return records;
    }

    bool StreamInfo::offers(const std::string& transport) const
    {
        return std::find(transports.begin(), transports.end(), transport) != transports.end();
    }

    std::vector<StreamInfo> stream_infos(zenoh::Session& session, const std::string& base,
                                         std::chrono::milliseconds timeout)
    {
        std::vector<StreamInfo> out;
        for (const std::string& text : query_info(session, base, timeout))
        {
            const json::Object record = json::parse(text);
            if (json::get<std::int64_t>(record, "v") != static_cast<std::int64_t>(p::kInfoVersion))
            {
                throw ProtocolError(base + ": info record " + text.substr(0, 120) + " is not of version " +
                                    std::to_string(p::kInfoVersion) + "; run the same Durchblick version on both sides");
            }
            StreamInfo s;
            s.kind = json::get<std::string>(record, "kind").value_or("");
            s.xblick = json::get<std::string>(record, "xblick").value_or("");
            s.host = json::get<std::string>(record, "host").value_or("");
            s.transports = json::get<std::vector<std::string>>(record, "transports").value_or(std::vector<std::string>{});
            s.encoding = json::get<std::string>(record, "encoding").value_or("");
            s.frame_id = json::get<std::string>(record, "frame_id").value_or("");
            s.source = json::get<std::string>(record, "source").value_or("");
            s.cuda_device_uuid = json::get<std::string>(record, "cuda_device_uuid").value_or("");
            s.relayed_from = json::get<std::string>(record, "relayed_from").value_or("");
            out.push_back(std::move(s));
        }
        return out;
    }

    FrameMeta parse_frame_attachment(const std::string& attachment)
    {
        detail::Item item;
        if (ros::tail_is_frame(attachment))
        {
            item.tail = attachment;
        }
        const detail::Meta meta = detail::parse_attachment(item);
        return FrameMeta{meta.seq, meta.publish_ns, meta.source};
    }

    namespace detail
    {
        // A sample that does not decode (rule 12.5): with another type hash the subscription stops with a
        // ProtocolError naming both hashes; with the same hash the error as it is (one sample).
        [[noreturn]] void undecodable(Subscription& subscription, const Item& item, const std::exception& error)
        {
            if (not item.other_hash)
            {
                throw;
            }
            const ProtocolError stopped(subscription.base() + ": a sample of type hash " + item.hash +
                                        " does not decode as this reader's type (" + item.reader_hash + "): " +
                                        error.what());
            subscription.fail(std::make_exception_ptr(stopped));
            throw stopped;
        }
    }  // namespace detail

    struct ImageSubscriber::Impl
    {
        SubscriberOptions o;
        zenoh::Session& session;
        std::shared_ptr<detail::Latest> info_latest;
        std::string info_topic;
        std::unique_ptr<ros::Subscriber> info_subscriber;
        mutable std::atomic<bool> info_hinted{false};
        detail::Subscription subscription;
        detail::RingReaders rings;
        std::atomic<std::uint64_t> stale{0};
        std::atomic<std::uint64_t> decoded{0};

        Impl(zenoh::Session& session_, detail::Setup setup, SubscriberOptions options)
            : o(std::move(options)),
              session(session_),
              info_latest(o.camera_info ? std::make_shared<detail::Latest>() : nullptr),
              subscription(session_, "image", std::move(setup), o.local, o.remote, o.cuda_device, std::nullopt,
                           o.strict_hash, o.queue_depth)
        {
        }

        // Once, while a stock publisher's form is read and frames came for kWaitHint but no camera_info: one line
        // naming the CameraInfo topics in ROS's graph (none is taken in its place).
        void hint_info() const
        {
            if (info_hinted.load() or subscription.received() == 0 or not subscription.ros_topic() or
                std::chrono::steady_clock::now() - subscription.started() < detail::kWaitHint)
            {
                return;
            }
            info_hinted.store(true);
            std::set<std::string> others;
            for (const ros::Token& t : subscription.ros_publishers())
            {
                if (t.type_name == std::string(p::kCameraInfoType.name) and t.topic and *t.topic != info_topic)
                {
                    others.insert(*t.topic);
                }
            }
            std::string list;
            for (const std::string& other : others)
            {
                list += (list.empty() ? "" : ", ") + other;
            }
            const std::string line =
                subscription.base() + ": frames, but no CameraInfo on " + info_topic +
                (o.camera_info_topic.empty() ? " (ROS's convention: camera_info beside the image topic)" : "") +
                (others.empty() ? "; ROS's graph has no other CameraInfo topic"
                                : "; CameraInfo topics in ROS's graph: " + list +
                                      "; name one (SubscriberOptions::camera_info_topic)");
            std::fprintf(stderr, "xblick: %s\n", line.c_str());
            std::fflush(stderr);
        }
    };

    ImageSubscriber::ImageSubscriber(zenoh::Session& session, const std::string& base, SubscriberOptions options)
    {
        if (options.remote != Transport::Compressed and options.remote != Transport::Raw)
        {
            throw std::invalid_argument("remote: Compressed or Raw");
        }
        if (options.local != Transport::Auto and options.local != Transport::Shm and options.local != Transport::Cuda)
        {
            throw std::invalid_argument("local: Auto, Shm or Cuda");
        }
        if (not options.camera_info_topic.empty())
        {
            ros::check_ros_name(options.camera_info_topic, "camera_info topic");
            options.camera_info = true;
        }
        detail::Setup setup = detail::setup_of(base, options.transport, options.copy, true);
        const bool ros_topic = setup.ros_topic;
        impl_ = std::make_unique<Impl>(session, std::move(setup), std::move(options));
        Impl& m = *impl_;
        m.subscription.limit_rate(m.o.max_hz);
        m.subscription.keep_recent(m.o.keep_recent);
        if (m.info_latest)
        {
            // the stream's /<base>/camera_info, image_transport's beside a ROS name's image topic, or the one named
            m.info_topic = not m.o.camera_info_topic.empty() ? m.o.camera_info_topic
                           : ros_topic ? ros::camera_info_topic(m.subscription.base())
                                       : detail::topic(m.subscription.base(), p::kCameraInfo);
            m.info_subscriber = detail::stream_reader(session, m.info_topic, p::kCameraInfoType, ros::Reads::Bytes,
                                                      m.info_latest, 0, Transport::Auto, m.o.strict_hash);
        }
    }

    ImageSubscriber::~ImageSubscriber()
    {
        impl_->info_subscriber.reset();  // the rest in the order of Impl's members: the subscription first
    }

    std::optional<Transport> ImageSubscriber::transport() const
    {
        return impl_->subscription.transport();
    }

    std::string ImageSubscriber::transport_reason() const
    {
        return impl_->subscription.transport_reason();
    }

    std::uint64_t ImageSubscriber::received() const
    {
        return impl_->subscription.received();
    }

    std::uint64_t ImageSubscriber::overwritten() const
    {
        return impl_->subscription.overwritten();
    }

    std::uint64_t ImageSubscriber::other_pc_notes() const
    {
        return impl_->subscription.other_pc_notes();
    }

    std::uint64_t ImageSubscriber::stale() const
    {
        return impl_->stale.load();
    }

    std::uint64_t ImageSubscriber::skipped_max_hz() const
    {
        return impl_->subscription.skipped_max_hz();
    }

    std::optional<CameraInfo> ImageSubscriber::camera_info() const
    {
        if (not impl_->info_latest)
        {
            throw std::logic_error("this subscriber was created without camera_info = true");
        }
        if (const std::exception_ptr error = impl_->info_subscriber->error())
        {
            std::rethrow_exception(error);
        }
        auto item = impl_->info_latest->take(false, std::nullopt);
        if (not item)
        {
            impl_->hint_info();
            return std::nullopt;
        }
        try
        {
            return CameraInfo::deserialize(item->payload);
        }
        catch (const std::exception& error)
        {
            if (item->other_hash)
            {
                impl_->info_subscriber->fail(std::make_exception_ptr(
                    ProtocolError(impl_->info_topic + ": a sample of type hash " + item->hash +
                                  " does not decode as this reader's (" + item->reader_hash + "): " + error.what())));
                std::rethrow_exception(impl_->info_subscriber->error());
            }
            throw;
        }
    }

    std::optional<Frame> ImageSubscriber::latest(bool consume, std::optional<std::chrono::milliseconds> timeout)
    {
        Impl& m = *impl_;
        const auto taken = m.subscription.take(consume, timeout);
        if (not taken)
        {
            return std::nullopt;
        }
        return decode(taken->item, taken->transport);
    }

    std::optional<Frame> ImageSubscriber::at(std::int64_t stamp_ns, std::chrono::nanoseconds max_offset)
    {
        const auto recent = impl_->subscription.recent();
        if (not recent)
        {
            return std::nullopt;
        }
        std::shared_ptr<const detail::Item> best;
        std::int64_t best_offset = 0;
        for (const auto& item : recent->first)
        {
            const std::int64_t offset = std::abs(detail::stamp_of(*item) - stamp_ns);
            if (offset <= max_offset.count() and (not best or offset < best_offset))
            {
                best = item;
                best_offset = offset;
            }
        }
        if (not best)
        {
            return std::nullopt;
        }
        return decode(best, best->transport);
    }

    std::vector<std::int64_t> ImageSubscriber::recent_stamps() const
    {
        std::vector<std::int64_t> stamps;
        if (const auto recent = impl_->subscription.recent())
        {
            for (const auto& item : recent->first)
            {
                stamps.push_back(detail::stamp_of(*item));
            }
        }
        return stamps;
    }

    std::uint64_t ImageSubscriber::decoded() const
    {
        return impl_->decoded.load();
    }

    std::optional<ros_cuda::ReceiverStats> ImageSubscriber::ros_gpu_stats() const
    {
        const std::shared_ptr<ros_cuda::Receiver> receiver = impl_->subscription.ros_receiver();
        if (not receiver)
        {
            return std::nullopt;
        }
        return receiver->stats();
    }

    std::optional<Frame> ImageSubscriber::decode(const std::shared_ptr<const detail::Item>& held, Transport t)
    {
        Impl& m = *impl_;
        const detail::Item& item = *held;
        try
        {

        Frame f;
        f.key = item.key;
        f.receive_ns = item.receive_ns;
        const detail::Meta meta = detail::parse_attachment(item);
        f.seq = meta.seq;
        f.publish_ns = meta.publish_ns;
        f.source = meta.source;

        if (t == Transport::Compressed or t == Transport::CompressedDepth)
        {
            const CompressedImage message = CompressedImage::deserialize(item.payload);
            DecodedImage d = decompress(message);
            f.header = message.header;
            f.encoding = d.encoding;
            f.height = d.height;
            f.width = d.width;
            f.step = d.step;
            f.pixels = std::move(d.pixels);
            ++m.decoded;
            return f;
        }
        if (t == Transport::Raw and item.receiver)
        {
            // a stock publisher's CUDA buffer (ros_cuda.hpp Receiver): copied onto this subscriber's GPU
            if (const auto buffer_form = ros_cuda::parse_image_payload(item.payload.data(), item.payload.size()))
            {
                const ros_cuda::ImageHeader& h = buffer_form->header;
                if (h.is_bigendian)
                {
                    throw EncodingError(f.key + ": big-endian images on the GPU are not supported");
                }
                const EncodingInfo enc = encoding_info(h.encoding);
                const std::uint64_t row = static_cast<std::uint64_t>(h.width) * enc.pixel_bytes();
                if (h.step != row)
                {
                    throw EncodingError(f.key + ": GPU frames of ROS publishers need rows without padding: step " +
                                        std::to_string(h.step) + ", row " + std::to_string(row));
                }
                // no overflow: row equals the 32-bit step (checked above), so row * height < 2^64
                if (buffer_form->descriptor.size != row * h.height)
                {
                    throw EncodingError(f.key + ": a CUDA buffer of " + std::to_string(buffer_form->descriptor.size) +
                                        " bytes for a " + std::to_string(h.width) + "x" + std::to_string(h.height) +
                                        " " + h.encoding + " image");
                }
                std::shared_ptr<DeviceBuffer> buffer = item.receiver->take(buffer_form->descriptor);
                for (const ros_cuda::Note& note : item.receiver->notes())
                {
                    std::fprintf(stderr, "xblick: %s\n", note.text.c_str());
                }
                if (not buffer)
                {
                    ++m.stale;
                    return std::nullopt;
                }
                f.header.stamp.sec = h.sec;
                f.header.stamp.nanosec = h.nanosec;
                f.header.frame_id = h.frame_id;
                f.encoding = h.encoding;
                f.height = h.height;
                f.width = h.width;
                f.step = h.step;
                f.device_ptr = buffer->ptr();
                f.device = buffer->device();
                f.owner = std::move(buffer);
                ++m.decoded;
                return f;
            }
        }
        if (t == Transport::Raw)
        {
            const Image message = Image::deserialize(item.payload);
            if (message.is_bigendian)
            {
                throw EncodingError(f.key + ": big-endian images are not supported in C++");
            }
            const EncodingInfo enc = encoding_info(message.encoding);
            if (message.step < message.width * static_cast<std::uint32_t>(enc.pixel_bytes()) or
                message.data.size() < static_cast<std::size_t>(message.step) * message.height)
            {
                throw EncodingError(f.key + ": the image's data does not fit its size and step");
            }
            f.header = message.header;
            f.encoding = message.encoding;
            f.height = message.height;
            f.width = message.width;
            f.step = message.step;
            f.view = message.data.data();  // into the payload, which the frame keeps
            f.owner = held;
            ++m.decoded;
            return f;
        }

        // ring transports: the descriptor says where the frame is
        RingImage* d = nullptr;
        ShmImage shm;
        CudaImage cuda;
        if (t == Transport::Shm)
        {
            shm = ShmImage::deserialize(item.payload);
            d = &shm;
        }
        else
        {
            cuda = CudaImage::deserialize(item.payload);
            d = &cuda;
        }
        if (d->host != m.subscription.host())
        {
            return std::nullopt;  // a note of another PC is dropped (rule 6.2.7)
        }
        const EncodingInfo enc = encoding_info(d->encoding);
        const std::uint32_t row = d->width * static_cast<std::uint32_t>(enc.pixel_bytes());
        if (d->step != row or d->is_bigendian)
        {
            throw std::runtime_error(m.subscription.base() + ": ring frames have little-endian rows without padding");
        }
        f.header = d->header;
        f.encoding = d->encoding;
        f.height = d->height;
        f.width = d->width;
        f.step = d->step;
        const std::uint64_t nbytes = static_cast<std::uint64_t>(row) * d->height;
        std::optional<detail::RingData> data = t == Transport::Shm
                                                   ? m.rings.host(shm.segment, d->slot, d->seq, nbytes, m.o.copy)
                                                   : m.rings.cuda(cuda.endpoint, d->slot, d->seq, m.o.copy, m.o.cuda_device);
        if (not data)
        {
            ++m.stale;
            return std::nullopt;
        }
        f.pixels = std::move(data->bytes);
        f.view = data->view;
        f.device_ptr = data->device_ptr;
        f.device = data->device;
        f.owner = std::move(data->owner);
        f.valid = std::move(data->valid);
        ++m.decoded;
        return f;
        }
        catch (const std::exception& error)
        {
            detail::undecodable(m.subscription, item, error);
        }
    }
}  // namespace xblick
