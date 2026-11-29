#include "stream.hpp"

#include <limits>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <set>
#include <stdexcept>

#include "xblick/version.hpp"
#include "json.hpp"

namespace xblick::detail
{
    namespace p = protocol;

    std::int64_t now_ns()
    {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
                   std::chrono::system_clock::now().time_since_epoch())
            .count();
    }

    std::string topic(const std::string& base, std::string_view suffix)
    {
        std::string b = base;
        b.erase(0, b.find_first_not_of('/'));
        return "/" + b + (suffix.empty() ? "" : "/" + std::string(suffix));
    }

    std::string own(const zenoh::Session& session, const std::string& base, std::string_view suffix)
    {
        return ros::own_key(session, base + "/" + std::string(suffix));
    }

    namespace
    {
        std::string random_id()  // 16 hex digits
        {
            static const char* digits = "0123456789abcdef";
            std::random_device random;
            std::string id;
            for (int i = 0; i < 4; ++i)
            {
                const std::uint32_t value = random();
                for (int shift = 28; shift >= 0; shift -= 4)
                {
                    id += digits[(value >> shift) & 0xF];
                }
            }
            return id;
        }
    }  // namespace

    std::string alive_key(const zenoh::Session& session, const std::string& base, const std::string& host)
    {
        return own(session, base, p::kInfo) + "/" + host + "/" + random_id();
    }

    std::string want_key(const zenoh::Session& session, const std::string& base, const std::string& host)
    {
        return own(session, base, p::kWant) + "/" + host + "/" + random_id();
    }

    std::string ring_gpu(const std::string& base, int cuda_device)
    {
        const std::string uuid = cuda_device_uuid(cuda_device);
        if (uuid.empty())
        {
            throw std::runtime_error(base + ": a publisher with cuda_device " + std::to_string(cuda_device) +
                                     " needs the CUDA driver (libcuda.so.1)");
        }
        return uuid;
    }

    std::string FrameAttachment::json(std::int64_t publish_ns) const
    {
        if (not zid.empty())  // diagnostics (rule 5.2.2)
        {
            return json::write({{"v", static_cast<std::int64_t>(p::kAttachmentVersion)},
                                {"seq", seq},
                                {"publish_ns", publish_ns},
                                {"source", source},
                                {"zid", zid}});
        }
        return json::write({{"v", static_cast<std::int64_t>(p::kAttachmentVersion)},
                            {"seq", seq},
                            {"publish_ns", publish_ns},
                            {"source", source},
                            {"publish_called_ns", called_ns}});
    }

    ros::Publisher::Tail FrameAttachment::tail() const
    {
        return [copy = *this](std::int64_t publish_ns) { return copy.json(publish_ns); };
    }

    FrameAttachment frame_attachment(std::int64_t seq, const std::string& source)
    {
        return FrameAttachment{seq, source, now_ns(), {}};
    }

    // ----------------------------------------------------------------------------------------------- Latest

    void Latest::move(int to)
    {
        std::lock_guard lock(mutex);
        if (route != 0)
        {
            old = route;
        }
        route = to;
    }

    bool Latest::wait_moved(std::chrono::milliseconds timeout)
    {
        std::unique_lock lock(mutex);
        return cv.wait_for(lock, timeout, [&] { return not old.has_value(); });
    }

    void Latest::leave_old()
    {
        std::lock_guard lock(mutex);
        leave_old_locked();
    }

    void Latest::leave_old_locked()
    {
        if (old)
        {
            old.reset();
            compare_until = std::chrono::steady_clock::now() + kHandover;
            cv.notify_all();
        }
    }

    void Latest::offer(std::shared_ptr<Item> made, int from)
    {
        // a sample without a header is refused when it is read
        const std::optional<std::int64_t> stamp =
            made->payload.size() >= 12 ? std::optional<std::int64_t>(stamp_of(*made)) : std::nullopt;
        std::lock_guard lock(mutex);
        if (from != route and from != old)
        {
            return;  // of a route left already: its frames come by the new route
        }
        if (from == route)
        {
            leave_old_locked();
        }
        const bool compare = old or (compare_until and std::chrono::steady_clock::now() < *compare_until);
        constexpr std::int64_t window = std::chrono::duration_cast<std::chrono::nanoseconds>(kHandover).count();
        // a restart (far back) only by the route that is kept: the old one's frames come again by the new one
        if (compare and stamp and newest_stamp and *stamp <= *newest_stamp and
            (from != route or *newest_stamp - window <= *stamp))
        {
            ++duplicates;  // the same frame by the other route
            return;
        }
        if (from == route)
        {
            // newer than the frames of the old route, or a restart: none of its later samples is one of them
            compare_until.reset();
        }
        newest_stamp = stamp;
        if (depth > 1)
        {
            queue.push_back(made);
            while (queue.size() > depth)
            {
                queue.pop_front();
                if (keep == 0)
                {
                    ++overwritten;
                }
            }
        }
        else if (fresh and keep == 0)  // with keep a replaced sample stays in recent, available to at(): not lost
        {
            ++overwritten;
        }
        if (keep > 0)
        {
            recent.push_back(made);
            while (recent.size() > keep)
            {
                recent.pop_front();
            }
        }
        item = std::move(made);
        fresh = true;
        ++received;
        cv.notify_all();
    }

    std::int64_t stamp_of(const Item& item)
    {
        if (item.payload.size() < 12)
        {
            throw ProtocolError(item.key + ": a sample of " + std::to_string(item.payload.size()) +
                                " bytes has no header");
        }
        std::int32_t sec;
        std::uint32_t nanosec;
        std::memcpy(&sec, item.payload.data() + 4, 4);
        std::memcpy(&nanosec, item.payload.data() + 8, 4);
        return static_cast<std::int64_t>(sec) * 1'000'000'000 + nanosec;
    }

    std::shared_ptr<const Item> Latest::take(bool consume, std::optional<std::chrono::milliseconds> timeout)
    {
        std::unique_lock lock(mutex);
        if (timeout and not fresh)
        {
            cv.wait_for(lock, *timeout, [this] { return fresh; });
        }
        if (not item or (consume and not fresh))
        {
            return nullptr;
        }
        if (consume and depth > 1)
        {
            std::shared_ptr<const Item> oldest = std::move(queue.front());
            queue.pop_front();
            fresh = not queue.empty();
            return oldest;
        }
        if (consume)
        {
            fresh = false;
        }
        return item;
    }

    namespace
    {
        std::shared_ptr<Item> item_of(std::vector<std::uint8_t>&& payload, const ros::Received& r, Transport t)
        {
            auto made = std::make_shared<Item>();
            made->payload = std::move(payload);
            made->tail = r.attachment.tail;
            made->key = r.key;
            made->hash = r.hash;
            made->other_hash = r.other_hash;
            made->receive_ns = now_ns();
            made->transport = t;
            return made;
        }
    }  // namespace

    std::unique_ptr<ros::Subscriber> stream_reader(zenoh::Session& session, const std::string& topic,
                                                   const p::MessageType& type, ros::Reads reads,
                                                   std::shared_ptr<Latest> latest, int route, Transport transport,
                                                   std::optional<bool> strict, std::optional<int> cuda_device,
                                                   const std::vector<ros::Token>& publishers, const ros::Qos& qos)
    {
        const std::shared_ptr<ros::Ros> part = ros::of(session);
        const std::string reader_hash = ros::hash_of(std::string(type.name));
        if (cuda_device)
        {
            return std::make_unique<ros::Subscriber>(
                session, *part, part->node(), topic, std::string(type.name),
                [latest, route, transport, reader_hash](std::vector<std::uint8_t>&& payload, const ros::Received& r,
                                                        const std::shared_ptr<ros_cuda::Receiver>& receiver) {
                    auto made = item_of(std::move(payload), r, transport);
                    made->reader_hash = reader_hash;
                    made->receiver = receiver;
                    latest->offer(std::move(made), route);
                },
                *cuda_device, publishers, qos, strict);
        }
        // A ring note that names another PC is dropped as it comes (rule 6.2.7), before it takes the place of this PC's
        // note of the same frame; counted (Latest::other_pc_notes) and said once. The reader subscribes to the ring
        // address of its own PC only, so it is no normal case: a publisher that puts such a note on this PC's address.
        const bool image = std::string(type.name) == std::string(p::kImageType.name);
        // (a note that does not decode goes on: its frame's decoding says so, as for every other sample)
        const auto other_pc = [reads, image, host = host_id()](const std::vector<std::uint8_t>& payload)
            -> std::optional<std::string> {
            try
            {
                std::string named;
                switch (reads)
                {
                    case ros::Reads::Shm:
                        named = image ? ShmImage::deserialize(payload).host : ShmPointCloud2::deserialize(payload).host;
                        break;
                    case ros::Reads::Cuda:
                        named = image ? CudaImage::deserialize(payload).host
                                      : CudaPointCloud2::deserialize(payload).host;
                        break;
                    default: return std::nullopt;
                }
                return named != host ? std::optional<std::string>(named) : std::nullopt;
            }
            catch (const std::exception&)
            {
                return std::nullopt;
            }
        };
        return std::make_unique<ros::Subscriber>(
            session, *part, part->node(), topic, std::string(type.name),
            [latest, route, transport, reader_hash, other_pc, topic](std::vector<std::uint8_t>&& payload,
                                                                     const ros::Received& r) {
                if (const std::optional<std::string> named = other_pc(payload))
                {
                    ++latest->other_pc_notes;
                    if (not latest->other_pc_said.exchange(true))
                    {
                        std::fprintf(stderr,
                                     "%s: a ring note that names PC %.8s came on the %s address of this PC (%.8s), "
                                     "dropped (and every further one, counted): its publisher puts notes on the "
                                     "address of a PC other than its ring's\n",
                                     topic.c_str(), named->c_str(), to_string(transport), host_id().c_str());
                    }
                    return;
                }
                auto made = item_of(std::move(payload), r, transport);
                made->reader_hash = reader_hash;
                latest->offer(std::move(made), route);
            },
            qos, reads, strict);
    }

    std::optional<int> ros_cuda_device(const p::MessageType& type, std::optional<int> cuda_device)
    {
        if (not cuda_device or std::string(type.name) != std::string(p::kImageType.name) or
            not ros_cuda::enabled_by_environment())
        {
            return std::nullopt;
        }
        return cuda_device;
    }

    const Form* Forms::of(Transport t) const
    {
        const auto found = std::find_if(all.begin(), all.end(), [t](const Form& f) { return f.transport == t; });
        return found == all.end() ? nullptr : &*found;
    }

    Setup setup_of(const std::string& base, Transport transport, bool copy, bool image)
    {
        Setup s;
        s.transport = transport;
        s.ros_topic = ros::is_topic(base);
        if (s.ros_topic)
        {
            const std::string t = ros::check_ros_name(base);
            s.base = t;
            s.forms.all.push_back({Transport::Raw, t, image ? &p::kImageType : &p::kPointCloud2Type});
            s.forms.stock.push_back(Transport::Raw);
            if (image)
            {
                s.forms.all.push_back({Transport::Compressed, ros::compressed_topic(t), &p::kCompressedImageType});
                s.forms.all.push_back(
                    {Transport::CompressedDepth, ros::compressed_depth_topic(t), &p::kCompressedImageType});
                s.forms.stock.push_back(Transport::Compressed);
                s.forms.stock.push_back(Transport::CompressedDepth);
            }
            if (transport == Transport::Shm or transport == Transport::Cuda or not s.forms.of(transport))
            {
                if (transport != Transport::Auto)
                {
                    throw std::invalid_argument(t + " is a ROS 2 topic: transport auto, raw" +
                                                std::string(image ? ", compressed or compressed_depth" : "") +
                                                ", not " + to_string(transport));
                }
            }
        }
        else
        {
            s.base = check_name(base);
            const std::string_view data = image ? p::kImageRaw : p::kCloud;
            const p::MessageType* type = image ? &p::kImageType : &p::kPointCloud2Type;
            s.forms.all.push_back({Transport::Raw, topic(s.base, data), type});
            s.forms.all.push_back({Transport::Shm, topic(s.base, data), type, ros::Reads::Shm});
            s.forms.all.push_back({Transport::Cuda, topic(s.base, data), type, ros::Reads::Cuda});
            if (image)
            {
                s.forms.all.push_back({Transport::Compressed, topic(s.base, p::kCompressed), &p::kCompressedImageType});
                s.forms.all.push_back(
                    {Transport::CompressedDepth, topic(s.base, p::kCompressedDepth), &p::kCompressedImageType});
                s.forms.stock = {Transport::Raw, Transport::Compressed, Transport::CompressedDepth};
            }
            else
            {
                s.forms.all.push_back(
                    {Transport::Compressed, topic(s.base, p::kCloudCompressed), &p::kCompressedPointCloud2Type});
                s.forms.stock = {Transport::Raw};
            }
            if (transport != Transport::Auto and not s.forms.of(transport))
            {
                throw std::invalid_argument(std::string("transport ") + to_string(transport) + " is no form of " +
                                            (image ? "an image" : "a point cloud") + " stream");
            }
        }
        if (not copy and transport != Transport::Shm and transport != Transport::Cuda and
            transport != Transport::Auto)
        {
            throw std::invalid_argument("copy = false is for the shm and cuda transports (and auto)");
        }
        return s;
    }

    Meta parse_attachment(const Item& item)
    {
        Meta meta;
        if (item.tail.empty())
        {
            return meta;
        }
        const json::Object o = json::parse(item.tail);  // checked by ros::Subscriber (tail_is_ours)
        meta.seq = json::get<std::int64_t>(o, "seq");
        meta.publish_ns = json::get<std::int64_t>(o, "publish_ns");
        meta.source = json::get<std::string>(o, "source").value_or("");
        return meta;
    }

    // ----------------------------------------------------------------------------------------- Subscription

    namespace
    {
        constexpr int kSettleRounds = 3;  // info queries after a publisher came or went (its queryable can lag)
    }

    Subscription::Subscription(zenoh::Session& session, std::string kind, Setup setup, Transport local,
                               Transport remote, std::optional<int> cuda_device, std::optional<Transport> remote_else,
                               std::optional<bool> strict, std::size_t queue_depth, Used used)
        : session_(session),
          base_(std::move(setup.base)),
          kind_(std::move(kind)),
          requested_(setup.transport),
          local_(local),
          remote_(remote),
          remote_else_(remote_else),
          cuda_device_(cuda_device),
          strict_(strict),
          queue_depth_(queue_depth),
          host_(host_id())
    {
        if (queue_depth_ < 1 or queue_depth_ > static_cast<std::size_t>(std::numeric_limits<int>::max()))
        {
            throw std::invalid_argument(base_ + ": queue_depth " + std::to_string(queue_depth_) +
                                        ": a reader keeps at least 1 sample");
        }
        latest_->depth = queue_depth_;  // before any reader is made
        forms_ = std::move(setup.forms);
        ros_topic_ = setup.ros_topic;
        used_ = std::move(used);
        const int domain = ros::of(session_)->domain();
        if (ros_topic_)
        {
            // made now, so that it knows the publishers when it is asked; Auto on a ROS name chooses again whenever
            // a publisher comes or goes
            graph_ = std::make_shared<ros::Graph>(session_, domain,
                                                  requested_ == Transport::Auto
                                                      ? std::function<void()>([this] { recheck(); })
                                                      : std::function<void()>());
        }
        if (requested_ == Transport::Auto)
        {
            if (not ros_topic_)
            {
                zenoh::Session::LivelinessSubscriberOptions options;
                options.history = true;
                alive_.emplace(session_.liveliness_declare_subscriber(
                    zenoh::KeyExpr(own(session_, base_, p::kInfo) + "/**"), [this](const zenoh::Sample&) { recheck(); },
                    zenoh::closures::none, std::move(options)));
            }
            chooser_ = std::thread([this] { choose(); });
        }
        else
        {
            // a ROS name's forms are a stock publisher's (its CUDA buffers too)
            use(requested_, ros_topic_);
        }
    }

    Subscription::~Subscription()
    {
        closed_.store(true);
        recheck();
        if (chooser_.joinable())
        {
            chooser_.join();
        }
        alive_.reset();
        want_.reset();
        std::shared_ptr<ros::Graph> graph;
        {
            std::lock_guard lock(mutex_);
            reader_.reset();
            graph = std::move(graph_);
        }
        graph.reset();  // its listener (recheck) ends with it
    }

    std::vector<ros::Token> Subscription::ros_publishers(const std::optional<std::string>& topic) const
    {
        std::shared_ptr<ros::Graph> graph;
        {
            std::lock_guard lock(mutex_);
            graph = graph_;
        }
        return graph ? graph->publishers(topic) : std::vector<ros::Token>{};
    }

    std::shared_ptr<ros_cuda::Receiver> Subscription::ros_receiver() const
    {
        std::lock_guard lock(mutex_);
        return reader_ ? reader_->receiver() : nullptr;
    }

    void Subscription::recheck()
    {
        {
            std::lock_guard lock(recheck_mutex_);
            recheck_ = true;
        }
        recheck_cv_.notify_all();
    }

    void Subscription::fail(std::exception_ptr error)
    {
        std::lock_guard lock(mutex_);
        if (not error_)
        {
            error_ = std::move(error);
        }
        chosen_cv_.notify_all();
    }

    // Reads the stream by `t` from now on (`stock`: a stock publisher's form, whose images a reader with a GPU takes
    // as CUDA buffers). With a form in use already, both are read until the new one delivered its first frame (at
    // most kHandover: a stream that sends nothing loses nothing), each frame handed out once.
    void Subscription::use(Transport t, bool stock)
    {
        std::unique_ptr<ros::Subscriber> old;
        {
            std::lock_guard lock(mutex_);
            const Form* form = forms_.of(t);
            if (form == nullptr)
            {
                throw std::logic_error(base_ + ": no form " + to_string(t));
            }
            const int route = ++route_;
            old = std::move(reader_);
            latest_->move(route);
            reader_ = stream_reader(session_, form->topic, *form->type, form->reads, latest_, route, t, strict_,
                                    stock and form->reads == ros::Reads::Bytes
                                        ? ros_cuda_device(*form->type, cuda_device_)
                                        : std::nullopt,
                                    graph_ ? graph_->publishers(form->topic) : std::vector<ros::Token>{},
                                    ros::kStreamQos.with_depth(static_cast<int>(queue_depth_)));
            transport_ = t;
            using_ = std::make_pair(t, stock);
            stock_.store(stock);
        }
        chosen_cv_.notify_all();
        if (used_)
        {
            used_(t);
        }
        if (not old)
        {
            return;
        }
        const auto end = std::chrono::steady_clock::now() + kHandover;
        while (not closed_.load() and std::chrono::steady_clock::now() < end and
               not latest_->wait_moved(std::chrono::milliseconds(50)))
        {
        }
        // before the subscriber goes: Zenoh can still hand over a sample of the old one while it is undeclared
        latest_->leave_old();
        old.reset();
    }

    // Takes the form a stock publisher offers now (of the form's type; never a program of ours, whose forms its info
    // record names), in the order of forms_.stock, when it is not the one in use. True when one is offered.
    bool Subscription::choose_stock(const std::string& why)
    {
        std::shared_ptr<ros::Graph> graph;
        {
            std::lock_guard lock(mutex_);
            graph = graph_;
        }
        std::optional<Transport> chosen;
        for (const Transport t : forms_.stock)
        {
            const Form& form = *forms_.of(t);
            for (const ros::Token& token : graph->publishers(form.topic))
            {
                if (token.type_name == std::string(form.type->name) and not graph->by_xblick(token.zid))
                {
                    chosen = t;
                    break;
                }
            }
            if (chosen)
            {
                break;
            }
        }
        if (not chosen)
        {
            return false;
        }
        if (not using_ or *using_ != std::make_pair(*chosen, true))
        {
            {
                std::lock_guard lock(mutex_);
                reason_ = std::string(to_string(*chosen)) + " (" + (why.empty() ? "a stock publisher" : why) + ")";
            }
            use(*chosen, true);
        }
        return true;
    }

    // Once, kWaitHint after the start without a sample, for a subscription that reads or looks for a stock
    // publisher's form: a stock publisher of its topic with another type is a ProtocolError, a ROS name that is no
    // topic but has topics of the kind below it a std::invalid_argument naming them; both kept and thrown by take()
    // (Python's _check_ros).
    void Subscription::check_ros()
    {
        if (ros_checked_.load() or std::chrono::steady_clock::now() - started_ < kWaitHint)
        {
            return;
        }
        std::shared_ptr<ros::Graph> graph;
        std::optional<Transport> in_use;
        {
            std::lock_guard lock(mutex_);
            std::lock_guard inner(latest_->mutex);
            if (latest_->received > 0)
            {
                return;
            }
            graph = graph_;
            in_use = transport_;
        }
        const bool in_stock = in_use and stock_.load();
        if (not(ros_topic_ or in_stock) or not graph)
        {
            return;
        }
        ros_checked_.store(true);
        const auto join = [](const std::set<std::string>& items) {
            std::string out;
            for (const std::string& item : items)
            {
                out += (out.empty() ? "" : ", ") + item;
            }
            return out;
        };
        std::set<std::string> kinds;
        for (const Transport t : forms_.stock)
        {
            kinds.insert(std::string(forms_.of(t)->type->name));
        }
        for (const Transport t : forms_.stock)
        {
            const Form& form = *forms_.of(t);
            if (in_use and form.transport != *in_use)
            {
                continue;
            }
            const std::string reads(form.type->name);
            std::set<std::string> other;
            for (const ros::Token& token : graph->publishers(form.topic))
            {
                if (token.type_name and *token.type_name != reads)
                {
                    other.insert(*token.type_name);
                }
            }
            if (not other.empty())
            {
                std::string hint;
                const auto ends_with = [&](std::string_view last) {
                    const std::string suffix = "/" + std::string(last);
                    return form.topic.size() > suffix.size() and
                           form.topic.compare(form.topic.size() - suffix.size(), suffix.size(), suffix) == 0;
                };
                const bool compressed_only = other == std::set<std::string>{"sensor_msgs/msg/CompressedImage"};
                if (compressed_only and ends_with(ros::kCompressedTopic))
                {
                    hint = ": image_transport's compressed topic of " + form.topic.substr(0, form.topic.rfind('/')) +
                           ", which transport compressed reads";
                }
                else if (compressed_only and ends_with(ros::kCompressedDepthTopic))
                {
                    hint = ": image_transport's compressedDepth topic of " +
                           form.topic.substr(0, form.topic.rfind('/')) + ", which transport compressed_depth reads";
                }
                const ProtocolError error(form.topic + ": its ROS publishers send " + join(other) +
                                          ", this subscriber reads " + reads + hint);
                std::lock_guard lock(mutex_);
                error_ = std::make_exception_ptr(error);
                throw error;
            }
        }
        if (ros_topic_ and std::none_of(forms_.stock.begin(), forms_.stock.end(), [&](Transport t) {
                return not graph->publishers(forms_.of(t)->topic).empty();
            }))
        {
            std::set<std::string> below;
            for (const ros::Token& token : graph->publishers())
            {
                if (token.type_name and kinds.contains(*token.type_name) and token.topic and
                    token.topic->rfind(base_ + "/", 0) == 0)
                {
                    below.insert(*token.topic);
                }
            }
            if (not below.empty())
            {
                const std::invalid_argument error(base_ + ": no ROS topic of this name, and these are below it: " +
                                                  join(below) + "; name one of them");
                std::lock_guard lock(mutex_);
                error_ = std::make_exception_ptr(error);
                throw error;
            }
        }
    }

    // The chooser's thread: chooses when a publisher is found and again whenever one comes or goes (recheck()).
    // Without a publisher it asks every 0.5 s (a publisher without a liveliness token is found this way).
    void Subscription::choose()
    {
        try
        {
            int settle = 0;
            while (not closed_.load())
            {
                {
                    std::lock_guard lock(recheck_mutex_);
                    recheck_ = false;
                }
                if (ros_topic_)  // a ROS name: stock publishers only, told by the graph's listener
                {
                    choose_stock("");
                    std::unique_lock lock(recheck_mutex_);
                    recheck_cv_.wait_for(lock, kRosRecheck, [this] { return recheck_ or closed_.load(); });
                    continue;
                }
                bool found = false;
                bool local = false;
                bool cuda = false;
                bool remote_missing = false;  // a source (not a relay) offers no `remote_` form
                bool source_ring_here = false;  // a source (not a relay) has a ring on this PC
                bool depth_only = true;         // every source offers compressed_depth and no compressed
                std::string remote_host;
                std::string ring_uuid;  // the GPU of the publisher's CUDA ring
                for (const std::string& text : query_info(session_, base_))
                {
                    const json::Object record = json::parse(text);
                    if (json::get<std::int64_t>(record, "v") != static_cast<std::int64_t>(p::kInfoVersion))
                    {
                        throw ProtocolError(base_ + ": info record " + text.substr(0, 120) + " is not of version " +
                                            std::to_string(p::kInfoVersion) +
                                            "; run the same xblick version on both sides");
                    }
                    const auto kind = json::get<std::string>(record, "kind");
                    if (kind != kind_)
                    {
                        throw ProtocolError(base_ + " is a stream of kind '" + kind.value_or("") + "', this subscriber "
                                            "reads '" + kind_ + "'");
                    }
                    found = true;
                    const auto transports =
                        json::get<std::vector<std::string>>(record, "transports").value_or(std::vector<std::string>{});
                    const auto offers = [&](const char* t) {
                        return std::find(transports.begin(), transports.end(), t) != transports.end();
                    };
                    if (json::get<std::string>(record, "host") == host_ and offers("shm"))
                    {
                        local = true;
                        cuda = offers("cuda");
                        ring_uuid = json::get<std::string>(record, "cuda_device_uuid").value_or("");
                        source_ring_here =
                            source_ring_here or json::get<std::string>(record, "relayed_from").value_or("").empty();
                    }
                    // a relay (xblick-relay) offers only its own PC's rings: the network forms are the source's
                    if (json::get<std::string>(record, "relayed_from").value_or("").empty())
                    {
                        const bool depth = offers("compressed_depth") and not offers("compressed");
                        depth_only = depth_only and depth;
                        // a reader with remote compressed takes compressed_depth where the record offers it alone
                        const bool has = remote_ == Transport::Compressed ? offers("compressed") or depth
                                                                          : offers(to_string(remote_));
                        if (not has)
                        {
                            remote_missing = true;
                            remote_host = json::get<std::string>(record, "host").value_or("");
                        }
                    }
                }
                if (found and not closed_.load())
                {
                    // the want token while the stream has no source with a ring on this PC: this PC's relay
                    // (xblick-relay, where one runs) then brings the stream into rings here
                    if (not source_ring_here and not want_)
                    {
                        want_.emplace(
                            session_.liveliness_declare_token(zenoh::KeyExpr(want_key(session_, base_, host_))));
                    }
                    else if (source_ring_here and want_)
                    {
                        want_.reset();
                    }
                    std::string why;
                    Transport t = remote_;
                    if (not local)
                    {
                        if (remote_missing and remote_else_)
                        {
                            t = *remote_else_;
                        }
                        else if (remote_missing)
                        {
                            // as Python's ImageSubscriber: say so instead of waiting for frames that never come
                            throw ProtocolError(base_ + ": its publisher on PC " + remote_host.substr(0, 8) +
                                                " offers no " + to_string(remote_) + " transport (a stream without "
                                                "that form: subscribe with " +
                                                (remote_ == Transport::Compressed ? "raw" : "compressed") + ")");
                        }
                        else if (t == Transport::Compressed and depth_only and forms_.of(Transport::CompressedDepth))
                        {
                            t = Transport::CompressedDepth;
                        }
                        why = "publisher on another PC";
                    }
                    else if (local_ == Transport::Shm)
                    {
                        t = Transport::Shm, why = "asked for";
                    }
                    else if (local_ == Transport::Cuda)  // the CUDA ring where the publisher offers one
                    {
                        t = cuda ? Transport::Cuda : Transport::Shm;
                        why = cuda ? "asked for" : "publisher offers no CUDA ring";
                    }
                    else  // Auto: the CUDA ring if this process sees its GPU
                    {
                        const std::string mine = cuda and cuda_device_ ? cuda_device_uuid(*cuda_device_) : "";
                        // the ring on another GPU of this PC: copied from GPU to GPU if this process sees that GPU
                        const bool same = not mine.empty() and mine == ring_uuid;
                        const bool reachable = not mine.empty() and (same or cuda_device_ordinal(ring_uuid) >= 0);
                        t = cuda and reachable ? Transport::Cuda : Transport::Shm;
                        why = not cuda_device_  ? "this subscriber takes frames as arrays in host memory"
                              : not cuda        ? "publisher offers no CUDA ring"
                              : mine.empty()    ? "no CUDA device here"
                              : same            ? "on this subscriber's GPU"
                              : reachable       ? "on GPU " + ring_uuid.substr(0, 8) +
                                                      ", copied to this subscriber's GPU"
                                                : "the CUDA ring is on GPU " + ring_uuid.substr(0, 8) +
                                                      ", which this process does not see";
                    }
                    if (not using_ or *using_ != std::make_pair(t, false))
                    {
                        {
                            std::lock_guard lock(mutex_);
                            reason_ = std::string(to_string(t)) + " (" + why + ")";
                        }
                        use(t, false);
                    }
                }
                else if (not found and not closed_.load())
                {
                    // no publisher of ours answers: a stock publisher's form (a ROS camera, ros2 bag play); ours keep
                    // priority, the next round with an answer takes them. The graph is made at the first need: a
                    // stream of ours that answers never needs it
                    {
                        std::lock_guard lock(mutex_);
                        if (not graph_)
                        {
                            graph_ = std::make_shared<ros::Graph>(session_, ros::of(session_)->domain());
                        }
                    }
                    choose_stock("only a stock publisher offers it");
                }
                std::unique_lock lock(recheck_mutex_);
                const auto woken = [this] { return recheck_ or closed_.load(); };
                bool event = true;
                if (not found or settle > 0)
                {
                    event = recheck_cv_.wait_for(lock, std::chrono::milliseconds(500), woken);
                }
                else
                {
                    recheck_cv_.wait(lock, woken);
                }
                if (event)
                {
                    settle = kSettleRounds;
                }
                else if (settle > 0)
                {
                    --settle;
                }
            }
        }
        catch (...)
        {
            std::lock_guard lock(mutex_);
            error_ = std::current_exception();
            chosen_cv_.notify_all();
        }
    }

    std::optional<Subscription::Taken> Subscription::take(bool consume,
                                                          std::optional<std::chrono::milliseconds> timeout)
    {
        const auto start = std::chrono::steady_clock::now();
        {
            std::lock_guard lock(mutex_);
            if (error_)
            {
                std::rethrow_exception(error_);
            }
            if (reader_)
            {
                if (const std::exception_ptr stopped = reader_->error())  // a strict reader's different hash
                {
                    error_ = stopped;
                    std::rethrow_exception(error_);
                }
            }
        }
        check_ros();
        std::shared_ptr<Latest> source;
        {
            std::unique_lock lock(mutex_);
            const auto ready = [this] { return transport_.has_value() or error_ != nullptr; };
            if (not ready())
            {
                if (not timeout or not chosen_cv_.wait_for(lock, *timeout, ready))
                {
                    return std::nullopt;
                }
            }
            if (error_)
            {
                std::rethrow_exception(error_);
            }
            source = latest_;
        }
        while (true)
        {
            std::optional<std::chrono::milliseconds> remaining;
            if (timeout)
            {
                const auto spent =
                    std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start);
                remaining = std::max(std::chrono::milliseconds(0), *timeout - spent);
            }
            std::shared_ptr<const Item> item = source->take(consume, remaining);
            if (not item)
            {
                return std::nullopt;
            }
            if (consume and period_ns_ > 0)
            {
                const std::int64_t stamp = stamp_of(*item);  // the stamp, not decoded
                const std::int64_t period = stamp / period_ns_;
                if (last_period_ == period)
                {
                    ++skipped_max_hz_;  // not decoded, its ring not read: the next within the timeout
                    // stamps that do not advance (a stock publisher's zero or fixed header.stamp; ours always stamp):
                    // all in one period, none handed out after the first; said once, as Python's Subscription
                    stuck_ = stamp == last_stamp_ ? stuck_ + 1 : 0;
                    if (stuck_ == kStuckFrames and not stuck_said_)
                    {
                        stuck_said_ = true;
                        std::fprintf(stderr,
                                     "xblick: %s: %d frames in a row carry the stamp %lld ns of the frame taken before "
                                     "them (the publisher's header stamps do not advance); max_hz %g chooses frames by "
                                     "their stamps and hands out none of these: fix the publisher's stamps, or read "
                                     "every frame (max_hz 0)\n",
                                     base_.c_str(), kStuckFrames, static_cast<long long>(stamp), max_hz_);
                    }
                    continue;
                }
                last_period_ = period;
                last_stamp_ = stamp;
                stuck_ = 0;
            }
            const Transport t = item->transport;
            return Taken{std::move(item), t};
        }
    }

    void Subscription::keep_recent(std::size_t n)
    {
        std::lock_guard lock(mutex_);
        keep_ = n;
        std::lock_guard inner(latest_->mutex);
        latest_->keep = n;
    }

    std::optional<std::pair<std::vector<std::shared_ptr<const Item>>, Transport>> Subscription::recent() const
    {
        std::lock_guard lock(mutex_);
        if (error_)
        {
            std::rethrow_exception(error_);
        }
        if (not transport_)
        {
            return std::nullopt;
        }
        std::lock_guard inner(latest_->mutex);
        return std::make_pair(std::vector<std::shared_ptr<const Item>>(latest_->recent.begin(), latest_->recent.end()),
                              *transport_);
    }

    void Subscription::limit_rate(double max_hz)
    {
        if (max_hz < 0 or std::isnan(max_hz))
        {
            throw std::invalid_argument("max_hz " + std::to_string(max_hz) + ": a rate above 0, or 0 for every frame");
        }
        max_hz_ = max_hz;
        period_ns_ = max_hz > 0 ? static_cast<std::int64_t>(std::llround(1e9 / max_hz)) : 0;
    }

    std::optional<Transport> Subscription::transport() const
    {
        std::lock_guard lock(mutex_);
        return transport_;
    }

    std::string Subscription::transport_reason() const
    {
        std::lock_guard lock(mutex_);
        return reason_;
    }

    std::uint64_t Subscription::received() const
    {
        std::lock_guard lock(mutex_);
        std::lock_guard inner(latest_->mutex);
        return latest_->received;
    }

    std::uint64_t Subscription::overwritten() const
    {
        std::lock_guard lock(mutex_);
        std::lock_guard inner(latest_->mutex);
        return latest_->overwritten;
    }

    // ------------------------------------------------------------------------------------------ RingReaders

    std::optional<RingData> RingReaders::host(const std::string& segment, std::uint32_t slot, std::uint64_t seq,
                                              std::uint64_t nbytes, bool copy)
    {
        if (segment != host_name_)  // first frame, or the publisher was restarted with a new ring
        {
            try
            {
                host_ring_ = std::make_shared<HostRingReader>(segment);
            }
            catch (const RingError&)
            {
                // a descriptor that came before its publisher stopped, read after it removed its ring (a camera's
                // restart): the frame is stale (counted), not an error that ends the reader
                return std::nullopt;
            }
            host_name_ = segment;
        }
        auto ring = host_ring_;
        RingData d;
        if (copy)
        {
            d.bytes.resize(nbytes);
            if (not ring->read(slot, seq, d.bytes.data(), nbytes))
            {
                return std::nullopt;
            }
            return d;
        }
        if (not ring->acquire(slot, seq))
        {
            return std::nullopt;
        }
        d.view = ring->view(slot);
        d.owner = ring;
        d.valid = [ring, slot, seq] { return ring->validate(slot, seq); };
        return d;
    }

    std::optional<RingData> RingReaders::cuda(const std::string& endpoint, std::uint32_t slot, std::uint64_t seq,
                                              bool copy, std::optional<int> target)
    {
        if (endpoint != cuda_name_)
        {
            try
            {
                cuda_ring_ = std::make_shared<CudaRingReader>(endpoint, target.value_or(-1));
            }
            catch (const RingError&)
            {
                return std::nullopt;  // its publisher stopped (as host())
            }
            cuda_name_ = endpoint;
        }
        auto ring = cuda_ring_;
        RingData d;
        d.device = ring->device();
        // a ring on another device than the subscriber's: a view of it would be on the wrong device, so a copy
        if (copy or ring->device() != ring->ring_device())
        {
            std::shared_ptr<DeviceBuffer> buffer = ring->copy(slot, seq);
            if (not buffer)
            {
                return std::nullopt;
            }
            d.device_ptr = buffer->ptr();
            d.owner = buffer;
            return d;
        }
        if (not ring->acquire(slot, seq))
        {
            return std::nullopt;
        }
        ring->wait(slot, 0);  // the legacy default stream waits for the slot's copy; blocking streams follow it
        d.device_ptr = ring->slot_ptr(slot);
        d.owner = ring;
        d.valid = [ring, slot, seq] { return ring->validate(slot, seq); };
        return d;
    }

    // ------------------------------------------------------------------------------------------ RingWriters

    // The rings are made with the first frame and anew for a larger one (a camera back with another size): readers
    // follow the new ring by its name.
    HostRingWriter& RingWriters::host_ring(std::uint32_t slots, std::uint64_t nbytes)
    {
        if (not host or nbytes > host->slot_size())
        {
            host = std::make_unique<HostRingWriter>(slots, nbytes);
        }
        return *host;
    }

    CudaRingWriter& RingWriters::cuda_ring(int device, std::uint32_t slots, std::uint64_t nbytes)
    {
        if (not cuda or nbytes > cuda->slot_size())
        {
            cuda = std::make_unique<CudaRingWriter>(device, slots, nbytes);
            std::lock_guard lock(uuid_mutex);
            cuda_uuid = cuda->device_uuid();
        }
        return *cuda;
    }

    HostRingWriter& RingWriters::pinned_host_ring(std::uint32_t slots, std::uint64_t nbytes)
    {
        if (not host or nbytes > host->slot_size())
        {
            host = std::make_unique<HostRingWriter>(slots, nbytes);
            // page-locked: the GPU writes the frames into it directly (read_host of a 4K RGB frame, RTX PRO 6000:
            // 0.7 ms instead of 2.6 ms)
            cuda->pin_host(host->slots().data(), host->slots().size());
        }
        if (nbytes > host->slot_size())
        {
            throw RingError(std::to_string(nbytes) + " bytes do not fit a slot of " +
                            std::to_string(host->slot_size()));
        }
        return *host;
    }

    std::string RingWriters::uuid() const
    {
        std::lock_guard lock(uuid_mutex);
        return cuda_uuid;
    }
}  // namespace xblick::detail
