// ros.hpp against bytes captured from rmw_zenoh_cpp 0.2.13 (ROS 2 Jazzy's talker, listener and tf2_ros'
// static_transform_publisher on domain 87) and 0.10.6 (ROS 2 Lyrical's cam2image and showimage on domain 77); the
// same captures as tests/test_ros.py. The comparison with Python's
// xblick.ros case by case is tests/test_cpp_ros.py. The live part (live()) runs on one session that reaches nobody:
// the transient-local history, matched() (a Zenoh subscriber on ** is no ROS subscriber), the program node's rename
// by its first Parameters, the services without parameters over repeated Parameters, and the /tf_static reader that
// the static publishers share. graph_history(): two sessions on the loopback, a Graph made while a program of ours
// runs.
#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <atomic>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <set>
#include <stdexcept>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include "xblick/camera.hpp"
#include "xblick/parameters.hpp"
#include "xblick/ros.hpp"

namespace
{
    namespace ros = xblick::ros;
    int failures = 0;

    void check(bool ok, const std::string& what)
    {
        if (not ok)
        {
            ++failures;
            std::printf("FAIL: %s\n", what.c_str());
        }
    }

    template <class F>
    void refused(F f, const std::string& what)
    {
        try
        {
            f();
            check(false, what + ": not refused");
        }
        catch (const ros::RosError&)
        {
        }
    }

    std::vector<std::uint8_t> unhex(const std::string& h)
    {
        std::vector<std::uint8_t> out;
        for (std::size_t i = 0; i + 1 < h.size(); i += 2)
        {
            out.push_back(static_cast<std::uint8_t>(std::stoi(h.substr(i, 2), nullptr, 16)));
        }
        return out;
    }

    const std::string kTalkerChatter =
        "@ros2_lv/87/78cf7f7f723020cd89f943acf3eb2710/0/11/MP/%/%/talker/%chatter/std_msgs::msg::dds_::String_/"
        "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18/::,7:,:,:,,";
    const std::string kListenerChatter =
        "@ros2_lv/87/f54a4cdf922715d7d8be8d57bc314b9b/0/11/MS/%/%/listener/%chatter/std_msgs::msg::dds_::String_/"
        "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18/::,10:,:,:,,";
    const std::string kTalkerNode = "@ros2_lv/87/78cf7f7f723020cd89f943acf3eb2710/0/0/NN/%/%/talker";
    const std::string kTalkerRosout =
        "@ros2_lv/87/78cf7f7f723020cd89f943acf3eb2710/0/1/MP/%/%/talker/%rosout/rcl_interfaces::msg::dds_::Log_/"
        "RIHS01_e28ce254ca8abc06abf92773b74602cdbf116ed34fbaf294fb9f81da9f318eac/:1:,1000:,:10,0:,,";
    const std::string kStaticTf =
        "@ros2_lv/87/35014fbe89d585c32f08f47d73e62323/0/11/MP/%/%/static_transform_publisher_QjRTOJWJVsBx8onc/"
        "%tf_static/tf2_msgs::msg::dds_::TFMessage_/"
        "RIHS01_e369d0f05a23ae52508854b66f6aa0437f3449d652e8cbf22d5abe85d020f087/:1:,1:,:,:,,";
    const std::string kTalkerGet =
        "@ros2_lv/87/78cf7f7f723020cd89f943acf3eb2710/0/2/SS/%/%/talker/%talker%get_parameters/rcl_interfaces::srv::"
        "dds_::GetParameters_/RIHS01_bf9803d5c74cf989a5de3e0c2e99444599a627c7ff75f97b8c05b01003675cbc/::,1000:,:,:,,";
    const std::string kLyricalCam2image =
        "@ros2_lv/77/1b98790c445491809533e78cc3304fd5/0/10/MP/%/%/cam2image/%lyrg%image_raw/sensor_msgs::msg::dds_::"
        "Image_/RIHS01_d31d41a9a4c4bc8eae9be757b0beed306564f7526c88ea6a4588fb9582527d47/::2,10:,:,:,,/backends:cpu:";
    const std::string kLyricalCam2imageGid = "3d71c655915d7801d6885bcb18590281";
    const std::string kLyricalShowimage =
        "@ros2_lv/77/16a25e588aeb51c11d8c2340714f13f/0/10/MS/%/%/showimage/%lyrg%image_raw/sensor_msgs::msg::dds_::"
        "Image_/RIHS01_d31d41a9a4c4bc8eae9be757b0beed306564f7526c88ea6a4588fb9582527d47/::2,10:,:,:,,/backends:cpu:";
    const std::string kChatterKey =
        "87/chatter/std_msgs::msg::dds_::String_/RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18";
    const std::string kChatterAttachment = "0300000000000000dca5f02d39ace8181031b1bb10e2fda68e3b7018e216540748";

    // ----------------------------------------------------------------------------------------- the live part

    constexpr int kDomain = 211;  // the live part's domain: its session reaches nobody anyway

    // Waits until `done` holds, at most `seconds`.
    template <class F>
    bool soon(F done, int seconds = 5)
    {
        const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(seconds);
        while (std::chrono::steady_clock::now() < end)
        {
            if (done())
            {
                return true;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        return done();
    }

    // What a query's callbacks fill in, and its end (they may come after the wait: they keep it).
    template <class T>
    struct Answers
    {
        std::mutex mutex;
        std::condition_variable cv;
        std::vector<T> items;
        bool done = false;

        void add(T item)
        {
            std::lock_guard lock(mutex);
            items.push_back(std::move(item));
        }
        void end()
        {
            std::lock_guard lock(mutex);
            done = true;
            cv.notify_all();
        }
        std::vector<T> wait(const std::string& what)
        {
            std::unique_lock lock(mutex);
            check(cv.wait_for(lock, std::chrono::seconds(5), [this] { return done; }), what + ": query finalized");
            return items;
        }
    };

    // The liveliness tokens of `pattern` there now.
    std::vector<std::string> tokens(const zenoh::Session& session, const std::string& pattern)
    {
        auto answers = std::make_shared<Answers<std::string>>();
        session.liveliness_get(
            zenoh::KeyExpr(pattern),
            [answers](const zenoh::Reply& reply) {
                if (reply.is_ok())
                {
                    answers->add(std::string(reply.get_ok().get_keyexpr().as_string_view()));
                }
            },
            [answers] { answers->end(); });
        return answers->wait("tokens " + pattern);
    }

    // The names in each ok reply to a ROS client's list_parameters of `node` (fully qualified), every reply kept.
    std::vector<std::vector<std::string>> listed(const zenoh::Session& session, const std::string& node)
    {
        const std::string type = "rcl_interfaces/srv/ListParameters";
        auto answers = std::make_shared<Answers<std::vector<std::string>>>();
        zenoh::Session::GetOptions options;
        options.target = Z_QUERY_TARGET_ALL_COMPLETE;  // as ROS clients ask
        options.consolidation = zenoh::QueryConsolidation(Z_CONSOLIDATION_MODE_NONE);
        options.attachment = zenoh::Bytes(ros::encode_attachment(1, 0, ros::Gid{}));
        options.timeout_ms = 2000;
        session.get(
            zenoh::KeyExpr(ros::data_key(kDomain, node + "/list_parameters", type, ros::hash_of(type))), "",
            [answers](const zenoh::Reply& reply) {
                if (reply.is_ok())
                {
                    answers->add(xblick::ListParametersResponse::deserialize(reply.get_ok().get_payload().as_vector())
                                     .names);
                }
            },
            [answers] { answers->end(); }, std::move(options));
        return answers->wait("list_parameters of " + node);
    }

    // A free TCP port on the loopback (bound once, released).
    int free_port()
    {
        const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        socklen_t size = sizeof(address);
        if (fd < 0 or ::bind(fd, reinterpret_cast<sockaddr*>(&address), size) != 0 or
            ::getsockname(fd, reinterpret_cast<sockaddr*>(&address), &size) != 0)
        {
            std::perror("free_port");
            std::exit(2);
        }
        ::close(fd);
        return ntohs(address.sin_port);
    }

    // A Graph made while a program of ours runs (its tokens in both subscribers' histories), its declarations
    // subscriber's history late (it comes by a query of its own, in no fixed order with the publishers'): the
    // program's ROS publisher is never in the graph as a foreign one; the Graph's query of the declarations holds it
    // back (Python's test_the_graph_holds_publishers_of_its_history_until_the_declarations_are_known).
    void graph_history()
    {
        const std::string endpoint = "tcp/127.0.0.1:" + std::to_string(free_port());
        zenoh::Session ours = xblick::open_session(
            {.listen = {endpoint}, .ros = ros::Options{.domain = kDomain, .node = "ours_history"}});
        zenoh::Session reader = xblick::open_session(
            {.connect = {endpoint}, .ros = ros::Options{.domain = kDomain, .node = "graph_reader"}});
        const std::shared_ptr<ros::Ros> part = ros::of(ours);
        const std::string topic = "/ours_history/image_raw";
        ros::Publisher publisher(ours, *part, part->node(), topic, "sensor_msgs/msg/Image");
        const std::string zid = ours.get_zid().to_string();
        {
            const ros::Graph first(reader, kDomain);
            check(soon([&] { return not first.publishers(topic).empty(); }), "the reader sees the publisher");
        }
        const auto now = std::chrono::system_clock::now().time_since_epoch();
        ros::detail::graph_declarations_dropped_until_ns.store(
            std::chrono::duration_cast<std::chrono::nanoseconds>(now + std::chrono::seconds(1)).count());
        const ros::Graph graph(reader, kDomain);
        bool seen = false, foreign = false;
        const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        while (std::chrono::steady_clock::now() < end)
        {
            if (not graph.publishers(topic).empty())
            {
                seen = true;
                foreign = foreign or not graph.by_xblick(zid);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        ros::detail::graph_declarations_dropped_until_ns.store(0);
        check(seen, "the Graph made later has the publisher");
        check(not foreign, "never as a foreign one: held until the declarations are known");
    }

    // A command on a key of ours (ask_once with a target, no Attach: no ROS service) reaches a queryable that is not
    // complete, as xblick/<domain>/<name>/control is; a querier with Z_QUERY_TARGET_ALL_COMPLETE would never match it
    // and the call would end in NotReached (Python's test_a_command_reaches_every_queryable_of_its_key).
    void command_on_our_key()
    {
        zenoh::Session session = xblick::open_session({.ros = ros::Options{.domain = kDomain, .node = "own_command"}});
        const std::string key = ros::own_key(kDomain, "own_command/control");
        std::atomic<int> asked{0};
        zenoh::Session::QueryableOptions options;
        options.complete = false;
        auto queryable = session.declare_queryable(
            zenoh::KeyExpr(key),
            [&](const zenoh::Query& query) {
                // our object alone on a key of ours (ros_head false): read and checked, not taken as invalid
                xblick::CommandQuery received(query, session.get_zid().to_string(), key, false, true);
                try
                {
                    received.check_deadline();
                    ++asked;
                }
                catch (const xblick::CommandRefused&)
                {
                }
                query.reply(zenoh::KeyExpr(key), zenoh::Bytes(std::string("{\"v\":1,\"ok\":true}")));
            },
            zenoh::closures::none, std::move(options));
        std::vector<zenoh::Reply> answers;
        try
        {
            answers = xblick::ask_once(session, key, std::chrono::milliseconds(2000), std::nullopt,
                                       xblick::CommandTarget{session.get_zid().to_string(), 0});
        }
        catch (const xblick::NotReached& error)
        {
            check(false, std::string("a command on a key of ours reaches a queryable that is not complete: ") +
                             error.what());
        }
        check(asked.load() == 1 and answers.size() == 1 and answers.front().is_ok(),
              "the queryable that is not complete got the command and answered");
    }

    // M1, the sender's side: a C++ program reads a node on a key of ours and sends it a checked command there, our
    // object alone without ROS's 33 bytes: target_of and checked with ros_head false read the replies (before, both
    // stripped a ROS head, so that target_of refused the read's answer as unreadable).
    void checked_command_on_our_key()
    {
        zenoh::Session session = xblick::open_session({.ros = ros::Options{.domain = kDomain, .node = "own_checked"}});
        const std::string zid = session.get_zid().to_string();
        const std::string key = ros::own_key(kDomain, "own_checked/control");
        std::atomic<int> executed{0};
        auto queryable = session.declare_queryable(
            zenoh::KeyExpr(key),
            [&](const zenoh::Query& query) {
                xblick::CommandQuery received(query, zid, key, false, false);  // a key of ours, the plain mode
                std::vector<std::string> done;
                try
                {
                    received.check_deadline();
                    done = received.checked();
                    executed += done.empty() ? 0 : 1;
                }
                catch (const xblick::CommandRefused& refused)
                {
                    xblick::refuse(query, refused);
                    return;
                }
                zenoh::Query::ReplyOptions options;
                options.attachment = zenoh::Bytes(xblick::answer_attachment(zid, done));
                query.reply(zenoh::KeyExpr(key), zenoh::Bytes(std::string("{\"v\":1,\"ok\":true}")),
                            std::move(options));
            },
            zenoh::closures::none);
        const auto read = xblick::ask(session, key, std::chrono::milliseconds(2000), std::nullopt, xblick::Attach{});
        const std::int64_t answered = xblick::command_clock_ns();
        std::optional<xblick::CommandTarget> to;
        try
        {
            check(read.size() == 1, "one node answers the read on a key of ours");
            to = xblick::target_of(read.front(), answered, false);
        }
        catch (const std::exception& error)
        {
            check(false, std::string("target_of reads our object alone on a key of ours: ") + error.what());
        }
        check(to and to->node == zid, "the read's answer names the node, its clock read");
        if (not to)
        {
            return;
        }
        const auto answers = xblick::ask_once(session, key, std::chrono::milliseconds(2000), std::nullopt, to);
        check(answers.size() == 1 and xblick::checked(answers.front(), to, false) and executed.load() == 1,
              "the command on a key of ours went to its node, which checked node and deadline (checked, no ROS head)");
        check(not xblick::checked(answers.front(), to), "with a ROS head expected the same reply is no checked one");
    }

    // I6 in C++: two servers on one set_parameters key, one executes (Parameters) and one answers an error (a raw
    // complete queryable): the caller is told that a node executed it (SeveralExecuted), not a plain error that it
    // might retry (Python's test_an_error_beside_a_success_does_not_hide_that_a_node_executed).
    void an_error_beside_a_success()
    {
        zenoh::Session session = xblick::open_session(
            {.ros = ros::Options{.domain = kDomain, .node = "i6_client", .follow_parameters = true}});
        xblick::Parameters params(session, "probe", "i6");
        std::atomic<int> applied{0};
        params.declare("x", std::int64_t{1}, {}, [&](const xblick::ParameterValue&) {
            ++applied;
            return std::string();
        });
        const std::string type = "rcl_interfaces/srv/SetParameters";
        zenoh::Session::QueryableOptions qoptions;
        qoptions.complete = true;  // a ROS service (ros::data_key), as ros::Service
        auto other = session.declare_queryable(
            zenoh::KeyExpr(ros::data_key(kDomain, "/i6/probe/set_parameters", type, ros::hash_of(type))),
            [](const zenoh::Query& query) { query.reply_err(zenoh::Bytes(std::string("a second node: an error"))); },
            zenoh::closures::none, std::move(qoptions));
        xblick::ParameterClient client(session, "i6/probe");
        bool several = false;
        std::string what;
        try
        {
            client.set({xblick::Parameter{"x", xblick::ParameterValue::of(std::int64_t{5})}});
        }
        catch (const xblick::SeveralExecuted& error)
        {
            several = true;
            what = error.what();
        }
        catch (const std::exception& error)
        {
            what = error.what();
        }
        check(several and what.find("1 executed it") != std::string::npos and applied.load() == 1 and
                  params.get("x").integer_value == 5,
              "an error beside a success is SeveralExecuted, a node executed it (" + what + "; applied " +
                  std::to_string(applied.load()) + ", x " + std::to_string(params.get("x").integer_value) + ")");
    }

    // N7 of the second review in C++: one set_parameters server answers an error while a second still holds the query
    // at its timeout: the caller is told that a node may still execute it (PartlyAnswered, not retried), not a plain
    // ParameterError (Python's test_an_error_beside_a_query_still_open_says_a_node_may_still_execute).
    void an_error_beside_an_open_query()
    {
        const std::string endpoint = "tcp/127.0.0.1:" + std::to_string(free_port());
        zenoh::Session session = xblick::open_session(
            {.listen = {endpoint}, .ros = ros::Options{.domain = kDomain, .node = "n7_client"}});
        // the busy server in a session of its own: a session's queries reach its queryables in one thread
        zenoh::Session busy = xblick::open_session(
            {.connect = {endpoint}, .ros = ros::Options{.domain = kDomain, .node = "n7_busy"}});
        const auto service_key = [](const std::string& service, const std::string& type) {
            return ros::data_key(kDomain, "/n7/probe/" + service, type, ros::hash_of(type));
        };
        const std::string list = service_key("list_parameters", "rcl_interfaces/srv/ListParameters");
        const std::string set = service_key("set_parameters", "rcl_interfaces/srv/SetParameters");
        std::vector<zenoh::Queryable<void>> queryables;
        const auto serve = [&](zenoh::Session& on, const std::string& key,
                               std::function<void(const zenoh::Query&)> handle) {
            zenoh::Session::QueryableOptions options;
            options.complete = true;  // a ROS service (ros::data_key), as ros::Service
            queryables.push_back(on.declare_queryable(zenoh::KeyExpr(key), std::move(handle), zenoh::closures::none,
                                                      std::move(options)));
        };
        serve(session, list, [list](const zenoh::Query& query) {
            query.reply(zenoh::KeyExpr(list), zenoh::Bytes(xblick::ListParametersResponse{}.serialize()));
        });
        serve(session, set, [](const zenoh::Query& query) { query.reply_err(zenoh::Bytes(std::string("it broke"))); });
        serve(busy, set, [](const zenoh::Query&) { std::this_thread::sleep_for(std::chrono::milliseconds(1500)); });
        std::this_thread::sleep_for(std::chrono::milliseconds(500));  // both set servers known
        xblick::ParameterClient client(session, "n7/probe", 500);
        std::string kind = "nothing", what;
        try
        {
            client.set({xblick::Parameter{"x", xblick::ParameterValue::of(std::int64_t{5})}});
        }
        catch (const xblick::PartlyAnswered& error)
        {
            kind = "PartlyAnswered";
            what = error.what();
        }
        catch (const std::exception& error)
        {
            kind = "another error";
            what = error.what();
        }
        check(kind == "PartlyAnswered" and what.find("answered with an error (it broke)") != std::string::npos and
                  what.find("may still execute it") != std::string::npos,
              "an error beside a query still open is PartlyAnswered (" + kind + ": " + what + ")");
        std::this_thread::sleep_for(std::chrono::milliseconds(1500));
    }

    // Spec 9.10 in C++: ros::CommandSender to a ros::Subscriber of another session that publishes its clock in the
    // controller's status (clock_values): counts 1 to 3 taken with their object; then by hand the minimal object
    // {"v":1}, a gid no token names, a repeated count of the sender's gid: refused with their cases, one line each,
    // counted, told to on_refused. A sender whose reader publishes no clock sends nothing and counts it.
    void topic_commands()
    {
        const std::string endpoint = "tcp/127.0.0.1:" + std::to_string(free_port());
        zenoh::Session reader_session = xblick::open_session(
            {.listen = {endpoint}, .ros = ros::Options{.domain = kDomain, .node = "cmd_reader"}});
        zenoh::Session sender_session = xblick::open_session(
            {.connect = {endpoint}, .ros = ros::Options{.domain = kDomain, .node = "cmd_sender"}});
        const std::string topic = "/cmd_robot/controller/arms/command", type = "moveit_msgs/msg/RobotState";
        const std::shared_ptr<ros::Ros> rpart = ros::of(reader_session), spart = ros::of(sender_session);
        std::mutex mutex;
        std::vector<std::int64_t> taken;
        std::vector<std::string> refusals;
        ros::Subscriber reader(reader_session, *rpart, rpart->node(), topic, type,
                               [&](std::vector<std::uint8_t>&&, const ros::Received& r) {
                                   std::lock_guard lock(mutex);
                                   taken.push_back(r.command ? *r.command->count : -1);
                               });
        reader.on_refused([&](const std::string& reason) {
            std::lock_guard lock(mutex);
            refusals.push_back(reason);
        });
        {
            // no clock yet: the reader is matched, its status is silent
            ros::CommandSender early(sender_session, *spart, spart->node(), topic, type,
                                     std::chrono::milliseconds(250));
            check(soon([&] { return early.matched(); }), "the command sender matches the reader");
            const xblick::RobotState m;
            for (int i = 0; i < 3; ++i)
            {
                early.put(m.serialize());
            }
            check(early.sent() == 0 and early.unsent() == 3 and
                      early.last_unsent().find("no clock of a reader") != std::string::npos,
                  "without the reader's clock nothing is sent: " + early.last_unsent());
        }
        ros::Publisher status(reader_session, *rpart, rpart->node(), ros::status_topic_of(topic),
                              "diagnostic_msgs/msg/DiagnosticArray");
        std::atomic<bool> stop{false};
        std::thread beat([&] {
            while (not stop.load())
            {
                xblick::DiagnosticArray a;
                xblick::DiagnosticStatus st;
                for (const auto& [k, v] : ros::clock_values(reader_session.get_zid().to_string()))
                {
                    st.values.push_back(xblick::KeyValue{k, v});
                }
                a.status.push_back(st);
                status.put(a.serialize());
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
        });
        {
            ros::CommandSender sender(sender_session, *spart, spart->node(), topic, type,
                                      std::chrono::milliseconds(250));
            check(soon([&] {
                      return sender.matched() and
                             std::holds_alternative<std::pair<std::string, std::int64_t>>(sender.target());
                  }),
                  "the sender knows the reader's clock from its status");
            const xblick::RobotState m;
            for (int i = 0; i < 3; ++i)
            {
                sender.put(m.serialize());
            }
            check(soon([&] {
                      std::lock_guard lock(mutex);
                      return taken.size() == 3;
                  }),
                  "three commands taken");
            {
                std::lock_guard lock(mutex);
                check(taken == std::vector<std::int64_t>{1, 2, 3} and refusals.empty(), "with counts 1 to 3");
            }
            const std::string key = ros::data_key(kDomain, topic, type, ros::hash_of(type));
            const std::string me = sender_session.get_zid().to_string(), them = reader_session.get_zid().to_string();
            const auto object = [&](std::int64_t count) {
                return "{\"v\":1,\"seq\":1,\"publish_ns\":1,\"source\":\"\",\"xblick_command\":1,\"node\":\"" + them +
                       "\",\"deadline_ns\":" + std::to_string(xblick::command_clock_ns() + 200000000) +
                       ",\"count\":" + std::to_string(count) + ",\"start\":\"" + sender.start() + "\",\"zid\":\"" +
                       me + "\"}";
            };
            ros::Gid unknown{};
            unknown[0] = 7;
            const std::vector<std::pair<ros::Gid, std::string>> crafted = {
                {sender.publisher().entity().gid, "{\"v\":1}"},
                {unknown, object(1)},
                {sender.publisher().entity().gid, object(3)},
            };
            for (const auto& [gid, tail] : crafted)
            {
                zenoh::Session::PutOptions options;
                options.attachment = zenoh::Bytes(ros::encode_attachment(1, 0, gid, tail));
                sender_session.put(zenoh::KeyExpr(key), zenoh::Bytes(m.serialize()), std::move(options));
            }
            check(soon([&] {
                      std::lock_guard lock(mutex);
                      return refusals.size() == 3;
                  }),
                  "three crafted commands refused");
            std::lock_guard lock(mutex);
            check(refusals.size() == 3 and refusals[0].find("(no_command,") != std::string::npos and
                      refusals[1].find("(unknown_publisher,") != std::string::npos and
                      refusals[2].find("(count,") != std::string::npos,
                  "the minimal object, an unknown gid and a repeated count refused with their cases");
            check(reader.refused() == 3 and taken.size() == 3, "counted, none taken");
        }
        stop.store(true);
        beat.join();
        // the deadline again right before the effect
        ros::Received late;
        late.command = xblick::CommandAttachment{};
        late.command->deadline_ns = xblick::command_clock_ns() - 1;
        const auto refusal = ros::command_late(late);
        check(refusal and refusal->schema == xblick::kTopicExpired, "command_late: a passed deadline is expired");
    }

    // The second review's findings in C++ (N2-N4, N8, minor ones), with ros::CommandReader: its status values
    // published from its session; a forged and a foreign status ignored as clocks (N2); a count far ahead refused
    // and the sender told (N3); a new start of the sender's gid takes counts from 1 (N8); the deadline again when
    // taken; a full queue; an application that throws stops the reader visibly (N4); made-up gids leave at most
    // kMaxSaid said entries; two threads' commands keep their counts in order.
    void command_reader()
    {
        const std::string endpoint = "tcp/127.0.0.1:" + std::to_string(free_port());
        zenoh::Session reader_session = xblick::open_session(
            {.listen = {endpoint}, .ros = ros::Options{.domain = kDomain, .node = "rd_reader"}});
        zenoh::Session sender_session = xblick::open_session(
            {.connect = {endpoint}, .ros = ros::Options{.domain = kDomain, .node = "rd_sender"}});
        const std::string topic = "/rd_robot/controller/arms/command", type = "moveit_msgs/msg/RobotState";
        const std::string status_type = "diagnostic_msgs/msg/DiagnosticArray";
        const std::shared_ptr<ros::Ros> rpart = ros::of(reader_session), spart = ros::of(sender_session);
        ros::CommandReader reader(reader_session, *rpart, rpart->node(), topic, type, 3);
        std::mutex mutex;
        std::vector<std::string> refusals;
        reader.on_refused([&](const std::string& reason) {
            std::lock_guard lock(mutex);
            refusals.push_back(reason);
        });
        const auto refused_with = [&](const std::string& part) {
            std::lock_guard lock(mutex);
            return std::count_if(refusals.begin(), refusals.end(),
                                 [&](const std::string& r) { return r.find(part) != std::string::npos; });
        };
        ros::Publisher status(reader_session, *rpart, rpart->node(), ros::status_topic_of(topic), status_type);
        ros::Publisher foreign(sender_session, *spart, spart->node(), ros::status_topic_of(topic), status_type);
        const auto status_of = [](const std::vector<std::pair<std::string, std::string>>& values) {
            xblick::DiagnosticArray a;
            xblick::DiagnosticStatus st;
            for (const auto& [k, v] : values)
            {
                st.values.push_back(xblick::KeyValue{k, v});
            }
            a.status.push_back(st);
            return a.serialize();
        };
        const std::string status_key = ros::data_key(kDomain, ros::status_topic_of(topic), status_type,
                                                     ros::hash_of(status_type));
        std::atomic<bool> stop{false};
        std::thread beat([&] {
            ros::Gid unknown{};
            unknown[0] = 9;
            while (not stop.load())
            {
                status.put(status_of(reader.status_values()));
                // N2: a raw put of a status (no token: a forgery, a playback) and an announced publisher of the
                // sender's session that names another zid: two more "clocks" before the fix
                zenoh::Session::PutOptions options;
                options.attachment = zenoh::Bytes(ros::encode_attachment(1, 0, unknown, "{\"v\":1}"));
                sender_session.put(zenoh::KeyExpr(status_key),
                                   zenoh::Bytes(status_of(ros::clock_values(std::string(32, 'f')))),
                                   std::move(options));
                foreign.put(status_of(ros::clock_values(std::string(32, 'e'))));
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
        });
        ros::CommandSender sender(sender_session, *spart, spart->node(), topic, type, std::chrono::milliseconds(250));
        check(soon([&] {
                  return sender.matched() and
                         std::holds_alternative<std::pair<std::string, std::int64_t>>(sender.target()) and
                         sender.ignored_statuses() > 4;
              }),
              "N2: the one real clock decides; the forged and the foreign status are ignored");
        check(sender.start().size() == xblick::kTopicStartDigits, "the sender's start: 16 hex digits");
        // each command a newer stamp (not a wall-clock time): the reader refuses a stamp that does not advance
        std::int64_t stamp = 1000;
        const auto next = [&stamp] {
            xblick::RobotState m;
            m.joint_state.header.stamp = xblick::Time::from_ns(++stamp);
            m.multi_dof_joint_state.header.stamp = m.joint_state.header.stamp;
            return m;
        };
        const xblick::RobotState m = next();
        check(sender.put(m.serialize()) and sender.put(next().serialize()), "N2: put() says the commands went out");
        check(soon([&] { return reader.waiting() == 2; }), "two commands wait");
        std::vector<std::int64_t> counts;
        while (const auto c = reader.take())
        {
            counts.push_back(*c->received.command->count);
            check(*c->received.command->start == sender.start(), "the command carries the sender's start");
        }
        check(counts == std::vector<std::int64_t>{1, 2}, "taken in order, counts 1 and 2");

        const std::string key = ros::data_key(kDomain, topic, type, ros::hash_of(type));
        const std::string me = sender_session.get_zid().to_string(), them = reader_session.get_zid().to_string();
        const auto put_object = [&](const ros::Gid& gid, std::int64_t count, const std::string& start) {
            const std::string tail =
                "{\"v\":1,\"seq\":1,\"publish_ns\":1,\"source\":\"\",\"xblick_command\":1,\"node\":\"" + them +
                "\",\"deadline_ns\":" + std::to_string(xblick::command_clock_ns() + 200000000) + ",\"count\":" +
                std::to_string(count) + ",\"start\":\"" + start + "\",\"zid\":\"" + me + "\"}";
            zenoh::Session::PutOptions options;
            options.attachment = zenoh::Bytes(ros::encode_attachment(1, 0, gid, tail));
            sender_session.put(zenoh::KeyExpr(key), zenoh::Bytes(next().serialize()), std::move(options));
        };
        const ros::Gid gid = sender.publisher().current_gid();
        // N3: the review's probe (2^63-1) and one step more than the bound, copying gid, session and start
        put_object(gid, INT64_MAX, sender.start());
        put_object(gid, 2 + xblick::kTopicMaxCountStep + 1, sender.start());
        check(soon([&] { return refused_with("jumps more than") == 2; }), "N3: counts far ahead refused (count)");
        check(sender.put(next().serialize()) and soon([&] { return reader.take().has_value(); }),
              "N3: the real sender's next command is taken");
        check(soon([&] { return sender.refused_by_reader().rfind("2 count (reader session " + them, 0) == 0; }),
              "N3: the sender reads its refusals in the reader's status: " + sender.refused_by_reader());
        // N8: a new start of the same gid starts a new count
        put_object(gid, 1, "fedcba9876543210");
        check(soon([&] { return reader.waiting() == 1; }) and reader.take().has_value(),
              "N8: count 1 of a new start of the gid is taken");
        // the deadline again when taken: a lead of 50 ms, taken after 150 ms. The reader holds `sender` (C2 of the
        // fourth review): a second sender's commands are busy until no command of `sender` took effect for
        // kCommandHoldNs
        std::this_thread::sleep_for(std::chrono::nanoseconds(xblick::kCommandHoldNs + 200000000));
        {
            ros::CommandSender quick(sender_session, *spart, spart->node(), topic, type, std::chrono::milliseconds(50));
            check(soon([&] {
                      return quick.matched() and
                             std::holds_alternative<std::pair<std::string, std::int64_t>>(quick.target());
                  }),
                  "a second sender knows the clock");
            check(quick.put(next().serialize()) and soon([&] { return reader.waiting() == 1; }), "its command waits");
            std::this_thread::sleep_for(std::chrono::milliseconds(150));
            check(not reader.take() and refused_with("(late") == 1 and refused_with("(expired) right before") == 1,
                  "refused as late (its deadline expired) when taken, the case Python's reader gives");
            // 55a (David, 2026-12-02): a sender whose command was refused right before the effect holds nothing, so
            // another sender's command is taken at once (before: `quick` held the reader from the receipt on)
            check(sender.put(next().serialize()) and soon([&] { return reader.take().has_value(); }) and
                      refused_with("(busy") == 0,
                  "55a: the late sender holds nothing; the other sender's command is taken");
        }
        // a full queue (depth 3): the two oldest dropped (overrun), the three newest wait (B7 of the third review)
        for (int i = 0; i < 5; ++i)
        {
            sender.put(next().serialize());
        }
        check(soon([&] { return refused_with("(overrun") == 2; }) and reader.waiting() == 3,
              "the two oldest refused as overrun, three wait");
        // N4: the application throws: the reader stops, visibly
        bool thrown = false;
        std::int64_t first_waiting = 0;
        const std::uint64_t before_stop = reader.refused();
        try
        {
            reader.execute([&](const ros::Command& c) {
                first_waiting = c.stamp_ns;
                throw std::runtime_error("boom");
            });
        }
        catch (const std::runtime_error&)
        {
            thrown = true;
        }
        check(first_waiting == stamp - 2, "the newest three waited: the first taken is the third newest");
        // the two left: counted and in the publisher's refusals, not told to on_refused (as Python's reader)
        check(thrown and reader.waiting() == 0 and reader.refused() == before_stop + 2 and
                  refused_with("(stopped") == 0,
              "N4: the waiting ones refused (stopped), counted, not told");
        bool rethrown = false;
        try
        {
            reader.check();
        }
        catch (const std::runtime_error& e)
        {
            rethrown = std::string(e.what()) == "boom";
        }
        check(rethrown, "N4: check() rethrows the application's error");
        const std::uint64_t before = reader.refused();
        for (int i = 0; i < 3; ++i)
        {
            sender.put(next().serialize());
        }
        check(soon([&] { return reader.refused() == before + 3; }) and reader.waiting() == 0 and not reader.take(),
              "N4: later commands refused (stopped), nothing queued");
        bool says = false, clock = false;
        for (const auto& [k, v] : reader.status_values())
        {
            says = says or (k == ros::kStoppedKey and v.find("boom") != std::string::npos);
            clock = clock or k == "zid" or k == "clock_ns";
        }
        check(says, "N4: the status says commands_stopped with the error");
        // a stopped reader gives no clock (as Python's ControllerPublisher.status): no sender sends to it or counts
        // it among several readers' clocks
        check(not clock, "N4: a stopped reader's status values hold no zid and no clock_ns");
        check(soon([&] { return sender.refused_by_reader().find(" stopped (reader session") != std::string::npos; }),
              "N4: the sender sees its commands refused as stopped: " + sender.refused_by_reader());
        // made-up gids: at most kMaxSaid said entries
        for (std::size_t i = 0; i < ros::kMaxSaid + 40; ++i)
        {
            ros::Gid made_up{};
            made_up[14] = static_cast<std::uint8_t>(i >> 8);
            made_up[15] = static_cast<std::uint8_t>(i);
            made_up[0] = 0xee;
            put_object(made_up, 1, sender.start());
        }
        check(soon([&] { return reader.refused() >= before + 3 + ros::kMaxSaid + 40; }, 20) and
                  reader.subscriber().said() <= ros::kMaxSaid,
              "the said entries stay bounded: " + std::to_string(reader.subscriber().said()));
        stop.store(true);
        beat.join();
    }

    // B7, m1 and m2 of the third review: ros::CommandReader as Python's CommandSubscriber. A payload that does not
    // decode, poses without a frame and a joint twice are refused (payload) and the reader goes on; stamps 5000, 5000
    // and 4000: the last two stale; a wall-clock stamp 5 s old: age; an exception of on_refused is caught and counted;
    // two threads in execute() run one command after the other, in order; execute() inside its run is refused; a
    // reader destroyed while commands arrive at a high rate (m1: under AddressSanitizer in a sanitizer build).
    void command_reader_payload_and_lifetime()
    {
        const std::string endpoint = "tcp/127.0.0.1:" + std::to_string(free_port());
        zenoh::Session reader_session = xblick::open_session(
            {.listen = {endpoint}, .ros = ros::Options{.domain = kDomain, .node = "pl_reader"}});
        zenoh::Session sender_session = xblick::open_session(
            {.connect = {endpoint}, .ros = ros::Options{.domain = kDomain, .node = "pl_sender"}});
        const std::string topic = "/pl_robot/controller/arms/command", type = "moveit_msgs/msg/RobotState";
        const std::shared_ptr<ros::Ros> rpart = ros::of(reader_session), spart = ros::of(sender_session);
        auto reader = std::make_unique<ros::CommandReader>(reader_session, *rpart, rpart->node(), topic, type, 8);
        std::mutex mutex;
        std::vector<std::string> refusals;
        reader->on_refused([&](const std::string& reason) {
            std::lock_guard lock(mutex);
            refusals.push_back(reason);
        });
        const auto refused_with = [&](const std::string& part) {
            std::lock_guard lock(mutex);
            return std::count_if(refusals.begin(), refusals.end(),
                                 [&](const std::string& r) { return r.find(part) != std::string::npos; });
        };
        ros::Publisher status(reader_session, *rpart, rpart->node(), ros::status_topic_of(topic),
                              "diagnostic_msgs/msg/DiagnosticArray");
        std::mutex reader_mutex;  // the beat reads the reader's values; the lifetime part replaces the reader
        std::atomic<bool> stop{false};
        std::thread beat([&] {
            while (not stop.load())
            {
                xblick::DiagnosticArray a;
                xblick::DiagnosticStatus st;
                {
                    std::lock_guard lock(reader_mutex);
                    for (const auto& [k, v] : reader ? reader->status_values()
                                                     : ros::clock_values(reader_session.get_zid().to_string()))
                    {
                        st.values.push_back(xblick::KeyValue{k, v});
                    }
                }
                a.status.push_back(st);
                status.put(a.serialize());
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
        });
        ros::CommandSender sender(sender_session, *spart, spart->node(), topic, type, std::chrono::milliseconds(500));
        check(soon([&] {
                  return sender.matched() and
                         std::holds_alternative<std::pair<std::string, std::int64_t>>(sender.target());
              }),
              "payload checks: the sender knows the clock");
        const auto command = [](std::int64_t stamp_ns) {
            xblick::RobotState m;
            m.joint_state.header.stamp = xblick::Time::from_ns(stamp_ns);
            m.multi_dof_joint_state.header.stamp = m.joint_state.header.stamp;
            m.joint_state.name = {"j"};
            m.joint_state.position = {0.1};
            return m;
        };
        const auto taken_stamps = [&] {
            std::vector<std::int64_t> stamps;
            while (const auto c = reader->take())
            {
                stamps.push_back(c->stamp_ns);
            }
            return stamps;
        };
        // a payload that does not decode (a buggy sender, a damaged recording): payload, and the reader goes on
        const std::vector<std::uint8_t> garbage{0, 1, 0, 0, 'g', 'a', 'r', 'b', 'a', 'g', 'e'};
        check(sender.put(garbage), "the garbage went out");
        xblick::RobotState no_frame = command(2000);
        no_frame.multi_dof_joint_state.joint_names = {"tcp"};
        no_frame.multi_dof_joint_state.transforms.resize(1);
        sender.put(no_frame.serialize());
        xblick::RobotState twice = command(2001);
        twice.joint_state.name = {"j", "j"};
        twice.joint_state.position = {0.1, 0.2};
        sender.put(twice.serialize());
        check(soon([&] { return refused_with("(payload") == 3; }), "payload: three refused, the reader goes on");
        // stamps 5000, 5000 again and 4000 (probe_cpp (ii)): the last two stale
        for (const std::int64_t s : {5000, 5000, 4000})
        {
            sender.put(command(s).serialize());
        }
        check(soon([&] { return refused_with("(stale") == 2; }), "stale: the same and an older stamp refused");
        // a wall-clock stamp 5 s old (probe_cpp (iii-a)): age
        const std::int64_t wall = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                      std::chrono::system_clock::now().time_since_epoch())
                                      .count();
        sender.put(command(wall - 5000000000LL).serialize());
        check(soon([&] { return refused_with("(age") == 1; }), "age: a wall-clock stamp 5 s old refused");
        check(taken_stamps() == std::vector<std::int64_t>{5000}, "only stamp 5000 was taken");
        check(not reader->subscriber().stopped().has_value(), "payload refusals do not stop the reader");
        // an exception of on_refused: caught and counted, the reader goes on
        reader->on_refused([](const std::string&) { throw std::runtime_error("the handler failed"); });
        sender.put(command(4500).serialize());  // stale
        sender.put(command(6000).serialize());
        check(soon([&] { return reader->on_refused_errors() == 1 and reader->waiting() == 1; }),
              "on_refused threw: counted, the next command waits");
        check(taken_stamps() == std::vector<std::int64_t>{6000}, "after on_refused threw, stamp 6000 taken");
        // m2: two threads in execute() at once run one command after the other, in arrival order
        for (std::int64_t s = 7000; s < 7006; ++s)
        {
            sender.put(command(s).serialize());
        }
        check(soon([&] { return reader->waiting() == 6; }), "six commands wait");
        std::atomic<int> running{0};
        std::atomic<bool> overlap{false};
        std::vector<std::int64_t> order;
        const auto run = [&](const ros::Command& c) {
            if (running.fetch_add(1) != 0)
            {
                overlap.store(true);
            }
            {
                std::lock_guard lock(mutex);
                order.push_back(c.stamp_ns);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
            running.fetch_sub(1);
        };
        std::thread one([&] {
            while (reader->execute(run))
            {
            }
        });
        std::thread two([&] {
            while (reader->execute(run))
            {
            }
        });
        one.join();
        two.join();
        check(not overlap.load() and order == std::vector<std::int64_t>{7000, 7001, 7002, 7003, 7004, 7005},
              "m2: two executors ran one command at a time, in arrival order");
        // execute() inside its own run: refused (RosError), which stops the reader as any failure of run
        sender.put(command(8000).serialize());
        check(soon([&] { return reader->waiting() == 1; }), "one command waits");
        bool inner = false;
        try
        {
            reader->execute([&](const ros::Command&) { reader->execute([](const ros::Command&) {}); });
        }
        catch (const ros::RosError& e)
        {
            inner = std::string(e.what()).find("inside its own run") != std::string::npos;
        }
        check(inner and reader->subscriber().stopped().has_value(), "m2: execute() inside its run refused");
        // m1: readers made and destroyed while commands arrive at a high rate (each refusal runs in Zenoh's thread)
        std::atomic<bool> flood{true};
        std::thread sending([&] {
            std::int64_t s = 100000;
            while (flood.load())
            {
                sender.put(command(++s).serialize());
                sender.put(garbage);  // a payload refusal in Zenoh's thread
            }
        });
        for (int round = 0; round < 20; ++round)
        {
            // one reader of a topic per session takes commands (m-a of the fourth review): the one before stops first
            reader->stop("replaced");
            auto fresh = std::make_unique<ros::CommandReader>(reader_session, *rpart, rpart->node(), topic, type, 2);
            fresh->on_refused([&](const std::string&) { std::this_thread::sleep_for(std::chrono::microseconds(50)); });
            {
                std::lock_guard lock(reader_mutex);
                reader.swap(fresh);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(25));
            fresh.reset();  // the reader before: destroyed under traffic
        }
        {
            std::lock_guard lock(reader_mutex);
            reader.reset();  // destroyed with commands waiting (closed, one line)
        }
        flood.store(false);
        sending.join();
        check(true, "m1: twenty readers destroyed under traffic");
        stop.store(true);
        beat.join();
    }

    // Two threads put commands at once: each count goes out after the one before (the reader refuses none).
    void commands_of_two_threads()
    {
        const std::string endpoint = "tcp/127.0.0.1:" + std::to_string(free_port());
        zenoh::Session reader_session = xblick::open_session(
            {.listen = {endpoint}, .ros = ros::Options{.domain = kDomain, .node = "tt_reader"}});
        zenoh::Session sender_session = xblick::open_session(
            {.connect = {endpoint}, .ros = ros::Options{.domain = kDomain, .node = "tt_sender"}});
        const std::string topic = "/tt_robot/controller/arms/command", type = "moveit_msgs/msg/RobotState";
        const std::shared_ptr<ros::Ros> rpart = ros::of(reader_session), spart = ros::of(sender_session);
        std::mutex mutex;
        std::vector<std::int64_t> taken;
        ros::Subscriber reader(reader_session, *rpart, rpart->node(), topic, type,
                               [&](std::vector<std::uint8_t>&&, const ros::Received& r) {
                                   std::lock_guard lock(mutex);
                                   taken.push_back(*r.command->count);
                               });
        ros::Publisher status(reader_session, *rpart, rpart->node(), ros::status_topic_of(topic),
                              "diagnostic_msgs/msg/DiagnosticArray");
        std::atomic<bool> stop{false};
        std::thread beat([&] {
            while (not stop.load())
            {
                xblick::DiagnosticArray a;
                xblick::DiagnosticStatus st;
                for (const auto& [k, v] : ros::clock_values(reader_session.get_zid().to_string()))
                {
                    st.values.push_back(xblick::KeyValue{k, v});
                }
                a.status.push_back(st);
                status.put(a.serialize());
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
        });
        ros::CommandSender sender(sender_session, *spart, spart->node(), topic, type, std::chrono::milliseconds(250));
        check(soon([&] {
                  return sender.matched() and
                         std::holds_alternative<std::pair<std::string, std::int64_t>>(sender.target());
              }),
              "two threads: the sender knows the clock");
        const xblick::RobotState m;
        const auto burst = [&] {
            for (int i = 0; i < 300; ++i)
            {
                sender.put(m.serialize());
            }
        };
        std::thread one(burst), two(burst);
        one.join();
        two.join();
        check(soon([&] {
                  std::lock_guard lock(mutex);
                  return taken.size() + reader.refused() >= sender.sent();
              }),
              "two threads: every command sent arrived");
        std::lock_guard lock(mutex);
        check(reader.refused() == 0 and std::is_sorted(taken.begin(), taken.end()),
              "two threads: no count refused, in order (" + std::to_string(reader.refused()) + " refused)");
        stop.store(true);
        beat.join();
    }

    // 56a (David, 2026-12-02): a reader whose program holds back every command (control's link while another node's
    // status is on the key) puts its status without zid and clock_ns, with refused/<gid> "<count> held". The sender
    // reads its refusals from that status at once, but takes no clock from it: once its last clock is older than
    // kClockFresh it sends nothing. The binding stays (only busy ends it). Before, such a status was ignored.
    void refusals_in_a_status_without_a_clock()
    {
        const std::string endpoint = "tcp/127.0.0.1:" + std::to_string(free_port());
        zenoh::Session sr = xblick::open_session(
            {.listen = {endpoint}, .ros = ros::Options{.domain = kDomain, .node = "nc_robot"}});
        zenoh::Session ss = xblick::open_session(
            {.connect = {endpoint}, .ros = ros::Options{.domain = kDomain, .node = "nc_client"}});
        const std::string topic = "/nc_robot/controller/arms/command", type = "moveit_msgs/msg/RobotState";
        const auto pr = ros::of(sr), ps = ros::of(ss);
        ros::CommandReader reader(sr, *pr, pr->node(), topic, type);
        ros::Publisher status(sr, *pr, pr->node(), ros::status_topic_of(topic),
                              "diagnostic_msgs/msg/DiagnosticArray");
        ros::CommandSender sender(ss, *ps, ps->node(), topic, type, std::chrono::milliseconds(250));
        std::string own = std::string(ros::kRefusedPrefix);
        for (const std::uint8_t b : sender.publisher().current_gid())
        {
            own += "0123456789abcdef"[b >> 4];
            own += "0123456789abcdef"[b & 15];
        }
        std::atomic<bool> held{false}, stop{false};
        std::thread beat([&] {
            while (not stop.load())
            {
                xblick::DiagnosticArray array;
                xblick::DiagnosticStatus st;
                const auto values = held.load() ? std::vector<std::pair<std::string, std::string>>{{own, "1 held"}}
                                                : reader.status_values();
                for (const auto& [k, v] : values)
                {
                    st.values.push_back(xblick::KeyValue{k, v});
                }
                array.status.push_back(st);
                status.put(array.serialize());
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
        });
        xblick::RobotState m;
        m.joint_state.header.stamp = xblick::Time::from_ns(1000);
        m.multi_dof_joint_state.header.stamp = m.joint_state.header.stamp;
        check(soon([&] { return std::holds_alternative<std::pair<std::string, std::int64_t>>(sender.target()); }) and
                  sender.put(m.serialize()) and soon([&] { return reader.take().has_value(); }),
              "56a: the first command goes out and is taken");
        held.store(true);
        const auto start = std::chrono::steady_clock::now();
        check(soon([&] { return sender.refused_by_reader().rfind("1 held", 0) == 0; }, 1) and
                  std::chrono::steady_clock::now() - start < std::chrono::milliseconds(1000),
              "56a: the sender reads its refusal from the status without a clock at once: " +
                  sender.refused_by_reader());
        std::this_thread::sleep_for(ros::kClockFresh + std::chrono::milliseconds(300));
        m.joint_state.header.stamp = xblick::Time::from_ns(1001);
        m.multi_dof_joint_state.header.stamp = m.joint_state.header.stamp;
        check(not sender.put(m.serialize()) and sender.last_unsent().find("no clock") != std::string::npos and
                  sender.binding_ended().empty(),
              "56a: no clock from that status: nothing sent, the binding stays: " + sender.last_unsent());
        stop.store(true);
        beat.join();
    }

    // Decision 123/131: the reader's status names the publishers it knows (command_publishers: the last announced
    // first, "" for none, as Python's reader), and CommandSender::ready() waits until its own gid is there, once at the
    // start. A reader whose status lacks the value: ready() as soon as a command can go out (one warning line). A
    // reader made again in its session: the sender forgets the old reader's list with its token (review m1 of 123).
    void command_publishers_and_ready()
    {
        const std::string endpoint = "tcp/127.0.0.1:" + std::to_string(free_port());
        zenoh::Session sr = xblick::open_session(
            {.listen = {endpoint}, .ros = ros::Options{.domain = kDomain, .node = "cp_robot"}});
        zenoh::Session ss = xblick::open_session(
            {.connect = {endpoint}, .ros = ros::Options{.domain = kDomain, .node = "cp_client"}});
        const std::string topic = "/cp_robot/controller/arms/command", type = "moveit_msgs/msg/RobotState";
        const std::string key(ros::kPublishersKey);
        const auto pr = ros::of(sr), ps = ros::of(ss);
        const auto hex_of = [](const ros::Gid& gid) {
            std::string hex;
            for (const std::uint8_t b : gid)
            {
                hex += "0123456789abcdef"[b >> 4];
                hex += "0123456789abcdef"[b & 15];
            }
            return hex;
        };
        const auto value_of = [](const std::vector<std::pair<std::string, std::string>>& values,
                                 const std::string& k) -> std::optional<std::string> {
            std::optional<std::string> found;
            for (const auto& [kk, v] : values)
            {
                if (kk == k)
                {
                    check(not found, "a status value once: " + k);
                    found = v;
                }
            }
            return found;
        };
        std::mutex mutex;  // reader
        auto reader = std::make_unique<ros::CommandReader>(sr, *pr, pr->node(), topic, type);
        check(value_of(reader->status_values(), key) == std::string(), "no publisher known yet: \"\"");
        ros::Publisher status(sr, *pr, pr->node(), ros::status_topic_of(topic), "diagnostic_msgs/msg/DiagnosticArray");
        // what the status says: 0 as the reader, 1 without `hidden` in command_publishers (the reader has not seen
        // its token yet), 2 without the value (a reader of an older version), 3 no status at all
        std::atomic<int> mode{0};
        std::string hidden;
        std::atomic<bool> stop{false};
        std::thread beat([&] {
            while (not stop.load())
            {
                {
                    std::lock_guard lock(mutex);
                    if (reader and mode.load() != 3)
                    {
                        xblick::DiagnosticArray array;
                        xblick::DiagnosticStatus st;
                        for (auto [k, v] : reader->status_values())
                        {
                            if (k == key and mode.load() == 2)
                            {
                                continue;
                            }
                            if (k == key and mode.load() == 1)
                            {
                                std::string kept;
                                std::istringstream words(v);
                                for (std::string w; words >> w;)
                                {
                                    if (w != hidden)
                                    {
                                        kept += (kept.empty() ? "" : " ") + w;
                                    }
                                }
                                v = kept;
                            }
                            st.values.push_back(xblick::KeyValue{k, v});
                        }
                        array.status.push_back(st);
                        status.put(array.serialize());
                    }
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
        });
        const auto goes_out = [](ros::CommandSender& s) {
            return s.matched() and std::holds_alternative<std::pair<std::string, std::int64_t>>(s.target());
        };
        const auto known = [&] {
            std::lock_guard lock(mutex);
            return reader ? value_of(reader->status_values(), key).value_or("?") : std::string("?");
        };
        ros::CommandSender one(ss, *ps, ps->node(), topic, type, std::chrono::milliseconds(250));
        const std::string first = hex_of(one.publisher().current_gid());
        check(soon([&] { return known() == first; }), "the reader names the sender's gid: " + known());
        {
            std::lock_guard lock(mutex);
            hidden = first;
        }
        mode.store(1);
        check(soon([&] { return goes_out(one) and one.known_by_reader() == false; }),
              "a command could go out, but the reader does not name the sender");
        const auto start = std::chrono::steady_clock::now();
        check(not one.ready(std::chrono::milliseconds(300)) and
                  std::chrono::steady_clock::now() - start >= std::chrono::milliseconds(300),
              "ready() waits while the reader does not name the sender, and times out");
        mode.store(0);
        check(one.ready(std::chrono::seconds(5)) and one.known_by_reader() == true,
              "ready() once the reader names the sender");
        xblick::RobotState m;
        m.joint_state.header.stamp = xblick::Time::from_ns(1000);
        m.multi_dof_joint_state.header.stamp = m.joint_state.header.stamp;
        check(one.put(m.serialize()) and soon([&] {
                  std::lock_guard lock(mutex);
                  return reader->take().has_value();
              }),
              "the first command after ready() is taken");
        {
            ros::CommandSender two(ss, *ps, ps->node(), topic, type, std::chrono::milliseconds(250));
            const std::string second = hex_of(two.publisher().current_gid());
            check(soon([&] { return known() == second + " " + first; }),
                  "the last announced first: " + known());
            check(two.ready(std::chrono::seconds(5)), "the second sender is ready");
        }
        check(soon([&] { return known() == first; }), "a gid goes with its token: " + known());
        {
            // the cap (review of 131, m4 a): 16 publishers announced after `one` push it out of the value
            std::vector<std::unique_ptr<ros::Publisher>> others;
            for (int i = 0; i < static_cast<int>(ros::kMaxStatusPublishers); ++i)
            {
                others.push_back(std::make_unique<ros::Publisher>(ss, *ps, ps->node(), topic, type));
            }
            const std::string newest = hex_of(others.back()->current_gid());
            check(soon([&] {
                      const std::string v = known();
                      return std::count(v.begin(), v.end(), ' ') == 15 and v.rfind(newest, 0) == 0 and
                             v.find(first) == std::string::npos;
                  }),
                  "at most 16 gids, the newest first, the oldest pushed out: " + known());
            check(soon([&] { return one.known_by_reader() == false; }) and
                      not one.ready(std::chrono::milliseconds(200)),
                  "pushed out: ready() times out although the reader knows the sender (fails safe)");
        }
        check(soon([&] { return known() == first; }), "the others' gids go with their tokens: " + known());
        mode.store(2);
        check(soon([&] { return not one.known_by_reader().has_value(); }), "a reader without the value: none");
        check(one.ready(std::chrono::seconds(1)) and one.ready(std::chrono::seconds(1)),
              "ready() against a reader without the value: as soon as a command can go out (one warning line)");
        // review m1 of decision 123: a reader made again in the same session is not taken for the old one
        mode.store(0);
        check(soon([&] { return one.known_by_reader() == true; }), "known again");
        mode.store(3);  // no status in flight from the old reader when its token goes
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        std::vector<std::pair<std::string, std::string>> last;
        {
            std::lock_guard lock(mutex);
            last = reader->status_values();
            reader.reset();
        }
        check(soon([&] { return one.known_by_reader() == false; }), "m1: the old reader's list goes with its token");
        // the old reader's last status, late (a status in flight, spec 9.10.6): its list counts again until a reader's
        // token of that session comes (review of 131, m4 c: the forgetting when a token comes)
        {
            xblick::DiagnosticArray array;
            xblick::DiagnosticStatus st;
            for (const auto& [k, v] : last)
            {
                st.values.push_back(xblick::KeyValue{k, v});
            }
            array.status.push_back(st);
            status.put(array.serialize());
        }
        check(soon([&] { return one.known_by_reader() == true; }), "a late status of the old reader: its list again");
        {
            std::lock_guard lock(mutex);
            reader = std::make_unique<ros::CommandReader>(sr, *pr, pr->node(), topic, type);
        }
        check(soon([&] { return one.readers().size() == 1; }) and one.known_by_reader() == false,
              "m1: the new reader's token comes; no list until its own status");
        mode.store(0);
        one.rebind(sr.get_zid().to_string());  // the binding ended with the old reader's token
        check(one.ready(std::chrono::seconds(5)) and one.known_by_reader() == true,
              "m1: ready() from the new reader's own status");
        stop.store(true);
        beat.join();
        std::lock_guard lock(mutex);
        reader.reset();
    }

    // C1, C2 and m-a of the fourth review: a sender is bound to the reader of its first command and never moves to
    // another by itself; a reader takes the commands of one publisher at a time (busy), and the sender it refuses
    // busy stops sending; a second reader of a topic in one session is refused while the first takes commands.
    void command_binding_and_hold()
    {
        const std::string endpoint = "tcp/127.0.0.1:" + std::to_string(free_port());
        const auto open = [&](const char* node, bool listen) {
            return xblick::open_session(listen ? xblick::SessionOptions{.listen = {endpoint},
                                                                        .ros = ros::Options{.domain = kDomain,
                                                                                            .node = node}}
                                               : xblick::SessionOptions{.connect = {endpoint},
                                                                        .ros = ros::Options{.domain = kDomain,
                                                                                            .node = node}});
        };
        zenoh::Session sa = open("bh_sim", true), sb = open("bh_robot", false), s1 = open("bh_one", false),
                       s2 = open("bh_two", false);
        const std::string topic = "/bh_robot/controller/arms/command", type = "moveit_msgs/msg/RobotState";
        const std::string status_type = "diagnostic_msgs/msg/DiagnosticArray";
        const auto pa = ros::of(sa), pb = ros::of(sb), p1 = ros::of(s1), p2 = ros::of(s2);
        std::mutex readers_mutex;
        auto a = std::make_unique<ros::CommandReader>(sa, *pa, pa->node(), topic, type);
        std::unique_ptr<ros::CommandReader> b;
        bool second = false;
        try
        {
            ros::CommandReader again(sa, *pa, pa->node(), topic, type);
        }
        catch (const ros::RosError& e)
        {
            second = std::string(e.what()).find("second command reader") != std::string::npos;
        }
        check(second, "m-a: a second command reader of the topic in one session is refused");
        ros::Publisher status_a(sa, *pa, pa->node(), ros::status_topic_of(topic), status_type);
        ros::Publisher status_b(sb, *pb, pb->node(), ros::status_topic_of(topic), status_type);
        const auto status_of = [](const std::vector<std::pair<std::string, std::string>>& values) {
            xblick::DiagnosticArray array;
            xblick::DiagnosticStatus st;
            for (const auto& [k, v] : values)
            {
                st.values.push_back(xblick::KeyValue{k, v});
            }
            array.status.push_back(st);
            return array.serialize();
        };
        std::atomic<bool> stop{false};
        std::thread beat([&] {
            while (not stop.load())
            {
                {
                    std::lock_guard lock(readers_mutex);
                    if (a)
                    {
                        status_a.put(status_of(a->status_values()));
                    }
                    if (b)
                    {
                        status_b.put(status_of(b->status_values()));
                    }
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
        });
        std::int64_t stamp = 1000;
        const auto next = [&stamp] {
            xblick::RobotState m;
            m.joint_state.header.stamp = xblick::Time::from_ns(++stamp);
            m.multi_dof_joint_state.header.stamp = m.joint_state.header.stamp;
            return m.serialize();
        };
        const auto taken = [&](ros::CommandReader& r) {
            std::size_t n = 0;
            while (r.take())
            {
                ++n;
            }
            return n;
        };
        const std::string zid_a = sa.get_zid().to_string(), zid_b = sb.get_zid().to_string();
        ros::CommandSender one(s1, *p1, p1->node(), topic, type, std::chrono::milliseconds(250));
        ros::CommandSender two(s2, *p2, p2->node(), topic, type, std::chrono::milliseconds(250));
        const auto ready = [](ros::CommandSender& s) {
            return soon([&] { return std::holds_alternative<std::pair<std::string, std::int64_t>>(s.target()); });
        };
        check(ready(one) and ready(two), "binding: both senders know the one reader's clock");
        check(one.put(next()) and one.bound() == zid_a, "C1: the first command binds the sender to its reader");
        check(soon([&] { return a->waiting() == 1; }) and taken(*a) == 1, "the first sender's command is taken");
        // C2: the second sender's commands are refused busy; it learns it and sends no more
        check(two.put(next()), "C2: the second sender's first command goes out");
        check(soon([&] { return two.binding_ended().find("busy") != std::string::npos; }),
              "C2: the second sender's binding ends, refused busy: " + two.refused_by_reader());
        check(not two.put(next()) and two.last_unsent().find("busy") != std::string::npos and
                  two.last_unsent().find(zid_a) != std::string::npos,
              "C2: put() is false and names the bound session: " + two.last_unsent());
        check(one.put(next()) and soon([&] { return a->waiting() == 1; }) and taken(*a) == 1,
              "C2: the holder's commands are still taken");
        // C1: the robot comes up, then the simulation's reader goes: the bound sender sends nothing to the robot
        {
            std::lock_guard lock(readers_mutex);
            b = std::make_unique<ros::CommandReader>(sb, *pb, pb->node(), topic, type);
        }
        ros::CommandSender late(s2, *p2, p2->node(), topic, type, std::chrono::milliseconds(250));
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        check(one.put(next()) and soon([&] { return a->waiting() == 1; }) and taken(*a) == 1,
              "C1: with a second reader up, the bound sender still sends to its own");
        check(not late.put(next()) and late.last_unsent().find("clocks") != std::string::npos,
              "two readers' clocks and no node named: nothing sent: " + late.last_unsent());
        {
            std::lock_guard lock(readers_mutex);
            a.reset();
        }
        const std::uint64_t refused_b = b->refused();  // the not_target refusals of the commands meant for a
        check(soon([&] { return not one.binding_ended().empty(); }), "C1: the binding ends with the reader's token");
        for (int i = 0; i < 10; ++i)
        {
            check(not one.put(next()), "C1: no command goes to the other reader");
        }
        check(one.last_unsent().find("bound to the reader of session " + zid_a) != std::string::npos and
                  one.last_unsent().find("rebind") != std::string::npos,
              "C1: the reason names the bound session and how to go on: " + one.last_unsent());
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        check(b->waiting() == 0 and b->refused() == refused_b, "C1: the robot got nothing");
        // a sender that names no reader and saw two readers' clocks at once never binds by itself, also once one goes
        // (once the gone reader's clock is no longer fresh, after kClockFresh; nothing goes out meanwhile either)
        check(soon([&] {
                  return not late.put(next()) and late.last_unsent().find("never binds") != std::string::npos;
              }),
              "the rule of two clocks seen: no binding by itself: " + late.last_unsent());
        check(late.sent() == 0, "the sender that saw two clocks sent nothing");
        // rebind on purpose: the robot takes the commands
        one.rebind(zid_b);
        check(soon([&] { return one.put(next()); }) and one.bound() == zid_b and
                  soon([&] { return b->waiting() >= 1; }),
              "C1: after rebind(node) the robot takes the sender's commands: " + one.last_unsent());
        stop.store(true);
        beat.join();
    }

    // Review 57, m1: hold() for a publisher whose token went between a command's receipt and its effect refuses the
    // command as unknown_publisher (it returned true, so the command took effect beside a later holder).
    void hold_refuses_a_publisher_whose_token_went()
    {
        zenoh::Session session = xblick::open_session({.ros = ros::Options{.domain = kDomain, .node = "hold_gone"}});
        const auto part = ros::of(session);
        const std::string topic = "/hold_gone/controller/arms/command", type = "moveit_msgs/msg/RobotState";
        std::vector<std::string> reasons;
        std::mutex reasons_mutex;
        ros::Subscriber reader(session, *part, part->node(), topic, type,
                               [](std::vector<std::uint8_t>&&, const ros::Received&) {});
        reader.on_refused([&](const std::string& why) {
            std::lock_guard lock(reasons_mutex);
            reasons.push_back(why);
        });
        auto publisher = std::make_unique<ros::Publisher>(session, *part, part->node(), topic, type);
        const ros::Gid gid = publisher->entity().gid;
        check(soon([&] { return reader.hold(gid); }), "m1: a publisher whose token is there holds the reader");
        publisher.reset();
        check(soon([&] { return not reader.hold(gid); }), "m1: once its token went, hold() refuses it");
        std::lock_guard lock(reasons_mutex);
        check(not reasons.empty() and reasons.back().find("(unknown_publisher,") != std::string::npos,
              "m1: the refusal's case is unknown_publisher: " + (reasons.empty() ? std::string() : reasons.back()));
    }

    // A command service (CommandQuery's default, command and ros_head on) refuses a request without our command
    // object: ROS's 33 bytes only (a stock client, ros2 service call) and no attachment at all (spec 9.9.3); C++
    // executed both. The plain mode, named (command = false), executes the 33 bytes alone and, as Python, refuses a
    // request without ROS's attachment (N6 of the second review: C++ took it as nothing to check).
    void command_service_refuses_plain_requests()
    {
        zenoh::Session session = xblick::open_session({.ros = ros::Options{.domain = kDomain, .node = "plain_cmd"}});
        const std::string zid = session.get_zid().to_string();
        const std::string type = "xblick_msgs/srv/TorqueStep";
        const std::string ok = "ok";
        const std::string invalid = std::string("text/plain;") + std::string(xblick::protocol::kInvalidCommand);
        for (const bool plain_mode : {false, true})
        {
            const std::string name = plain_mode ? "/plain_cmd/plain_step" : "/plain_cmd/torque_step";
            const std::string key = ros::data_key(kDomain, name, type, ros::hash_of(type));
            std::atomic<int> executed{0};
            zenoh::Session::QueryableOptions qoptions;
            qoptions.complete = true;  // a ROS service (ros::data_key), as ros::Service
            auto queryable = session.declare_queryable(
                zenoh::KeyExpr(key),
                [&, plain_mode, key, name](const zenoh::Query& query) {
                    try
                    {
                        std::optional<xblick::CommandQuery> received;
                        if (plain_mode)
                        {
                            received.emplace(query, zid, name, true, false);  // said: the plain mode
                        }
                        else
                        {
                            received.emplace(query, zid, name);  // the default
                        }
                        received->check_deadline();
                        ++executed;
                        query.reply(zenoh::KeyExpr(key), zenoh::Bytes(std::string("done")));
                    }
                    catch (const xblick::CommandRefused& refused)
                    {
                        xblick::refuse(query, refused);
                    }
                },
                zenoh::closures::none, std::move(qoptions));
            for (const bool with_head : {true, false})
            {
                auto answers = std::make_shared<Answers<std::string>>();
                zenoh::Session::GetOptions options;
                options.target = Z_QUERY_TARGET_ALL_COMPLETE;  // as ROS clients ask
                options.consolidation = zenoh::QueryConsolidation(Z_CONSOLIDATION_MODE_NONE);
                if (with_head)
                {
                    options.attachment = zenoh::Bytes(ros::encode_attachment(1, 0, ros::Gid{}));
                }
                options.payload = zenoh::Bytes(std::string("x"));
                options.timeout_ms = 2000;
                session.get(
                    zenoh::KeyExpr(key), "",
                    [answers](const zenoh::Reply& reply) {
                        answers->add(reply.is_ok() ? std::string("ok") : reply.get_err().get_encoding().as_string());
                    },
                    [answers] { answers->end(); }, std::move(options));
                const auto got = answers->wait("a plain request");
                const std::string expected = plain_mode and with_head ? ok : invalid;
                check(got.size() == 1 and got.front() == expected,
                      std::string(plain_mode ? "the plain mode: " : "a command service: ") + "a request " +
                          (with_head ? "with the 33 bytes only" : "without an attachment") + " is " +
                          (expected == ok ? "executed" : "refused as invalid"));
            }
            check(executed.load() == (plain_mode ? 1 : 0), "only the plain mode executes the 33 bytes alone");
        }
    }

    // The publisher and reader rules of 0.6 on one session: addresses, one sequence number per message, the
    // private address of a reader with another backends part, a different hash (warned, strict), a command without
    // our object (refused).
    void wire_rules(zenoh::Session& session, ros::Ros& part)
    {
        const std::string image = "sensor_msgs/msg/Image";
        struct Seen
        {
            std::mutex mutex;
            std::vector<std::pair<std::string, std::int64_t>> samples;  // key, seq
            std::vector<std::string> tails;
        };
        auto seen = std::make_shared<Seen>();
        ros::Publisher pub(session, part, part.node(), "/wire/image_raw", image, ros::kStreamQos,
                           ros::Addresses{.cpu = true, .shm = true, .cuda = false});
        const std::string k = pub.key();
        auto all = session.declare_subscriber(
            zenoh::KeyExpr(k + "/**"),
            [seen](const zenoh::Sample& s) {
                const auto a = ros::decode_attachment(s.get_attachment()->get().as_vector());
                std::lock_guard lock(seen->mutex);
                seen->samples.emplace_back(std::string(s.get_keyexpr().as_string_view()), a.seq);
                seen->tails.push_back(a.tail);
            },
            zenoh::closures::none);
        auto key_itself = session.declare_subscriber(
            zenoh::KeyExpr(k),
            [seen](const zenoh::Sample&) {
                std::lock_guard lock(seen->mutex);
                seen->samples.emplace_back("K", 0);
            },
            zenoh::closures::none);
        check(soon([&] { return pub.matched(ros::Address::Cpu) and pub.matched(ros::Address::Shm); }),
              "a ** subscriber below K matches both addresses");
        check(not pub.matched(ros::Address::Cuda), "an address it did not declare is never matched");
        for (int i = 0; i < 2; ++i)
        {
            auto m = pub.message();
            m.put(ros::Address::Shm, std::vector<std::uint8_t>{1}, [](std::int64_t ns) {
                return "{\"v\":1,\"seq\":9,\"publish_ns\":" + std::to_string(ns) + "}";
            });
            m.put(ros::Address::Cpu, std::vector<std::uint8_t>{2});
        }
        check(soon([&] {
                  std::lock_guard lock(seen->mutex);
                  return seen->samples.size() >= 4;
              }),
              "four puts arrive");
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        {
            std::lock_guard lock(seen->mutex);
            check(seen->samples.size() == 4, "nothing on K itself (rule 6.1.1)");
            check(seen->samples.size() == 4 and seen->samples[0].second == 1 and seen->samples[1].second == 1 and
                      seen->samples[2].second == 2 and seen->samples[3].second == 2,
                  "one sequence number per message on both addresses, from 1 (rule 5.1.7)");
            check(seen->samples.size() == 4 and
                      seen->samples[0].first == k + "/_buf_xblick_shm/" + ros::pc_chunk(part.pc_id()) and
                      seen->samples[1].first == k + "/_buf_cpu",
                  "the ring note's address of this PC (rule 6.6) and the bytes' address");
            check(seen->tails.size() == 4 and ros::tail_is_ours(seen->tails[0]) and seen->tails[1].empty(),
                  "the tail where given");
        }
        // a stock reader with acceptable_buffer_backends (backends:cuda:) listens on K and K/_buf/<gid> only: the
        // bytes go there too (probe of 2026-11-29)
        {
            ros::Token stock;
            stock.domain = part.domain();
            stock.zid = "0123456789abcdef0123456789abcdef";
            stock.node_id = "0";
            stock.entity_id = "10";
            stock.kind = std::string(ros::kSubscription);
            stock.enclave = "/";
            stock.ns = "/";
            stock.node = "stock_gpu_reader";
            stock.topic = "/wire/image_raw";
            stock.type_name = image;
            stock.type_hash = ros::hash_of(image);
            stock.qos = ros::kStreamQos;
            stock.backends = std::string(ros::kCudaBackends);
            const std::string token_key = stock.key();
            auto got = std::make_shared<std::atomic<int>>(0);
            auto private_reader = session.declare_subscriber(
                zenoh::KeyExpr(ros::private_address(k, ros::gid(token_key))),
                [got](const zenoh::Sample&) { ++*got; }, zenoh::closures::none);
            auto token = session.liveliness_declare_token(zenoh::KeyExpr(token_key));
            check(soon([&] { return pub.private_readers().size() == 1; }), "the private reader is known");
            check(soon([&] {
                      pub.put(std::vector<std::uint8_t>{3});
                      return got->load() > 0;
                  }),
                  "its bytes on its private address");
        }
        check(soon([&] { return pub.private_readers().empty(); }), "gone with its token");

        // a different hash: the reader warns and decodes (other_hash); a strict one stops; a callback that throws on
        // a sample of another hash stops the reader (rule 12.5)
        const std::string other = "RIHS01_" + std::string(64, 'a');
        const std::string other_key = ros::data_key(part.domain(), "/wire/joints", "sensor_msgs/msg/JointState", other);
        auto taken = std::make_shared<std::atomic<int>>(0);
        auto marked = std::make_shared<std::atomic<bool>>(false);
        ros::Subscriber relaxed(session, part, part.node(), "/wire/joints", "sensor_msgs/msg/JointState",
                                [taken, marked](std::vector<std::uint8_t>&&, const ros::Received& r) {
                                    ++*taken;
                                    marked->store(r.other_hash);
                                },
                                ros::kStreamQos, ros::Reads::Bytes, false);
        ros::Subscriber strict(session, part, part.node(), "/wire/joints", "sensor_msgs/msg/JointState",
                               [](std::vector<std::uint8_t>&&, const ros::Received&) {}, ros::kStreamQos,
                               ros::Reads::Bytes, true);
        ros::Subscriber failing(session, part, part.node(), "/wire/joints", "sensor_msgs/msg/JointState",
                                [](std::vector<std::uint8_t>&&, const ros::Received&) {
                                    throw std::runtime_error("does not decode");
                                },
                                ros::kStreamQos, ros::Reads::Bytes, false);
        {
            auto foreign = session.declare_publisher(zenoh::KeyExpr(other_key));
            check(soon([&] { return foreign.get_matching_status().matching; }), "the readers listen with *");
            zenoh::Publisher::PutOptions options;
            options.attachment = zenoh::Bytes(ros::encode_attachment(1, 0, ros::Gid{}));
            foreign.put(zenoh::Bytes(std::vector<std::uint8_t>{0, 1, 0, 0}), std::move(options));
        }
        check(soon([&] { return taken->load() == 1; }) and marked->load(), "warned and taken, marked other_hash");
        check(soon([&] { return strict.error() != nullptr; }), "the strict reader stopped");
        check(soon([&] { return failing.error() != nullptr; }), "a sample of another hash that does not decode stops it");
        check(relaxed.error() == nullptr, "the relaxed reader goes on");

        // a command topic: always strict, and a sample without our object refused (issue #52)
        auto commands = std::make_shared<std::atomic<int>>(0);
        ros::Subscriber command(session, part, part.node(), "/wire/command/joints", "sensor_msgs/msg/JointState",
                                [commands](std::vector<std::uint8_t>&&, const ros::Received&) { ++*commands; });
        check(command.strict(), "a command reader is strict");  // a foreign publisher refused (below), no stop
        ros::Publisher commander(session, part, part.node(), "/wire/command/joints", "sensor_msgs/msg/JointState");
        check(soon([&] { return commander.matched(); }), "the command reader is matched");
        const xblick::JointState empty{};
        // our object with the command object of spec 9.10: for this session's reader, a deadline ahead, a count
        const std::string zid = session.get_zid().to_string();
        const auto command_object = [zid](std::int64_t ns, int count) {
            return "{\"v\":1,\"seq\":" + std::to_string(count) + ",\"publish_ns\":" + std::to_string(ns) +
                   ",\"source\":\"test\",\"xblick_command\":1,\"node\":\"" + zid + "\",\"deadline_ns\":" +
                   std::to_string(xblick::command_clock_ns() + 200000000) + ",\"count\":" + std::to_string(count) +
                   ",\"start\":\"0123456789abcdef\",\"zid\":\"" + zid + "\"}";
        };
        commander.put(empty.serialize());
        commander.put(empty.serialize(), [&](std::int64_t ns) { return command_object(ns, 1); });
        check(soon([&] { return commands->load() == 1; }), "one of two commands taken: the one with our object");
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        check(commands->load() == 1 and command.refused() == 1, "the one without our object refused");

        // a publisher of another type hash on the command topic: its commands refused and counted, the reader goes
        // on with the others' (rule 12.8)
        {
            const std::string foreign_key = ros::data_key(part.domain(), "/wire/command/joints",
                                                          "sensor_msgs/msg/JointState", other);
            auto foreign = session.declare_publisher(zenoh::KeyExpr(foreign_key));
            check(soon([&] { return foreign.get_matching_status().matching; }), "the command reader listens with *");
            for (int k = 0; k < 2; ++k)
            {
                zenoh::Publisher::PutOptions options;
                options.attachment =
                    zenoh::Bytes(ros::encode_attachment(k + 1, 0, ros::Gid{}, "{\"v\":1,\"source\":\"other\"}"));
                foreign.put(zenoh::Bytes(std::vector<std::uint8_t>{0, 1, 0, 0}), std::move(options));
            }
        }
        check(soon([&] { return command.refused() == 3; }), "the foreign publisher's two commands refused");
        commander.put(empty.serialize(), [&](std::int64_t ns) { return command_object(ns, 2); });
        check(soon([&] { return commands->load() == 2; }) and command.error() == nullptr,
              "the reader did not stop: the right publisher's next command is taken");
    }

    void live()
    {
        zenoh::Session session = xblick::open_session(
            {.local_router = false,
             .ros = ros::Options{.domain = kDomain, .node = "test_ros", .follow_parameters = true}});
        const std::shared_ptr<ros::Ros> part = ros::of(session);
        check(part != nullptr, "the session takes part in ROS");
        if (not part)
        {
            return;
        }
        wire_rules(session, *part);
        const std::string tf = std::string(xblick::protocol::kTFMessageType.name);
        const std::string zid = session.get_zid().to_string();
        const std::string own = std::string(ros::kAdminSpace) + "/" + std::to_string(kDomain) + "/" + zid + "/*/*/";

        // transient local: matched() always (as Python's), and a late subscriber gets every sample of the cache's
        // depth, not one (the history query keeps every reply)
        const ros::Qos history{.durability = ros::kTransientLocal, .depth = 3};
        ros::Publisher cached(session, *part, part->node(), "/history_test", tf, history);
        ros::Publisher plain(session, *part, part->node(), "/plain_test", tf);
        check(cached.matched(), "a transient-local publisher is matched without a subscriber");
        check(not plain.matched(), "a volatile publisher without a subscriber is not");

        // any Zenoh subscriber on the publisher's address counts (rule 6.1.2), also one on ** (a storage, z_sub, a
        // traffic meter), and none once it has gone
        {
            auto everything = session.declare_subscriber(
                zenoh::KeyExpr("**"), [](const zenoh::Sample&) {}, zenoh::closures::none);
            check(soon([&] { return plain.matched(); }), "a Zenoh subscriber on ** counts");
        }
        check(soon([&] { return not plain.matched(); }), "no longer once that subscriber has gone");
        {
            ros::Subscriber reader(session, *part, part->node(), "/plain_test", tf,
                                   [](std::vector<std::uint8_t>&&, const ros::Received&) {});
            check(soon([&] { return plain.matched(); }), "a reader of the topic (its pattern with *) matches");
        }
        for (std::uint8_t i = 1; i <= 4; ++i)
        {
            const std::vector<std::uint8_t> payload{i};
            cached.put(payload);
        }
        struct Got
        {
            std::mutex mutex;
            std::set<int> payloads;  // each sample's one byte (-1: another size)
        };
        auto got = std::make_shared<Got>();
        {
            ros::Subscriber late(
                session, *part, part->node(), "/history_test", tf,
                [got](std::vector<std::uint8_t>&& payload, const ros::Received&) {
                    std::lock_guard lock(got->mutex);
                    got->payloads.insert(payload.size() == 1 ? payload[0] : -1);
                },
                history);
            const auto all = [got] {
                std::lock_guard lock(got->mutex);
                return got->payloads.size() >= 3;
            };
            check(soon(all), "a late transient-local subscriber gets the depth-3 history");
            std::this_thread::sleep_for(std::chrono::milliseconds(200));  // a fourth would have come by now
            std::lock_guard lock(got->mutex);
            check(got->payloads == std::set<int>{2, 3, 4},
                  "the history: the last 3 samples, not the one before them");
        }

        // one /tf_static reader per Ros, shared by the static publishers, gone with the last of them
        const std::string static_readers = own + "MS/%/%/test_ros/%tf_static/**";
        {
            const auto a = ros::tf_publisher(session, true);
            const auto b = ros::tf_publisher(session, true);
            check(a and b and a->companion_ and a->companion_ == b->companion_,
                  "two static publishers share one /tf_static reader");
            check(tokens(session, static_readers).size() == 1, "one /tf_static subscription in ROS's graph");
        }
        check(tokens(session, static_readers).empty(), "the /tf_static reader goes with the last static publisher");

        // the program's first Parameters rename its node (follow_parameters): its entities declared anew under the
        // new name; the services without parameters of the old name go
        const std::string old_publisher = own + "MP/%/%/test_ros/%history_test/**";
        const std::string new_publisher = own + "MP/%/%test%cam/probe/%history_test/**";
        check(part->parameterless_sets() == 1, "open_session served the node without parameters");
        check(tokens(session, own + "SS/%/%/test_ros/**").size() == 6, "six services without parameters");
        check(listed(session, "/test_ros") == std::vector<std::vector<std::string>>{{}},
              "the node without parameters answers list_parameters, with no names");
        for (int round = 0; round < 4; ++round)
        {
            const std::string r = " (round " + std::to_string(round) + ")";
            {
                xblick::Parameters parameters(session, "probe", "test/cam");
                parameters.declare("gain", 1.0);
                check(part->node().fully_qualified() == "/test/cam/probe", "the node takes its parameters' name" + r);
                check(*cached.entity().token.topic == "/history_test" and cached.entity().token.node == "probe" and
                          cached.entity().token.ns == "/test/cam",
                      "a publisher made before is renamed" + r);
                check(tokens(session, old_publisher).empty() and tokens(session, new_publisher).size() == 1,
                      "its token goes under the new name" + r);
                check(tokens(session, own + "SS/%/%/test_ros/**").empty(), "the old name's services go" + r);
                check(tokens(session, own + "SS/%/%test%cam/probe/**").size() == 6, "six services of theirs" + r);
                check(listed(session, "/test/cam/probe") == std::vector<std::vector<std::string>>{{"gain"}},
                      "only the Parameters answer while they live" + r);
            }
            check(part->parameterless_sets() == 2, "one set per node name, served again, not made anew" + r);
            check(tokens(session, own + "SS/%/%test%cam/probe/**").size() == 6, "six services without parameters" + r);
            check(listed(session, "/test/cam/probe") == std::vector<std::vector<std::string>>{{}},
                  "after them, the node without parameters answers alone" + r);
        }
    }
}  // namespace

int main()
{
    // keys and names
    check(ros::data_key(87, "/chatter", "std_msgs/msg/String", ros::hash_of("std_msgs/msg/String")) == kChatterKey,
          "data key of /chatter");
    check(ros::dds_type("sensor_msgs/msg/Image") == "sensor_msgs::msg::dds_::Image_", "dds_type");
    check(ros::dds_type("rcl_interfaces/srv/SetParameters") == "rcl_interfaces::srv::dds_::SetParameters_",
          "dds_type of a service");
    check(ros::type_of_dds("tf2_msgs::msg::dds_::TFMessage_") == "tf2_msgs/msg/TFMessage", "type_of_dds");
    refused([] { ros::dds_type("sensor_msgs/Image"); }, "dds_type without msg");
    check(ros::topic_of("test/camera/color/image_raw") == "/test/camera/color/image_raw", "topic_of");
    for (const char* bad : {"rc-visard/color/image_raw", "test/3d/points", "a//b"})
    {
        refused([bad] { ros::topic_of(bad); }, std::string("topic_of ") + bad);
    }
    check(ros::node_name_of("xblick test-camera") == "xblick_test_camera", "node_name_of");
    check(ros::node_name_of("3d") == "_3d", "node_name_of a leading digit");
    check(ros::split_node("/test/camera/boxer") == std::make_pair(std::string("/test/camera"), std::string("boxer")),
          "split_node");
    check(ros::split_node("/talker") == std::make_pair(std::string("/"), std::string("talker")), "split_node /talker");
    check(ros::commanding("robot/controller/arm/command") and ros::commanding("robot/command/joints") and
              not ros::commanding("robot/commands/x") and not ros::commanding("test/camera/color/image_raw"),
          "commanding");
    // a simulated robot's echo is no command topic (rule 9.10.11, decision 29 (a))
    check(not ros::commanding("/robot/" + std::string(xblick::protocol::kCommanded) + "/joints") and
              not ros::refuses_without_tail("/robot/commanded/tf"),
          "commanded is no command topic");

    // the attachment of a talker sample
    const std::vector<std::uint8_t> bytes = unhex(kChatterAttachment);
    const ros::Attachment a = ros::decode_attachment(bytes);
    check(a.seq == 3 and a.source_ns > 1'700'000'000LL * 1'000'000'000LL, "attachment's seq and stamp");
    check(ros::encode_attachment(a.seq, a.source_ns, a.gid) == bytes, "attachment written back");
    check(a.gid == ros::gid(kTalkerChatter), "the sample's gid is its publisher token's gid");
    refused([] { ros::decode_attachment(std::vector<std::uint8_t>{}); }, "an empty attachment");
    refused([&] { ros::decode_attachment(std::span(bytes).first(32)); }, "a short attachment");
    std::vector<std::uint8_t> length = bytes;
    length[16] = 15;
    refused([&] { ros::decode_attachment(length); }, "an attachment with length byte 15");

    // tokens read and written back
    for (const std::string& key : {kTalkerChatter, kListenerChatter, kTalkerNode, kTalkerRosout, kStaticTf, kTalkerGet,
                                   kLyricalCam2image, kLyricalShowimage})
    {
        check(ros::Token::parse(key).key() == key, "token read and written back: " + key);
    }
    const ros::Token t = ros::Token::parse(kStaticTf);
    check(t.domain == 87 and t.kind == "MP" and t.ns == "/" and t.topic == "/tf_static" and
              t.type_name == "tf2_msgs/msg/TFMessage" and t.qos == ros::kTfStaticQos,
          "the parts of /tf_static's token");
    check(ros::Token::parse(kTalkerGet).topic == "/talker/get_parameters", "a service's token");
    check(ros::Token::parse(kTalkerNode).fully_qualified_node() == "/talker", "a node's token");
    for (std::string bad : {std::string("@ros2_lv/87/x"), kTalkerChatter + "/extra"})
    {
        refused([bad] { ros::Token::parse(bad); }, "token " + bad);
    }
    std::string kind = kTalkerChatter;
    kind.replace(kind.find("/MP/"), 4, "/XX/");
    refused([kind] { ros::Token::parse(kind); }, "a token of kind XX");

    // Lyrical's optional 14th part: read and kept, the gid over the whole token; another 14th part or a 15th refused
    const ros::Token lyrical = ros::Token::parse(kLyricalCam2image);
    check(lyrical.kind == "MP" and lyrical.type_name == "sensor_msgs/msg/Image" and lyrical.backends == "backends:cpu:",
          "the parts of cam2image's token");
    check(ros::Token::parse(kLyricalShowimage).backends == ros::kCpuBackends, "showimage's backends");
    check(not ros::Token::parse(kTalkerChatter).backends, "no backends in a Jazzy token");
    const ros::Gid lyrical_gid = ros::gid(kLyricalCam2image);
    check(std::vector<std::uint8_t>(lyrical_gid.begin(), lyrical_gid.end()) == unhex(kLyricalCam2imageGid),
          "cam2image's gid is the one in its samples");
    std::string not_backends = kLyricalCam2image;
    not_backends.replace(not_backends.find("/backends:"), 10, "/b:");
    for (std::string bad : {not_backends, kLyricalCam2image + "/backends:cpu:", kTalkerNode + "/backends:cpu:"})
    {
        refused([bad] { ros::Token::parse(bad); }, "token " + bad);
    }

    // buffer types (section 6): a volatile endpoint of one is buffered; a transient-local one, another type and a
    // service are not; an unknown message type refused
    check(ros::buffered("sensor_msgs/msg/Image", ros::kStreamQos) and
              ros::buffered("sensor_msgs/msg/PointCloud2", ros::kStreamQos) and
              ros::buffered("xblick_msgs/msg/CompressedPointCloud2", ros::kStreamQos),
          "buffered types");
    check(not ros::buffered("sensor_msgs/msg/Image", ros::Qos{.durability = ros::kTransientLocal, .depth = 1}) and
              not ros::buffered("xblick_msgs/msg/Rays", ros::kRaysQos),
          "not buffered when transient local");
    check(not ros::buffered("sensor_msgs/msg/CameraInfo", ros::kStreamQos) and
              not ros::buffered("rcl_interfaces/srv/GetParameters", ros::kParametersQos),
          "CameraInfo and services are not buffered");
    refused([] { ros::buffered("sensor_msgs/msg/Range", ros::kStreamQos); }, "a type of unknown buffer status");
    for (const auto& [type, hash] : ros::type_hashes())
    {
        check(type.find("/msg/") == std::string::npos or ros::buffer_fields().contains(type),
              "buffer status of " + type);
    }
    const std::string k = "77/x/sensor_msgs::msg::dds_::Image_/RIHS01_0";
    check(ros::address_key(k, ros::Address::Cpu) == k + "/_buf_cpu" and
              ros::address_key(k, ros::Address::Shm, "pc:1/a") == k + "/_buf_xblick_shm/pc%3A1%2Fa" and
              ros::address_key(k, ros::Address::Cuda, "b00t-1d") == k + "/_buf_xblick_cuda/b00t-1d" and
              ros::address_key(k, ros::Address::Key) == k,
          "the addresses (rule 6), the ring addresses of one PC (rule 6.6)");
    refused([&k] { ros::address_key(k, ros::Address::Shm); }, "a ring address without a PC id");
    check(ros::pc_chunk("%;:/*$#?") == "%25%3B%3A%2F%2A%24%23%3F", "a PC id as a key chunk");
    ros::Gid g{};
    g[0] = 0x3d;
    g[15] = 0x81;
    check(ros::private_address(k, g) == k + "/_buf/3d000000000000000000000000000081", "a private address");
    check(ros::data_pattern(77, "/x", "sensor_msgs/msg/Image") == "77/x/sensor_msgs::msg::dds_::Image_/*",
          "a reader's pattern (rule 3.6)");
    check(ros::hash_in_key(k + "/_buf_cpu") == "RIHS01_0" and ros::hash_in_key(kChatterKey).starts_with("RIHS01_df66") and
              ros::hash_in_key("xblick/0/a/info").empty(),
          "the hash in a key (rule 12.2)");

    // the attachment's rest (section 5): written after the 33 bytes, read back; ours only as one JSON object with v 1
    // or the command field
    const std::string tail = R"({"v":1,"seq":7,"publish_ns":5,"source":"test","publish_called_ns":4})";
    const std::vector<std::uint8_t> with = ros::encode_attachment(3, 9, g, tail);
    check(with.size() == 33 + tail.size() and std::equal(with.begin(), with.begin() + 33,
                                                           ros::encode_attachment(3, 9, g).begin()),
          "33 bytes, then the tail");
    const ros::Attachment back = ros::decode_attachment(with);
    check(back.seq == 3 and back.source_ns == 9 and back.gid == g and back.tail == tail, "the tail read back");
    check(ros::tail_is_ours(tail) and ros::tail_is_ours(R"({"xblick_command":1,"node":"z","deadline_ns":1})"),
          "our objects");
    for (const char* bad : {"", "x", "{\"v\":2}", "{\"v\":1} trailing", "[1]", "{\"v\":1", "\x01\x02"})
    {
        check(not ros::tail_is_ours(bad), std::string("not ours: ") + bad);
    }
    check(ros::decode_attachment(bytes).tail.empty(), "a stock sample: no tail");

    // tokens of ours (rules 4.2 and 4.8): a buffered publisher names its PC, every reader of a buffer type
    // backends:cpu:, escaping
    check(ros::escape_backend_field("a:b;c/d%e") == "a%3Ab%3Bc%2Fd%25e", "escape_backend_field");
    check(ros::unescape_backend_field("a%3Ab%3Bc%2Fd%25e") == "a:b;c/d%e", "unescape_backend_field");
    check(ros::publisher_backends("0123-ab:c/d") == "backends:cpu:;xblick:0123-ab%3Ac%2Fd", "publisher_backends");
    {
        ros::Options options;
        options.domain = 77;
        ros::Ros part("1b98790c445491809533e78cc3304fd5", options);
        const ros::NodeName node{"cam", "/t", "0"};
        const ros::Entity pub(part, node, ros::kPublisher, "/t/c/image_raw", "sensor_msgs/msg/Image", ros::kStreamQos,
                              "3");
        check(pub.token.backends == ros::publisher_backends(xblick::host_id()) and
                  ros::xblick_pc_of(pub.token) == xblick::host_id(),
              "a buffered publisher's token names this PC");
        const ros::Token read = ros::Token::parse(pub.token_key);
        check(read.key() == pub.token_key and read.backends_map().at("xblick") == xblick::host_id(),
              "its token read back");
        const ros::Entity sub(part, node, ros::kSubscription, "/t/c/image_raw", "sensor_msgs/msg/Image",
                              ros::kStreamQos, "4");
        check(sub.token.backends == ros::kCpuBackends, "a reader of a buffer type: backends:cpu:");
        const ros::Entity info(part, node, ros::kPublisher, "/t/c/camera_info", "sensor_msgs/msg/CameraInfo",
                               ros::kStreamQos, "5");
        check(not info.token.backends, "no 14th part for another type");
        const ros::Entity rays(part, node, ros::kPublisher, "/t/c/cloud/rays", "xblick_msgs/msg/Rays", ros::kRaysQos,
                               "6");
        check(not rays.token.backends and rays.token.qos->key() == ":1:,1:,:,:,,",
              "the rays: transient local, no 14th part");
    }

    // names (rule 14.4), own keys (section 11), commands (rule 12.8)
    check(xblick::topics::ros_topic("track", 16282, "mask") == "/track/t_3f9a/mask", "ros_topic's example");
    check(xblick::topics::ros_part(std::string("rc-visard")) == "rc_visard" and
              xblick::topics::ros_part(std::string("3d")) == "t_3d" and xblick::topics::ros_part(std::string("")) == "t_" and
              xblick::topics::ros_part(std::uint64_t{0}) == "t_0",
          "ros_part");
    refused([] { xblick::topics::ros_topic(std::string(250, 'a')); }, "a topic longer than 247 characters");
    check(ros::own_key(3, "sessions/z/program") == "xblick/3/sessions/z/program", "own_key");
    check(ros::own_key(3, "/test/camera/info/") == "xblick/3/test/camera/info", "own_key strips '/' as Python");
    check(ros::refuses_without_tail("/robot/controller/arms/command") and
              not ros::refuses_without_tail("/robot/joint_states"),
          "a command without our object is refused");

    // QoS
    check(ros::Qos{.depth = 7}.key() == "::,7:,:,:,,", "QoS depth 7");
    check(ros::kTfStaticQos.key() == ":1:,1:,:,:,,", "QoS of /tf_static");
    check(ros::kParametersQos.key() == "::,1000:,:,:,,", "QoS of parameters");
    check(ros::Qos{}.key() == "::,:,:,:,,", "the default QoS");
    check(ros::Qos::parse(":1:,1000:,:10,0:,,").key() == ":1:,1000:,:10,0:,,", "QoS of /rosout read back");
    refused([] { ros::Qos::parse(":7:,:,:,,"); }, "a QoS without the history's comma");

    // domain
    ::unsetenv(ros::kDomainEnv);
    check(ros::domain_from(std::nullopt) == 0, "domain default");
    ::setenv(ros::kDomainEnv, "42", 1);
    check(ros::domain_from(std::nullopt) == 42, "domain of ROS_DOMAIN_ID");
    check(ros::domain_from(7) == 7, "domain of the option");
    refused([] { ros::domain_from(-1); }, "domain -1");
    ::setenv(ros::kDomainEnv, "abc", 1);
    refused([] { ros::domain_from(std::nullopt); }, "ROS_DOMAIN_ID=abc");
    ::unsetenv(ros::kDomainEnv);

    // the option family's rules (Python's session.ros_options_from_args); XBLICK_ROS of 0.5 refused
    ::unsetenv("XBLICK_ROS");
    const std::nullopt_t none = std::nullopt;
    const auto o = ros::options_from(none, none, false, none, false, "xblick-cpp-camera");
    check(o.domain == 0 and o.node == "xblick_cpp_camera" and o.ns == "/" and o.follow_parameters and
              not o.params_writable and not o.strict_hash,
          "the default: the program's name, renamed after its parameters");
    const auto c = ros::options_from(none, none, false, "/sim/clock", true, "xblick-yolox", "test/cam-2");
    check(c.ns == "/test/cam_2" and c.node == "xblick_yolox" and c.clock == "sim/clock" and c.strict_hash,
          "the camera's namespace, written as ROS takes it; the clock; strict");
    const auto n = ros::options_from(none, "/lab/eye", false, none, false, "p");
    check(n.ns == "/lab" and n.node == "eye" and not n.follow_parameters, "--ros-node /lab/eye");
    refused([] { ros::options_from(std::nullopt, "bad-name", false, std::nullopt, false, "p"); }, "a node name with -");
    ::setenv("XBLICK_ROS", "0", 1);
    refused([] { ros::default_options("p"); }, "XBLICK_ROS is removed");
    ::unsetenv("XBLICK_ROS");
    check(ros::namespace_of("test/cam-1") == "/test/cam_1" and ros::namespace_of("") == "/", "namespace_of");
    check(ros::node_of("test/cam-1/probe") == std::make_pair(std::string("/test/cam_1"), std::string("probe")) and
              ros::node_of("/probe") == std::make_pair(std::string("/"), std::string("probe")),
          "node_of");

    // hashes: ROS's, the controller's command, the controller manager's services and xblick_msgs' (the spec's
    // section 8; tests/test_cpp_hashes.py compares every value with Python's table)
    check(ros::type_hashes().size() == 38, "38 type hashes");
    check(ros::hash_of("controller_manager_msgs/srv/SwitchController") ==
              "RIHS01_d4ad10aa5da7808bc522d55d4123d8ef79de73d049d165639d7663ac37cc9895",
          "hash of SwitchController");
    check(ros::hash_of("xblick_msgs/msg/Rays") ==
              "RIHS01_fb27c0a96089442b3cf85289402b194a7a3bd300800eca6ba0be0c8dcf904ddb",
          "the hash of xblick_msgs/msg/Rays");
    refused([] { ros::hash_of("xblick_msgs/msg/Nothing"); }, "a type without a hash");
    live();
    graph_history();
    command_on_our_key();
    command_service_refuses_plain_requests();
    checked_command_on_our_key();
    an_error_beside_a_success();
    topic_commands();
    command_reader();
    command_reader_payload_and_lifetime();
    an_error_beside_an_open_query();
    commands_of_two_threads();
    refusals_in_a_status_without_a_clock();
    command_publishers_and_ready();
    command_binding_and_hold();
    hold_refuses_a_publisher_whose_token_went();

    std::printf(failures ? "%d failure(s)\n" : "ros: ok\n", failures);
    return failures ? 1 : 0;
}
