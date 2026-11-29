// StaticTransformPublisher on ROS's /tf_static answers zenoh-ext's AdvancedSubscriber (<key>/@adv/** with _max and _anyke),
// as a late transient-local ROS subscriber asks: once, on the key itself. A query without _anyke gets no reply, and
// StaticTransformSubscriber, started after the publication, gets the transforms.
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "xblick/camera.hpp"

namespace
{
    int failures = 0;

    void expect(bool condition, const char* what)
    {
        if (not condition)
        {
            std::fprintf(stderr, "FAILED: %s\n", what);
            ++failures;
        }
    }

    // The keys of the ok replies to `key` with `parameters` (xblick::replies takes no parameters), every reply (no
    // consolidation), the payload and encoding of the last one in `payload` and `encoding`. Fails the test when Zenoh
    // does not finalize the query within twice its timeout.
    std::vector<std::string> answered(const zenoh::Session& session, const std::string& key,
                                      const std::string& parameters = "", std::vector<std::uint8_t>* payload = nullptr,
                                      std::string* encoding = nullptr)
    {
        struct State
        {
            std::mutex mutex;
            std::condition_variable cv;
            std::vector<std::string> keys;
            std::vector<std::uint8_t> payload;
            std::string encoding;
            bool done = false;
        };
        auto state = std::make_shared<State>();  // the callbacks may come after the wait: they keep it
        zenoh::Session::GetOptions options;
        options.timeout_ms = 1000;
        options.consolidation = zenoh::QueryConsolidation(Z_CONSOLIDATION_MODE_NONE);
        session.get(
            zenoh::KeyExpr(key), parameters,
            [state](zenoh::Reply& reply) {
                if (reply.is_ok())
                {
                    std::lock_guard lock(state->mutex);
                    state->keys.emplace_back(reply.get_ok().get_keyexpr().as_string_view());
                    state->payload = reply.get_ok().get_payload().as_vector();
                    state->encoding = reply.get_ok().get_encoding().as_string();
                }
            },
            [state] {
                std::lock_guard lock(state->mutex);
                state->done = true;
                state->cv.notify_all();
            },
            std::move(options));
        std::unique_lock lock(state->mutex);
        expect(state->cv.wait_for(lock, std::chrono::seconds(2), [&] { return state->done; }), "query finalized");
        if (payload)
        {
            *payload = state->payload;
        }
        if (encoding)
        {
            *encoding = state->encoding;
        }
        return state->keys;
    }
}

int main()
{
    using namespace xblick;
    zenoh::Session session = open_session({.local_router = false});
    TFMessage transforms;
    TransformStamped t;
    t.header.frame_id = "depth";
    t.child_frame_id = "rgb";
    t.transform.translation.x = -0.032;
    t.transform.rotation.w = 1.0;
    transforms.transforms.push_back(t);
    {
        StaticTransformPublisher publisher(session, "t/cam", transforms);
        const std::string key = publisher.key();
        expect(key == ros::data_key(ros::of(session)->domain(), "/tf_static", "tf2_msgs/msg/TFMessage",
                                    ros::hash_of("tf2_msgs/msg/TFMessage")),
               "the key: ROS's /tf_static");
        std::vector<std::uint8_t> payload;
        std::string encoding;
        const auto bridge = answered(session, key + "/@adv/**", "_max=100;_anyke", &payload, &encoding);
        expect(bridge == std::vector<std::string>{key}, "zenoh-ext's form: one reply, on the key itself");
        expect(payload == transforms.serialize(), "zenoh-ext's form: the transforms");
        expect(encoding == "zenoh/bytes", "zenoh-ext's form: Zenoh's default encoding (rule 3.7)");
        expect(answered(session, key + "/@adv/**", "_max=100").empty(), "without _anyke: no reply");
        expect(answered(session, key).empty(), "the key itself: no queryable (0.6)");
        StaticTransformSubscriber reader(session, "t/cam");
        const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (reader.received() == 0 and std::chrono::steady_clock::now() < end)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        const auto got = reader.latest();
        expect(got and got->transforms.size() == 1 and got->transforms[0].child_frame_id == "rgb",
               "a late reader gets the transforms from the cache");
    }
    expect(answered(session, ros::data_key(ros::of(session)->domain(), "/tf_static", "tf2_msgs/msg/TFMessage",
                                           ros::hash_of("tf2_msgs/msg/TFMessage")) +
                                 "/@adv/**",
                    "_max=100;_anyke")
               .empty(),
           "closed: no reply");
    if (failures == 0)
    {
        std::printf("tf_static: all passed\n");
    }
    return failures == 0 ? 0 : 1;
}
