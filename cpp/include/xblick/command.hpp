// A command's node and deadline (protocol.hpp, kCommandField): the attachment parser and the receiver's two checks,
// without Zenoh, so that Python (xblick._core) and the tests run the same rules. camera.hpp's CommandQuery and
// target_of use them. Python's session module implements the same rules; tests/test_queries.py runs one table of
// inputs through both.
//
// Rules of an attachment (version 1):
// - It is a command's attachment when its bytes contain "xblick_command" (with the quotes). Any other attachment is
//   another program's and is ignored (kind none).
// - A command's attachment is a JSON object in UTF-8, nested at most kCommandMaxDepth deep, with nothing but JSON
//   whitespace after it, whose top level has the field xblick_command. Anything else is invalid.
// - Known fields have fixed types: xblick_command, deadline_ns and clock_ns integers (no fraction, no exponent, within
//   int64; true is no integer), node and zid strings, checked a list of strings. A known field of another type counts
//   as missing. Unknown fields of any JSON type are ignored, so that version 1 can grow.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace xblick
{
    struct CommandAttachment
    {
        enum class Kind
        {
            none,     // no command's attachment: another program's, or none at all
            invalid,  // names xblick_command, but breaks the rules above (problem says how)
            ours,     // a JSON object with xblick_command at its top level
        };
        Kind kind = Kind::none;
        std::string problem;
        std::optional<std::int64_t> version, deadline_ns, clock_ns, count;  // count: a topic command's (spec 9.10)
        std::optional<std::int64_t> frame_version;  // "v": a sample's object's (rule 5.2.2)
        std::optional<std::string> node, zid;
        std::optional<std::string> start;  // a topic command's: the sender's start (spec 9.10.1)
        std::optional<std::vector<std::string>> checked;
    };

    // The attachment's bytes as the rules above read them. Never throws.
    CommandAttachment parse_command_attachment(std::string_view bytes);
    // The same rules; `marked` false (a command topic's sample, spec 9.10): the bytes are read also without
    // "xblick_command" in them, and an object without the field at its top level is kind none with its fields.
    CommandAttachment parse_command_object(std::string_view bytes, bool marked);

    // A refusal before a command's effect: schema (protocol.hpp kExpired, kNotTarget, kInvalidCommand) and why.
    struct CommandRefusal
    {
        std::string schema;
        std::string reason;
    };

    // The first check, on receipt, before anything else: an attachment it cannot read (invalid, version other than 1,
    // node or deadline_ns missing, a negative deadline) or a command meant for another node than `zid`. Empty: go on
    // (also for an attachment of kind none: nothing to check).
    std::optional<CommandRefusal> refuse_on_receipt(const CommandAttachment& a, const std::string& zid);

    // The second check, just before the effect, on this PC's command clock `now_ns`: the deadline reached, or one more
    // than kCommandMaxAheadNs ahead (no sender's). Empty: go on. Call it only after refuse_on_receipt gave none.
    std::optional<CommandRefusal> refuse_at_effect(const CommandAttachment& a, std::int64_t now_ns);

    // ------------------------------------------------------------------------ a command on a topic (spec 9.10)
    // A sample of a command topic carries one object after ROS's 33 bytes that is both a sample's object (rule 5.2.2:
    // v 1) and a command object: xblick_command 1, node (the reader's session it is meant for), deadline_ns (on that
    // reader's command clock), count (per publisher entity and start, from 1, one more per command), start
    // (kTopicStartDigits lowercase hex digits, 64 bits the sender drew at random when it started) and zid (the sending
    // session). A refusal's `schema` is then its case, one of these (Python's session module has the same names).
    inline constexpr std::string_view kTopicPlain = "plain";                // no object of ours after the 33 bytes
    inline constexpr std::string_view kTopicNoCommand = "no_command";       // an object without xblick_command
    inline constexpr std::string_view kTopicMalformed = "malformed";        // a command object that breaks a rule
    inline constexpr std::string_view kTopicNotTarget = "not_target";       // meant for another reader's session
    inline constexpr std::string_view kTopicUnknownPublisher = "unknown_publisher";  // no token names its gid
    inline constexpr std::string_view kTopicExpired = "expired";            // the deadline has passed
    inline constexpr std::string_view kTopicAhead = "ahead";                // the deadline lies too far ahead
    inline constexpr std::string_view kTopicCount = "count";                // the count does not advance
    inline constexpr std::string_view kTopicOtherHash = "hash";             // a publisher of another type hash
    inline constexpr std::string_view kTopicStopped = "stopped";            // the reader takes no more commands
    inline constexpr std::string_view kTopicBusy = "busy";  // the reader holds another publisher (one at a time)
    // A reader's hold of a publisher ends when no command of it was taken for this long (spec 9.10.4 rule 3): the
    // freshness of a reader's clock at a sender (2 s) plus the longest lead (kTopicCommandMaxAheadNs).
    inline constexpr std::int64_t kCommandHoldNs = 3000000000LL;
    // ros::CommandReader's own cases (Python's controller.CommandSubscriber has the same, spec 9.10.4 and 9.10.5)
    inline constexpr std::string_view kTopicPayload = "payload";  // the payload does not decode as a command
    inline constexpr std::string_view kTopicAge = "age";          // a wall-clock stamp more than max_age off
    inline constexpr std::string_view kTopicStale = "stale";      // a stamp not newer than its publisher's last taken
    inline constexpr std::string_view kTopicLate = "late";        // the deadline, right before the effect
    inline constexpr std::string_view kTopicOverrun = "overrun";  // the oldest waiting command, dropped: queue full
    inline constexpr std::string_view kTopicClosed = "closed";    // still waiting when the reader was destroyed
    // A count at most this much above the last one taken of its chain (publisher gid, start): no sender drops that many
    // within a deadline's window, so one forged count cannot block a sender for good.
    inline constexpr std::int64_t kTopicMaxCountStep = std::int64_t{1} << 20;
    inline constexpr std::size_t kTopicStartDigits = 16;  // a sender's start: this many lowercase hex digits
    // A topic command's deadline at most this far ahead of the reader's clock (a reader's default).
    inline constexpr std::int64_t kTopicCommandMaxAheadNs = 1000000000LL;

    // The checks of a command topic's sample that its object alone decides, for the reader of session `zid`: plain,
    // no_command, malformed, not_target, in this order. `out`: the parsed object. Empty: go on (the reader then checks
    // the publisher, topic_command_late and the count). Never throws.
    std::optional<CommandRefusal> check_topic_command(std::string_view tail, const std::string& zid,
                                                      CommandAttachment& out);
    // Expired (now_ns at or past the deadline) or ahead (more than max_ahead_ns before it), on this PC's command clock
    // now_ns; empty: go on. Checked on receipt and again right before the effect.
    std::optional<CommandRefusal> topic_command_late(std::int64_t deadline_ns, std::int64_t now_ns,
                                                     std::int64_t max_ahead_ns = kTopicCommandMaxAheadNs);
}  // namespace xblick
