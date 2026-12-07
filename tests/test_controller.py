"""A robot's controller over Durchblick (controller.py): its commands (one message each, addressed, with the command
object of spec 9.10, stale ones refused) and its records, typed state, hands, status and diagnostics from publisher
to subscriber, over real Zenoh sessions."""

import json
import logging
import socket
import threading
import time

import numpy as np
import pytest

from xblick import ros, topics
from xblick.controller import (ArmFields, Command, CommandPublisher, CommandSubscriber, ControllerPublisher,
                               ControllerSubscriber, command_message, command_of)
from xblick.msg import JointState, RobotState, TFMessage, WrenchStamped
from xblick.parameters import Parameters
from xblick.robot import RobotStateSubscriber
from xblick.session import command_clock_ns, open_session

ROOT = "base_link"


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def wait_until(condition, timeout=5.0):
    end = time.monotonic() + timeout
    while not condition():
        if time.monotonic() > end:
            raise TimeoutError
        time.sleep(0.01)


@pytest.fixture
def sessions():
    port = free_port()
    a = open_session(listen=[f"127.0.0.1:{port}"])
    b = open_session(connect=[f"127.0.0.1:{port}"])
    yield a, b
    b.close()
    a.close()


@pytest.fixture
def no_hold(monkeypatch):
    """The reader's hold of one publisher at a time (busy, C2 of the fourth review) off, for the tests of state kept
    per publisher, which take two publishers' commands interleaved; the hold has tests of its own."""
    import xblick.session
    monkeypatch.setattr(xblick.session, "COMMAND_HOLD_NS", -1)


class Clock:
    """The controller's status on ``session`` at 50 Hz, which carries its command reader's clock (spec 9.10.7)."""

    def __init__(self, session, robot="robot", controller="arms"):
        self.publisher = ControllerPublisher(session, robot, controller, ["time"], [], ROOT)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        while not self._stop.wait(0.02):
            self.publisher.status({"active": "true"})

    def close(self):
        self._stop.set()
        self._thread.join()
        self.publisher.close()


def ready(publisher: CommandPublisher):
    assert publisher.ready(5.0), publisher.status()
    return publisher


POSE = (np.array([0.4, 0.2, 1.0]), np.array([1.0, 0.0, 0.0, 0.0]))


def test_one_message_per_command_addressed_to_its_controller(sessions):
    a, b = sessions
    got: list[Command] = []
    other: list[Command] = []
    reader = CommandSubscriber(b, "robot", "arms", got.append)
    other_reader = CommandSubscriber(b, "robot", "arms_test", other.append)
    clock = Clock(b)
    commands = ready(CommandPublisher(a, "robot", "arms", ROOT))

    # pose and posture with one stamp: one command, both parts
    commands.send({"left_tcp": POSE}, {"left_shoulder_1": 0.1, "left_shoulder_2": -0.2}, stamp_ns=2_000)
    # a pose alone, joints alone, nothing (e.g. only a level change elsewhere): each one command as sent
    commands.send({"left_tcp": POSE}, stamp_ns=2_001)
    commands.send(joints={"left_shoulder_1": 0.3}, stamp_ns=2_002)
    commands.send(stamp_ns=2_003)
    wait_until(lambda: len(got) == 4)
    assert [c.stamp_ns for c in got] == [2_000, 2_001, 2_002, 2_003]
    assert got[0].frame == ROOT and set(got[0].poses) == {"left_tcp"}
    assert got[0].joints == {"left_shoulder_1": 0.1, "left_shoulder_2": -0.2}
    np.testing.assert_allclose(got[0].poses["left_tcp"][0], POSE[0])
    np.testing.assert_allclose(got[0].poses["left_tcp"][1], POSE[1])
    assert got[1].joints == {} and got[1].poses
    assert got[2].poses == {} and got[2].joints == {"left_shoulder_1": 0.3}
    assert got[3].poses == {} and got[3].joints == {}
    time.sleep(0.1)
    assert other == [] and reader.refused == 0  # another controller's commands do not reach this one
    assert commands.status()["sent"] == 4 and commands.unsent == 0
    reader.check()
    for r in (reader, other_reader):
        r.close()
    commands.close()
    clock.close()


def test_stale_and_frameless_commands_are_refused(sessions, no_hold):
    a, b = sessions
    got: list[Command] = []
    refusals: list[str] = []
    reader = CommandSubscriber(b, "robot", "arms", got.append, on_refused=refusals.append)
    clock = Clock(b)
    first = ready(CommandPublisher(a, "robot", "arms", ROOT))
    second = ready(CommandPublisher(a, "robot", "arms", ROOT))  # a second client of the same controller
    first.send({"left_tcp": POSE}, stamp_ns=5_000)
    wait_until(lambda: len(got) == 1)
    # the same publisher's command again, and an older one of it (sent past CommandPublisher's own check, each with a
    # fresh command object): stale by the payload's stamp, the check of 0.5 that stays
    for stamp in (5_000, 4_000):
        first._sender.put(bytes(command_message(Command(stamp, ROOT, {"left_tcp": POSE}, {})).serialize()))
    wait_until(lambda: len(refusals) == 2)
    assert all("not newer" in r for r in refusals) and reader.refused == 2 and len(got) == 1
    # the stamps count per publisher: a second client's own older stamp is taken, it does not block or get blocked
    second.send({"left_tcp": POSE}, stamp_ns=4_000)
    wait_until(lambda: len(got) == 2)
    assert got[1].stamp_ns == 4_000
    with pytest.raises(ValueError, match="not newer"):
        first.send(stamp_ns=5_000)  # the publisher refuses its own non-increasing stamps
    frameless = ready(CommandPublisher(a, "robot", "arms", ""))
    frameless.send({"left_tcp": POSE}, stamp_ns=6_000)
    wait_until(lambda: len(refusals) == 3)
    assert "frame" in refusals[2] and len(got) == 2
    first.send(joints={"left_shoulder_1": 0.2}, stamp_ns=7_000)  # refusals do not block what follows
    wait_until(lambda: len(got) == 3)

    # a wall-clock stamp too old (a backlog) or from the future (the clocks disagree): refused
    wall = ready(CommandPublisher(a, "robot", "arms", ROOT))
    wall.send(joints={"left_shoulder_1": 0.2}, stamp_ns=time.time_ns() - 2_000_000_000)
    wait_until(lambda: len(refusals) == 4)
    assert "from now" in refusals[3] and len(got) == 3
    wall.send(joints={"left_shoulder_1": 0.2}, stamp_ns=time.time_ns() + 60_000_000_000)
    wait_until(lambda: len(refusals) == 5)
    assert "from now" in refusals[4] and len(got) == 3
    wall.close()
    # a joint or a frame twice: refused (as the bridge does), not the last one taken
    message = command_message(Command(8_000, ROOT, {"left_tcp": POSE}, {"left_shoulder_1": 0.1}))
    message.joint_state.name.append("left_shoulder_1")
    message.joint_state.position = np.array([0.1, 0.2])
    with pytest.raises(ValueError, match="twice"):
        command_of(message)
    reader.check()
    reader.close()
    for p in (first, second, frameless):
        p.close()
    clock.close()


def put_command(session, robot, controller, payload: bytes, type_hash: str, gid: bytes = bytes(16),
                tail: dict | bytes | None = None):
    """A command sample put by hand on the controller's topic, with ROS's 33 bytes and ``tail`` (our object)."""
    key = ros.data_key(session.ros.domain, topics.controller_command(robot, controller), RobotState.TYPE, type_hash)
    ros._raw(session).put(key, payload, attachment=ros.encode_attachment(1, time.time_ns(), gid,
                                                                         {"v": 1} if tail is None else tail))


def a_payload(stamp_ns=None) -> bytes:
    stamp_ns = time.time_ns() if stamp_ns is None else stamp_ns
    return bytes(command_message(Command(stamp_ns, ROOT, {}, {"j": 0.1})).serialize())


def command_tail(node: str, sender: str, n: int, /, ahead_s: float = 0.2, **changes) -> dict:
    """A command topic's object (spec 9.10.1) for the reader ``node`` from the session ``sender`` with count ``n``,
    ``changes`` merged in (None removes a field)."""
    tail = {"v": 1, "seq": n, "publish_ns": time.time_ns(), "source": "", "xblick_command": 1, "node": node,
            "deadline_ns": command_clock_ns() + round(ahead_s * 1e9), "count": n, "start": START, "zid": sender}
    tail.update(changes)
    return {k: v for k, v in tail.items() if v is not None}


START = "0123456789abcdef"  # a sender's start (spec 9.10.1) of the objects made by hand


def robot_state_hash():
    return ros.hash_of(RobotState.TYPE)


@pytest.mark.parametrize("tail", [b"", b'{"x":1}', b'{"v":true}'], ids=["ros only", "another object", "v true"])
def test_a_command_without_our_object_is_refused(sessions, tail):
    """A command sample with ROS's 33 bytes only (a stock node, ros2 topic pub), or with a rest that is no object of
    ours, is refused (spec 9.9.3): on_refused and refused, nothing taken."""
    a, b = sessions
    got, refusals = [], []
    reader = CommandSubscriber(b, "robot", "arms", got.append, on_refused=refusals.append)
    time.sleep(0.3)
    put_command(a, "robot", "arms", a_payload(), robot_state_hash(), tail=tail)
    wait_until(lambda: refusals)
    assert "without xblick's part of the attachment" in refusals[0] and got == [] and reader.refused == 1
    reader.close()


# each case of spec 9.10.4 that the object alone decides (an announced publisher's gid and session, where the case
# needs them); "minimal" is the review's probe {"v":1}, which 0.6 before this rule took
OBJECT_CASES = {
    "minimal": (lambda me, a: {"v": 1}, "no_command"),
    "command field only": (lambda me, a: {"v": 1, "xblick_command": 1}, "malformed"),
    "no zid": (lambda me, a: command_tail(me, a, 1, zid=None), "malformed"),
    "no count": (lambda me, a: command_tail(me, a, 1, count=None), "malformed"),
    "count 0": (lambda me, a: command_tail(me, a, 0), "malformed"),
    "count true": (lambda me, a: command_tail(me, a, 1, count=True), "malformed"),
    "deadline 1.0": (lambda me, a: command_tail(me, a, 1, deadline_ns=1.0), "malformed"),
    "version 2": (lambda me, a: command_tail(me, a, 1, xblick_command=2), "malformed"),
    "no start": (lambda me, a: command_tail(me, a, 1, start=None), "malformed"),
    "start of 15 digits": (lambda me, a: command_tail(me, a, 1, start="0123456789abcde"), "malformed"),
    "start in capitals": (lambda me, a: command_tail(me, a, 1, start="0123456789ABCDEF"), "malformed"),
    "start a number": (lambda me, a: command_tail(me, a, 1, start=12345), "malformed"),
    "nested 17 deep": (lambda me, a: json.dumps(command_tail(me, a, 1)).encode()[:-1] + b',"x":' + b"[" * 16
                       + b"]" * 16 + b"}", "malformed"),
    "another reader": (lambda me, a: command_tail("0123abcd", a, 1), "not_target"),
    "another session": (lambda me, a: command_tail(me, "0123abcd", 1), "unknown_publisher"),
    "deadline passed": (lambda me, a: command_tail(me, a, 1, ahead_s=-0.01), "expired"),
    "deadline 5 s ahead": (lambda me, a: command_tail(me, a, 1, ahead_s=5.0), "ahead"),
}


@pytest.mark.parametrize("case", list(OBJECT_CASES))
def test_a_command_object_that_breaks_a_rule_is_refused(sessions, case):
    """Spec 9.10.4: each sample whose command object breaks a rule is refused with its case, one line per publisher
    and case, counted (refused, on_refused); nothing reaches the callback. The publisher is announced (a ROS
    publisher of the topic in session a), so that only the object decides."""
    a, b = sessions
    got, refusals = [], []
    reader = CommandSubscriber(b, "robot", "arms", got.append, on_refused=refusals.append)
    announced = ros.of(a).node.publisher(topics.controller_command("robot", "arms"), RobotState.TYPE)
    time.sleep(0.3)
    tail, expected = OBJECT_CASES[case]
    for _ in range(2):
        put_command(a, "robot", "arms", a_payload(), robot_state_hash(), gid=announced.gid,
                    tail=tail(ros.of(b).zid, ros.of(a).zid))
    wait_until(lambda: len(refusals) == 2)
    time.sleep(0.1)
    assert all(f"({expected}, publisher {announced.gid.hex()[:8]})" in r for r in refusals), refusals
    assert got == [] and reader.refused == 2
    announced.close()
    reader.close()


def test_a_forged_object_from_another_gid_is_refused_and_the_real_sender_goes_on(sessions, caplog):
    """A raw Zenoh put with the right hash and an object that would pass (this reader's node, a deadline ahead, count
    1, the real sender's session) from a gid that no publisher token names: refused (unknown_publisher), with one line
    per gid. A forged count far ahead from that gid does not block the real sender, whose counts are its own. The
    object authenticates nobody: a put that copies the real sender's gid is taken (spec 9.10.9)."""
    a, b = sessions
    got, refusals = [], []
    reader = CommandSubscriber(b, "robot", "arms", got.append, on_refused=refusals.append)
    clock = Clock(b)
    commands = ready(CommandPublisher(a, "robot", "arms", ROOT))
    forged = bytes(range(16))
    with caplog.at_level(logging.ERROR, logger="xblick"):
        for count in (1, 10**15):
            put_command(a, "robot", "arms", a_payload(), robot_state_hash(), gid=forged,
                        tail=command_tail(ros.of(b).zid, ros.of(a).zid, count))
        wait_until(lambda: len(refusals) == 2)
    assert all("(unknown_publisher, publisher 00010203)" in r for r in refusals) and got == []
    assert sum("unknown_publisher" in r.getMessage() for r in caplog.records) == 1  # one line per gid and case
    commands.send(joints={"j": 0.1})
    wait_until(lambda: len(got) == 1)
    assert reader.refused == 2
    reader.check()
    commands.close()
    clock.close()
    reader.close()


def test_two_publishers_on_one_command_topic_count_each_on_their_own(sessions, no_hold):
    """Two clients of one controller: each publisher's count is its own (spec 9.10.4). Both are taken interleaved; a
    repeated count of the first (a copy of its last object) is refused and does not touch the second."""
    a, b = sessions
    got, refusals = [], []
    reader = CommandSubscriber(b, "robot", "arms", got.append, on_refused=refusals.append)
    clock = Clock(b)
    first = ready(CommandPublisher(a, "robot", "arms", ROOT))
    second = ready(CommandPublisher(a, "robot", "arms", ROOT))
    for k in range(3):
        first.send(joints={"j": 0.1 * k})
        second.send(joints={"j": -0.1 * k})
    wait_until(lambda: len(got) == 6)
    assert first._sender.count == 3 and second._sender.count == 3
    # first's count 3 again (its publisher's gid and session): refused, second goes on
    put_command(a, "robot", "arms", a_payload(), robot_state_hash(), gid=first._publisher.gid,
                tail=command_tail(ros.of(b).zid, ros.of(a).zid, 3, start=first._sender.start))
    wait_until(lambda: refusals)
    assert f"(count, publisher {first._publisher.gid.hex()[:8]})" in refusals[0] and "does not advance" in refusals[0]
    second.send(joints={"j": 0.5})
    first.send(joints={"j": 0.5})
    wait_until(lambda: len(got) == 8)
    assert reader.refused == 1
    reader.check()
    for p in (first, second, reader, clock):
        p.close()


def test_a_sender_whose_clock_is_stale_sends_nothing_and_says_so(sessions, caplog):
    """Spec 9.10.7: a sender follows the reader's clock in the controller's status; once no status came for
    ros.CLOCK_FRESH_S, it sends nothing (unsent, one warning line), and with the status back it sends again."""
    a, b = sessions
    got = []
    reader = CommandSubscriber(b, "robot", "arms", got.append)
    clock = Clock(b)
    commands = ready(CommandPublisher(a, "robot", "arms", ROOT))
    commands.send(joints={"j": 0.0})
    wait_until(lambda: len(got) == 1)
    clock.close()
    time.sleep(ros.CLOCK_FRESH_S + 0.3)
    with caplog.at_level(logging.WARNING, logger="xblick"):
        commands.send(joints={"j": 0.1})
        commands.send(joints={"j": 0.2})
    time.sleep(0.3)
    # the sender is bound to that reader (C1 of the fourth review): the reason names its session
    assert len(got) == 1 and commands.unsent == 2
    assert "no clock of the reader of session" in commands.status()["last_unsent"]
    lines = [r.getMessage() for r in caplog.records if "not sent" in r.getMessage()]
    # at most one line per UNSENT_LINE_S
    assert len(lines) == 1 and "no clock of the reader of session" in lines[0], lines
    clock = Clock(b)
    ready(commands).send(joints={"j": 0.3})
    wait_until(lambda: len(got) == 2)
    for p in (commands, reader, clock):
        p.close()


def test_a_sender_without_a_reader_warns_and_counts(sessions, caplog):
    """Spec 9.10.8: no matched reader: send() returns, puts nothing, counts it (unsent) and says it in one warning
    line at most every ros.UNSENT_LINE_S."""
    a, _ = sessions
    commands = CommandPublisher(a, "robot", "arms", ROOT)
    with caplog.at_level(logging.WARNING, logger="xblick"):
        for k in range(3):
            commands.send(joints={"j": 0.1 * k})
    assert not commands.matched and commands.unsent == 3 and commands.status()["sent"] == 0
    lines = [r.getMessage() for r in caplog.records if "not sent" in r.getMessage()]
    assert len(lines) == 1 and "no reader of the command topic is matched" in lines[0], lines
    commands.close()


def test_two_readers_are_named_and_a_command_goes_to_one(caplog):
    """Spec 9.10.8: two readers announce a subscription (a simulation and a robot on one domain): one warning line
    names both nodes. Both statuses give a clock, so without a node nothing is sent; with node, only that reader
    takes the command and the other refuses it (not_target)."""
    port = free_port()
    a = open_session(listen=[f"127.0.0.1:{port}"])
    b, c = (open_session(connect=[f"127.0.0.1:{port}"]) for _ in range(2))
    got_b, got_c, refused_c = [], [], []
    reader_b = CommandSubscriber(b, "robot", "arms", got_b.append)
    reader_c = CommandSubscriber(c, "robot", "arms", got_c.append, on_refused=refused_c.append)
    clocks = [Clock(b), Clock(c)]
    with caplog.at_level(logging.WARNING, logger="xblick"):
        commands = CommandPublisher(a, "robot", "arms", ROOT)
        wait_until(lambda: len(commands.status()["readers"]) == 2)
        time.sleep(0.3)
        commands.send(joints={"j": 0.0})
    lines = [r.getMessage() for r in caplog.records if "readers announce a subscription" in r.getMessage()]
    assert len(lines) == 1 and all(n in lines[0] for n in commands.status()["readers"]), lines
    assert commands.unsent == 1 and "2 readers' clocks" in commands.status()["last_unsent"]
    commands.close()
    to_b = ready(CommandPublisher(a, "robot", "arms", ROOT, node=ros.of(b).zid))
    to_b.send(joints={"j": 0.1})
    wait_until(lambda: got_b and refused_c)
    assert got_c == [] and "(not_target" in refused_c[0]
    for p in (to_b, reader_b, reader_c, *clocks):
        p.close()
    for s in (c, b, a):
        s.close()


def test_a_command_publisher_of_another_type_hash_is_refused_and_the_others_taken(sessions):
    """A publisher of another type hash on the command topic: its commands are refused (on_refused, refused, one
    line), and the reader goes on with the commands of the right publisher (spec 12.8). It stopped before, without
    a word to the controller."""
    a, b = sessions
    got, refusals = [], []
    reader = CommandSubscriber(b, "robot", "arms", got.append, on_refused=refusals.append)
    clock = Clock(b)
    time.sleep(0.3)
    for _ in range(2):
        put_command(a, "robot", "arms", b"\x00\x01\x00\x00", "RIHS01_" + "0" * 64, gid=bytes(range(16)))
    wait_until(lambda: len(refusals) == 2)
    assert all("another type" in r and "publisher 00010203" in r for r in refusals), refusals
    commands = ready(CommandPublisher(a, "robot", "arms", ROOT))
    commands.send(joints={"left_shoulder_1": 0.1})
    wait_until(lambda: len(got) == 1)
    assert reader.refused == 2 and len(refusals) == 2
    reader.check()
    commands.close()
    clock.close()
    reader.close()


def test_a_command_stamp_ahead_from_another_publisher_does_not_block(sessions, no_hold):
    """The last stamp is kept per publisher (gid): a command stamped ahead of time by another publisher does not
    make the real client's commands stale."""
    a, b = sessions
    got, refusals = [], []
    reader = CommandSubscriber(b, "robot", "arms", got.append, on_refused=refusals.append)
    clock = Clock(b)
    other = ready(CommandPublisher(a, "robot", "arms", ROOT))
    other.send(joints={"j": 0.0}, stamp_ns=time.time_ns() + 200_000_000)
    wait_until(lambda: len(got) == 1)
    commands = ready(CommandPublisher(a, "robot", "arms", ROOT))
    commands.send(joints={"j": 0.1})
    wait_until(lambda: len(got) == 2)
    assert refusals == []
    reader.check()
    for p in (other, commands, clock, reader):
        p.close()


def test_a_command_that_waited_behind_a_slow_callback_is_refused_as_too_old(sessions):
    """The deadline and the age are checked again right before the callback: a backlog behind a slow callback does
    not run late (spec 9.10.5)."""
    a, b = sessions
    got, refusals = [], []

    def slow(command):
        got.append(command)
        time.sleep(0.4)

    reader = CommandSubscriber(b, "robot", "arms", slow, on_refused=refusals.append, max_age=0.2)
    clock = Clock(b)
    commands = ready(CommandPublisher(a, "robot", "arms", ROOT))
    for k in range(3):
        commands.send(joints={"j": 0.1 * k})
    wait_until(lambda: len(got) + len(refusals) == 3)
    assert len(got) == 1 and len(refusals) == 2, refusals
    assert all("(expired) right before its effect" in r for r in refusals), refusals
    reader.check()
    for p in (commands, clock, reader):
        p.close()


def fields_and_arms():
    joints = ["A1", "A2"]
    fields = ["record", "cycle", "time"]
    for group in ("q", "dq", "torque"):
        fields += [f"left/{group}/{j}" for j in joints]
    for pose in ("measured_pose", "reference_pose", "target_pose"):
        fields += [f"left/{pose}/{c}" for c in ("x", "y", "z", "qw", "qx", "qy", "qz")]
    fields += [f"left/commanded_wrench/{c}" for c in ("fx", "fy", "fz", "tx", "ty", "tz")]
    return fields, [ArmFields("left", "left_tcp", joints)]


def test_records_typed_state_hands_and_diagnostics(sessions):
    a, b = sessions
    fields, arms = fields_and_arms()
    parameters = Parameters(a, "arms", "robot/controller")  # the controller's node: record_fields
    parameters.declare("record_fields", fields, read_only=True)
    state = ControllerPublisher(a, "robot", "arms", fields, arms, ROOT)

    batches, hands, statuses, fast = [], [], [], []
    joints, tf, wrench = [], [], []
    key = topics.controller("robot", "arms")
    readers = [RobotStateSubscriber(b, topics.joint_states(key), JointState, joints.append),
               RobotStateSubscriber(b, topics.controller("robot", "arms", topics.TF), TFMessage, tf.append),  # its own
               RobotStateSubscriber(b, topics.wrench(key, "left"), WrenchStamped, wrench.append)]
    client = ControllerSubscriber(b, "robot", "arms", lambda r, f: batches.append(r.copy()),
                                  on_hands=lambda n, p: hands.append((n, p)), on_diagnostics=statuses.append,
                                  on_status=fast.append)
    assert client.fields == fields
    time.sleep(0.3)

    records = np.zeros((3, len(fields)))
    for k in range(3):
        records[k, fields.index("record")] = k
        records[k, fields.index("time")] = 10.0 + 0.001 * k
        records[k, fields.index("left/q/A2")] = 0.5 + k
        records[k, fields.index("left/measured_pose/x")] = 0.4
        records[k, fields.index("left/measured_pose/qw")] = 1.0
        records[k, fields.index("left/reference_pose/qw")] = 1.0
        records[k, fields.index("left/target_pose/qw")] = 1.0
        records[k, fields.index("left/commanded_wrench/fz")] = 2.5
    state.records(records)
    state.hands({"LeftHandFingers": 0.25, "LeftHandThumb": float("nan")})
    state.diagnostics(state._diagnostics.OK, "active, normal", {"plant": "test"})
    state.status({"active": "true", "commands_rejected": 2})

    wait_until(lambda: batches and len(joints) == 3 and len(tf) == 3 and len(wrench) == 3 and hands and statuses
               and fast)
    values = {v.key: v.value for v in fast[0].values}
    assert values == {"active": "true", "commands_rejected": "2"}  # no command reader in a's session: no clock
    reader = CommandSubscriber(a, "robot", "arms", lambda command: None)
    state.status({"active": "true"})
    wait_until(lambda: len(fast) >= 2)
    values = {v.key: v.value for v in fast[1].values}
    # the command reader's clock rides along (spec 9.10.7): this session's zid, its command clock when it was sent
    assert values.pop("zid") == ros.of(a).zid and 0 < int(values.pop("clock_ns")) <= command_clock_ns()
    assert values.pop(ros.PUBLISHERS_KEY) == ""  # the publishers the reader knows: none (decision 123)
    assert values == {"active": "true"}
    reader.close()
    with pytest.raises(ValueError, match="command clock"):
        state.status({"clock_ns": "1"})
    assert fast[0].hardware_id == "arms"
    np.testing.assert_array_equal(batches[0], records)
    assert joints[2].name == ["A1", "A2"] and joints[2].position[1] == pytest.approx(2.5)
    assert joints[2].header.stamp.to_ns() == 10_002_000_000
    assert [t.child_frame_id for t in tf[0].transforms] == ["left_tcp/measured", "left_tcp/reference",
                                                            "left_tcp/target"]
    assert tf[0].transforms[0].header.frame_id == ROOT and tf[0].transforms[0].transform.translation.x == 0.4
    assert tf[0].transforms[0].transform.rotation.w == 1.0
    assert wrench[0].wrench.force.z == 2.5 and wrench[0].header.frame_id == ROOT
    names, positions = hands[0]
    assert names == ["LeftHandFingers", "LeftHandThumb"] and positions[0] == 0.25 and np.isnan(positions[1])
    assert statuses[0].message == "active, normal" and {v.key: v.value for v in statuses[0].values}["plant"] == "test"
    client.check()
    for r in readers:
        r.check()
        r.close()
    client.close()
    state.close()
    parameters.close()


def test_subscriber_refuses_records_of_another_layout(sessions):
    a, b = sessions
    fields, arms = fields_and_arms()
    parameters = Parameters(a, "arms", "robot/controller")
    parameters.declare("record_fields", fields[:-1], read_only=True)  # the client is told one value less
    state = ControllerPublisher(a, "robot", "arms", fields, arms, ROOT, typed=False)
    client = ControllerSubscriber(b, "robot", "arms", lambda r, f: None)
    time.sleep(0.3)
    state.records(np.zeros((1, len(fields))))
    wait_until(lambda: client._error is not None)
    with pytest.raises(ValueError, match="the fields name"):
        client.check()
    client.close()
    state.close()
    parameters.close()


# ------------------------------------------------------------------ the second review's findings (N2-N4, N8, minor)

def status_bytes(zid: str, extra: dict | None = None) -> bytes:
    from xblick.controller import _status_array
    return bytes(_status_array("status", "arms", {"zid": zid, "clock_ns": str(command_clock_ns()),
                                                  **(extra or {})}).serialize())


def test_a_status_from_a_publisher_not_announced_with_its_session_gives_no_clock(sessions, caplog):
    """N2: a status counts as a reader's clock only when its publisher's token (ROS's graph, the status topic) names
    the session the status names. A raw put (no token: a forgery, a playback of a recorded status) and an announced
    publisher of another session that names a made-up zid are ignored, counted and said once per publisher, so the
    one real clock still decides and the commands go out. Two real clocks (a second controller program) do not move
    the bound sender, and they stop a new sender that names no reader, whose send() then says so: None in place of
    the stamp, the reason in status()."""
    from xblick.msg import DiagnosticArray
    a, b = sessions
    got = []
    reader = CommandSubscriber(b, "robot", "arms", got.append)
    clock = Clock(b)
    commands = ready(CommandPublisher(a, "robot", "arms", ROOT))
    status_topic = topics.controller("robot", "arms", topics.STATUS)
    announced = ros.of(a).node.publisher(status_topic, DiagnosticArray.TYPE)
    wait_until(lambda: announced.gid in commands._sender.clock._announced)  # its token known before it puts
    key = ros.data_key(ros.of(a).domain, status_topic, DiagnosticArray.TYPE, ros.hash_of(DiagnosticArray.TYPE))
    with caplog.at_level(logging.WARNING, logger="xblick"):
        for _ in range(10):  # for 0.2 s, two other "readers' clocks" every 20 ms
            ros._raw(a).put(key, status_bytes("f" * 32), attachment=ros.encode_attachment(
                1, time.time_ns(), bytes(range(16)), {"v": 1}))
            announced.put(status_bytes("e" * 32))
            time.sleep(0.02)
        stamps = [commands.send(joints={"j": 0.1 * k}) for k in range(3)]
    assert None not in stamps, commands.status()
    wait_until(lambda: len(got) == 3)
    status = commands.status()
    assert status["ignored_statuses"] >= 20 and status["unsent"] == 0, status
    lines = [r.getMessage() for r in caplog.records if "ignored as a command clock" in r.getMessage()]
    assert len(lines) == 2, lines  # one per publisher
    assert any("no publisher token" in line for line in lines) and any(f"token session {ros.of(a).zid}" in line
                                                                       for line in lines)
    announced.close()
    got_second = []
    second_reader = CommandSubscriber(a, "robot", "arms", got_second.append)  # a second controller program
    second = Clock(a)  # its status is real: its session has a command reader
    time.sleep(0.3)
    # the sender is bound to the reader of its first command (C1 of the fourth review): it goes on with that one
    assert commands.send(joints={"j": 0.5}) is not None and commands.status()["bound"] == ros.of(b).zid
    wait_until(lambda: len(got) == 4)
    # a new sender that names no reader: two real clocks stop it, and send() says so
    fresh = CommandPublisher(a, "robot", "arms", ROOT)
    wait_until(lambda: len(fresh.status()["readers"]) == 2)
    time.sleep(0.3)
    assert fresh.send(joints={"j": 0.6}) is None
    assert "2 readers' clocks" in fresh.status()["last_unsent"] and len(got) == 4 and got_second == []
    for p in (fresh, second, second_reader, commands, clock, reader):
        p.close()


def test_a_count_far_ahead_is_refused_and_the_sender_is_told(sessions, caplog):
    """N3: a put that copies the real sender's gid, session and start with a count more than ros MAX_COUNT_STEP
    above the last one taken (the review's probe: 2^63-1) is refused (count), so it cannot block the real sender;
    the controller's status carries the refusals per publisher gid, and the sender reads them (refused_by_reader,
    one warning line per reader and case). A count exactly MAX_COUNT_STEP ahead is taken."""
    from xblick.session import MAX_COUNT_STEP
    a, b = sessions
    got, refusals = [], []
    reader = CommandSubscriber(b, "robot", "arms", got.append, on_refused=refusals.append)
    clock = Clock(b)
    commands = ready(CommandPublisher(a, "robot", "arms", ROOT))
    commands.send(joints={"j": 0.1})
    wait_until(lambda: len(got) == 1)
    sender = commands._sender
    copy = dict(gid=commands._publisher.gid)
    for count in (2**63 - 1, 1 + MAX_COUNT_STEP + 1):
        put_command(a, "robot", "arms", a_payload(), robot_state_hash(), **copy,
                    tail=command_tail(ros.of(b).zid, ros.of(a).zid, count, start=sender.start))
    wait_until(lambda: len(refusals) == 2)
    assert all("(count, publisher" in r and "jumps more than" in r for r in refusals), refusals
    with caplog.at_level(logging.WARNING, logger="xblick"):
        for k in range(5):
            assert commands.send(joints={"j": 0.2 + 0.01 * k}) is not None
        wait_until(lambda: len(got) == 6)
        wait_until(lambda: commands.status()["refused_by_reader"].startswith("2 count"))
    lines = [r.getMessage() for r in caplog.records if "refused 2 command(s) of this sender" in r.getMessage()]
    assert len(lines) == 1 and "as count" in lines[0], lines
    assert reader._subscriber.status_values() == {f"refused/{commands._publisher.gid.hex()}": "2 count",
                                                  ros.PUBLISHERS_KEY: commands._publisher.gid.hex()}
    put_command(a, "robot", "arms", a_payload(), robot_state_hash(), **copy,
                tail=command_tail(ros.of(b).zid, ros.of(a).zid, sender.count + MAX_COUNT_STEP, start=sender.start))
    wait_until(lambda: len(got) == 7)
    for p in (commands, clock, reader):
        p.close()


def test_a_new_start_of_one_gid_starts_a_new_count(sessions):
    """N8: the count is kept per (gid, start): a sender that starts again with the same gid (a fixed Zenoh id, a
    token the reader never saw go) has a new start, and its counts from 1 are taken; the old chain still refuses a
    count that does not advance."""
    a, b = sessions
    got, refusals = [], []
    reader = CommandSubscriber(b, "robot", "arms", got.append, on_refused=refusals.append)
    clock = Clock(b)
    commands = ready(CommandPublisher(a, "robot", "arms", ROOT))
    for k in range(3):
        commands.send(joints={"j": 0.1 * k})
    wait_until(lambda: len(got) == 3)
    gid, old = commands._publisher.gid, commands._sender.start
    put_command(a, "robot", "arms", a_payload(), robot_state_hash(), gid=gid,
                tail=command_tail(ros.of(b).zid, ros.of(a).zid, 1, start="fedcba9876543210"))
    wait_until(lambda: len(got) == 4)
    put_command(a, "robot", "arms", a_payload(), robot_state_hash(), gid=gid,
                tail=command_tail(ros.of(b).zid, ros.of(a).zid, 3, start=old))
    wait_until(lambda: refusals)
    assert "(count, publisher" in refusals[0] and "does not advance" in refusals[0], refusals
    commands.send(joints={"j": 0.9})
    wait_until(lambda: len(got) == 5)
    assert reader.refused == 1
    for p in (commands, clock, reader):
        p.close()


def test_a_callback_that_raises_stops_the_reader_visibly(sessions):
    """N4: the callback raises once: check() raises it, the reader takes no more commands, the later ones are refused
    (stopped) and counted without growing the queue, the controller's status says commands_stopped with the error
    and carries no clock, and the sender sees its commands refused as stopped (refused_by_reader). Review 3, B2: the
    sender then sends nothing, send() returns None with the reader's reason (it said sent before)."""
    a, b = sessions
    got = []

    def take(command):
        got.append(command)
        if len(got) == 1:
            raise RuntimeError("boom")

    reader = CommandSubscriber(b, "robot", "arms", take)
    clock = Clock(b)
    commands = ready(CommandPublisher(a, "robot", "arms", ROOT))
    commands.send(joints={"j": 0.0})
    wait_until(lambda: reader._error is not None)
    with pytest.raises(RuntimeError, match="boom"):
        reader.check()
    gid, start, node = commands._publisher.gid, commands._sender.start, ros.of(b).zid
    for k in range(5):  # commands that still reach the stopped reader: a sender that has not seen its status yet
        put_command(a, "robot", "arms", a_payload(), robot_state_hash(), gid=gid,
                    tail=command_tail(node, ros.of(a).zid, 10 + k, start=start))
        time.sleep(0.02)
    wait_until(lambda: reader.refused == 5)
    assert len(got) == 1 and list(reader._queue) == []
    values = reader._subscriber.status_values()
    assert "boom" in values[ros.STOPPED_KEY], values
    wait_until(lambda: "stopped" in commands.status()["refused_by_reader"])
    assert commands.send(joints={"j": 0.9}) is None
    assert "stopped taking commands" in commands.status()["last_unsent"] and "boom" in commands.status()["last_unsent"]
    assert reader.refused == 5
    for p in (commands, clock, reader):
        p.close()


def a_tap(session, robot="robot", controller="arms"):
    """A plain Zenoh subscriber of a command topic without a token: a recorder's or a bridge's tap."""
    return ros._raw(session).declare_subscriber(
        ros.data_pattern(session.ros.domain, topics.controller_command(robot, controller), RobotState.TYPE),
        lambda sample: None)


def test_a_status_without_a_command_reader_gives_no_clock_and_a_tap_gets_no_command(sessions):
    """Review 3, B1 (its probe q3): a controller program that publishes its status without a command reader (closed
    or never made) gives no clock, and a tap of the command topic is no reader: ready() is False and send() returns
    None (5 of 5 said sent before)."""
    a, b = sessions
    clock = Clock(b)
    tap = a_tap(b)
    commands = CommandPublisher(a, "robot", "arms", ROOT)
    try:
        assert not commands.ready(1.0)
        assert [commands.send(joints={"j": 0.1 * k}) for k in range(5)] == [None] * 5
        assert commands.status()["sent"] == 0 and "no clock" in commands.status()["last_unsent"], commands.status()
    finally:
        tap.undeclare()
        for p in (commands, clock):
            p.close()


def test_a_reader_that_closes_stops_the_sender_at_once_beside_a_tap(sessions):
    """Review 3, B1: the sender sends only to a reader that ROS's graph shows, a subscription token of the clock's
    session on the command topic. When the reader closes while a recorder's tap stays subscribed, the next send()
    returns None at once, not after the clock's 2 s (it said sent for up to 2 s before)."""
    a, b = sessions
    got = []
    reader = CommandSubscriber(b, "robot", "arms", got.append)
    clock = Clock(b)
    tap = a_tap(b)
    commands = CommandPublisher(a, "robot", "arms", ROOT)
    closed = None
    try:
        ready(commands)
        assert commands.send(joints={"j": 0.1}) is not None
        wait_until(lambda: len(got) == 1)
        reader.close()
        closed = time.monotonic()
        # the binding to that reader ends with its token (C1 of the fourth review), or the token is missing
        wait_until(lambda: "subscription token" in str(commands._sender.reader()), timeout=1.0)
        assert time.monotonic() - closed < ros.CLOCK_FRESH_S / 2
        assert commands.send(joints={"j": 0.2}) is None
        assert "its subscription token went" in commands.status()["last_unsent"]  # C1, review 4
    finally:
        tap.undeclare()
        for p in (commands, clock) if closed is not None else (commands, clock, reader):
            p.close()


def test_a_second_controllers_not_target_does_not_hide_the_targets_stop():
    """Review 3, B2 (its probe q2): two controllers, the sender names b, and b's callback fails. The sender's
    refused_by_reader is b's (stopped), never c's not_target, and send() returns None with b's reason (40 of 40 said
    sent before, and the last value was c's not_target)."""
    a, b, c = three = three_sessions()
    got_b, got_c = [], []

    def take_b(command):
        got_b.append(command)
        if len(got_b) == 2:
            raise RuntimeError("controller b failed")
    rb, kb = CommandSubscriber(b, "robot", "arms", take_b), Clock(b)
    rc, kc = CommandSubscriber(c, "robot", "arms", got_c.append), Clock(c)
    commands = CommandPublisher(a, "robot", "arms", ROOT, node=ros.of(b).zid)
    try:
        assert commands.ready(5.0)
        results = []
        for _ in range(40):
            results.append(commands.send(joints={"j": 0.1}))
            time.sleep(0.025)
        assert len(got_b) == 2 and got_c == []
        assert results[-1] is None and "stopped taking commands" in commands.status()["last_unsent"]
        assert "controller b failed" in commands.status()["last_unsent"]
        assert ros.of(c).zid not in commands.status()["refused_by_reader"], commands.status()
    finally:
        for p in (commands, rb, kb, rc, kc, *three):
            p.close()


def three_sessions():
    port = free_port()
    first = open_session(listen=[f"127.0.0.1:{port}"])
    return [first] + [open_session(connect=[f"127.0.0.1:{port}"]) for _ in range(2)]


def test_a_stopped_reader_left_open_does_not_mark_a_working_one(sessions):
    """Review 3, m4: Ros.command_status merges the readers of a topic in one session. While one reader takes
    commands, only the readers that take them give values: a reader that stopped and was not closed adds neither
    commands_stopped nor its refusals, and the clock stays. Only when every reader stopped does the status say so."""
    a, b = sessions
    topic = topics.controller_command("robot", "arms")
    old = CommandSubscriber(b, "robot", "arms", lambda command: None)
    old._subscriber.stop_commands("its callback raised RuntimeError: old")
    assert ros.STOPPED_KEY in ros.of(b).command_status(topic) and not ros.of(b).takes_commands(topic)
    new = CommandSubscriber(b, "robot", "arms", lambda command: None)
    assert ros.STOPPED_KEY not in ros.of(b).command_status(topic) and ros.of(b).takes_commands(topic)
    new.close()
    assert ros.STOPPED_KEY in ros.of(b).command_status(topic)
    old.close()
    assert ros.of(b).command_status(topic) == {} and not ros.of(b).takes_commands(topic)


def test_a_plain_subscriber_beside_the_reader_neither_keeps_the_clock_nor_hides_the_stop(sessions):
    """Review 57, M2 (its probe probe_tap.py): a plain RosSubscriber of the command topic in the controller's session
    is no command reader. Once the CommandSubscriber's callback raised, the status gives no clock and says
    commands_stopped, and the sender sends nothing more (with the tap: five later send() calls said sent, and
    binding_ended stayed empty). A session with only a tap gives no clock either."""
    a, b = sessions
    topic = topics.controller_command("robot", "arms")
    tap = ros.of(b).node.subscriber(topic, RobotState.TYPE, lambda payload, sample: None)
    assert not ros.of(b).takes_commands(topic) and ros.of(b).command_status(topic) == {}

    def boom(command):
        raise RuntimeError("callback failed")

    reader = CommandSubscriber(b, "robot", "arms", boom)
    clock = Clock(b)
    commands = ready(CommandPublisher(a, "robot", "arms", ROOT))
    try:
        assert commands.send(joints={"j": 0.1}) is not None
        wait_until(lambda: reader._subscriber.stopped is not None)
        assert not ros.of(b).takes_commands(topic)
        assert "callback failed" in ros.of(b).command_status(topic)[ros.STOPPED_KEY]
        wait_until(lambda: commands.status()["binding_ended"] != "")
        assert [commands.send(joints={"j": 0.1}) for _ in range(5)] == [None] * 5
        assert commands.status()["sent"] == 1, commands.status()
    finally:
        tap.close()
        for p in (commands, clock, reader):
            p.close()


def test_made_up_gids_do_not_push_a_working_senders_refusals_out_and_unannounced_ones_are_counted(sessions):
    """Review 3, m3 and m5: the status keeps the refused/<gid> entry of a publisher with a command taken within
    ros.RECENT_TAKEN_S before those of other announced publishers, so a flood of 20 announced gids does not push it
    out (it was in 0 of 20 snapshots); the refusals of gids that no token names are one total, refused/unannounced
    (they never reached a sender)."""
    a, b = sessions
    reader = CommandSubscriber(b, "robot", "arms", lambda command: None)
    clock = Clock(b)
    commands = CommandPublisher(a, "robot", "arms", ROOT)
    try:
        refusals_with_a_flood(a, b, reader, commands)
    finally:
        for p in (commands, clock, reader):
            p.close()


def refusals_with_a_flood(a, b, reader, commands):
    ready(commands)
    assert commands.send(joints={"j": 0.1}) is not None
    gid, node, sender = commands._publisher.gid, ros.of(b).zid, ros.of(a).zid
    subscriber = reader._subscriber
    wait_until(lambda: subscriber._taken_at.get(gid) is not None)
    subscriber.note_refused(gid, "payload")  # one refusal of the working sender
    flood = [bytes([k]) * 16 for k in range(1, 21)]
    with subscriber._command_lock:
        for g in flood:  # announced publishers that are refused later (their tokens, as a forger declares them)
            subscriber._announced[g] = subscriber._announced[gid]
    for g in flood:
        subscriber.note_refused(g, "count")
    values = subscriber.status_values()
    assert f"{ros.REFUSED_PREFIX}{gid.hex()}" in values, sorted(values)
    assert len([k for k in values if k.startswith(ros.REFUSED_PREFIX)]) == ros.MAX_STATUS_PUBLISHERS
    for k in range(3):  # raw puts of a gid that no token names
        put_command(a, "robot", "arms", a_payload(), robot_state_hash(), gid=bytes([0xee]) * 16,
                    tail=command_tail(node, sender, 100 + k))
    wait_until(lambda: subscriber.status_values().get(ros.REFUSED_UNANNOUNCED_KEY) == "3 unknown_publisher")
    wait_until(lambda: commands.status()["refused_unannounced"] == "3 unknown_publisher")


def test_state_of_made_up_and_gone_publishers_is_bounded(sessions):
    """Minor findings: a publisher that goes takes its said entries, chains, refusals and last stamp with it; raw puts
    of many made-up gids leave at most ros.MAX_SAID "said once" entries (the review's probe P4 left one per gid)."""
    a, b = sessions
    refusals = []
    reader = CommandSubscriber(b, "robot", "arms", lambda c: None, on_refused=refusals.append)
    clock = Clock(b)
    commands = ready(CommandPublisher(a, "robot", "arms", ROOT))
    gid = commands._publisher.gid
    commands.send(joints={"j": 0.1})
    put_command(a, "robot", "arms", a_payload(), robot_state_hash(), gid=gid,
                tail=command_tail("0123abcd", ros.of(a).zid, 5))
    wait_until(lambda: gid in reader._subscriber._refusals and gid in reader._last_ns)
    assert any(w[1:] == (gid,) for w in reader._subscriber._said if isinstance(w, tuple))
    commands.close()
    wait_until(lambda: gid not in reader._subscriber._announced)
    assert gid not in reader._subscriber._counts and gid not in reader._subscriber._refusals
    assert gid not in reader._last_ns
    assert not any(w[1:] == (gid,) for w in reader._subscriber._said if isinstance(w, tuple))
    n = ros.MAX_SAID + 50
    for i in range(n):
        put_command(a, "robot", "arms", a_payload(), robot_state_hash(), gid=i.to_bytes(16, "big"),
                    tail=command_tail(ros.of(b).zid, ros.of(a).zid, 1))
    wait_until(lambda: reader.refused >= n + 1, timeout=20)
    assert len(reader._subscriber._said) <= ros.MAX_SAID and reader._subscriber._refusals == {}
    clock.close()
    reader.close()


def test_the_hold_refuses_a_publisher_whose_token_went(sessions):
    """Review 57, m1: hold() for a publisher whose token went between the command's receipt and its effect refuses
    the command as unknown_publisher (it returned True, so that command took effect while another publisher could
    take the hold); a publisher whose token is there holds the reader."""
    a, b = sessions
    topic = topics.controller_command("robot", "arms")
    refusals = []
    tap = ros.of(b).node.subscriber(topic, RobotState.TYPE, lambda payload, sample: None, on_refused=refusals.append)
    commands = CommandPublisher(a, "robot", "arms", ROOT)
    gid = commands._publisher.gid
    try:
        wait_until(lambda: gid in tap._announced)
        commands.close()
        wait_until(lambda: gid not in tap._announced)
        assert not tap.hold(gid)
        assert tap._holder is None
        assert refusals and "(unknown_publisher," in refusals[-1], refusals
    finally:
        tap.close()


def test_a_command_not_sent_returns_none_and_is_not_counted_as_sent(sessions):
    """Minor findings: a deadline out of range (a negative one; C++ checked it, Python did not) and a put that found
    no subscriber in that instant are not sent: send() returns None, unsent counts them, sent does not."""
    a, b = sessions
    reader = CommandSubscriber(b, "robot", "arms", lambda c: None)
    clock = Clock(b)
    commands = ready(CommandPublisher(a, "robot", "arms", ROOT))
    sender = commands._sender
    real_target = sender.clock.target
    sender.clock.target = lambda node=None: (ros.of(b).zid, -2**62)
    assert commands.send(joints={"j": 0.1}) is None
    assert "out of range" in sender.last_unsent and sender.sent == 0 and sender.count == 0
    sender.clock.target = real_target
    sender.publisher.put = lambda payload, tail=None: False  # the reader went in that instant
    assert commands.send(joints={"j": 0.2}) is None
    assert "no subscriber at the put" in sender.last_unsent and sender.sent == 0 and sender.unsent == 2
    for p in (commands, clock, reader):
        p.close()


def test_two_threads_sending_at_once_keep_their_counts_in_order(sessions):
    """Minor finding M-f: two threads put commands at once; each count goes out after the one before, so the reader
    refuses none for its count."""
    a, b = sessions
    taken = []
    reader = ros.of(b).node.subscriber(topics.controller_command("robot", "arms"), RobotState.TYPE,
                                       lambda payload, sample: taken.append(sample.command["count"]))
    reader.executes = True  # a command reader (review 57, M2: a plain subscriber gives the status no clock)
    clock = Clock(b)
    commands = ready(CommandPublisher(a, "robot", "arms", ROOT))
    sender = commands._sender
    payload = a_payload()

    def burst():
        for _ in range(300):
            sender.put(payload)

    threads = [threading.Thread(target=burst) for _ in range(2)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    wait_until(lambda: len(taken) + reader.refused >= sender.sent, timeout=10)
    assert reader.refused == 0 and taken == sorted(taken), (reader.refused, sender.sent)
    for p in (commands, clock, reader):
        p.close()


def test_a_full_queue_drops_the_oldest_command_and_keeps_the_newest(sessions):
    """B7 of the third review: a slow callback and a burst; at most ``depth`` commands wait, a command that finds the
    queue full drops the oldest waiting one (refused ``overrun``) and waits itself, so the controller acts on the
    newest target, never on a stale one while newer ones are refused. As C++ ros::CommandReader (test_cpp_interop).
    Before the fix the queue was unbounded and every one of a burst of 120 was called."""
    a, b = sessions
    got, refusals, gate, entered = [], [], threading.Event(), threading.Event()

    def slow(command):
        entered.set()
        gate.wait(10)
        got.append(command.stamp_ns)

    reader = CommandSubscriber(b, "robot", "arms", slow, on_refused=refusals.append, depth=8)
    clock = Clock(b)
    commands = ready(CommandPublisher(a, "robot", "arms", ROOT, lead=1.0))
    stamps = [10_000 + i for i in range(30)]
    commands.send(joints={"j": 0.1}, stamp_ns=stamps[0])
    wait_until(entered.is_set)  # the first one is in the callback, which waits
    for stamp in stamps[1:]:
        commands.send(joints={"j": 0.1}, stamp_ns=stamp)
    wait_until(lambda: reader.refused == 0 and reader._waiting == 8 and stamps[-1] in
               [item[0].stamp_ns for item in list(reader._queue) if isinstance(item, tuple)])
    gate.set()  # then the newest 8, and the 21 dropped told to on_refused in their place
    wait_until(lambda: len(got) == 9 and len(refusals) == 21)
    assert all("(overrun, publisher" in r for r in refusals), refusals
    assert got == [stamps[0]] + stamps[-8:], got
    assert reader.refused == 21 and len(refusals) == 21
    with pytest.raises(ValueError, match="depth"):
        CommandSubscriber(b, "robot", "arms", slow, depth=0)
    for p in (commands, clock, reader):
        p.close()


def test_an_exception_of_on_refused_does_not_stop_the_reader(sessions, caplog):
    """B7 (the review's P11): ``on_refused`` raises at the first refusal (a plain sample without our part); the
    exception is caught, counted and said in one line, and the reader takes the next command. Before the fix it
    stopped the reader."""
    a, b = sessions
    got = []

    def fails(reason):
        raise RuntimeError("the handler failed")

    reader = CommandSubscriber(b, "robot", "arms", lambda c: got.append(c.stamp_ns), on_refused=fails)
    clock = Clock(b)
    commands = ready(CommandPublisher(a, "robot", "arms", ROOT))
    with caplog.at_level("WARNING", logger="xblick"):
        put_command(a, "robot", "arms", a_payload(), ros.hash_of(RobotState.TYPE), tail=b"")  # refused: plain
        commands.send(joints={"j": 0.1}, stamp_ns=5_000)
        commands._sender.put(a_payload(4_000))  # past the publisher's own check: stale, on_refused raises again
        commands.send(joints={"j": 0.1}, stamp_ns=6_000)
        wait_until(lambda: got == [5_000, 6_000] and reader.on_refused_errors == 2)
    reader.check()  # not stopped
    lines = [r.getMessage() for r in caplog.records if "on_refused raised" in r.getMessage()]
    assert len(lines) == 1 and "the handler failed" in lines[0], lines
    for p in (commands, clock, reader):
        p.close()


def test_closing_a_reader_refuses_its_waiting_commands_as_closed(sessions, caplog):
    """m2 of the third review, the same rule in both languages: commands still waiting when the reader closes are
    refused ``closed``, counted and said in one line, never called."""
    a, b = sessions
    got, gate = [], threading.Event()
    reader = CommandSubscriber(b, "robot", "arms", lambda c: (gate.wait(10), got.append(c.stamp_ns)))
    clock = Clock(b)
    commands = ready(CommandPublisher(a, "robot", "arms", ROOT, lead=1.0))
    for stamp in range(7_000, 7_005):
        commands.send(joints={"j": 0.1}, stamp_ns=stamp)
    wait_until(lambda: reader._waiting == 4)  # the first is in the callback
    with caplog.at_level("WARNING", logger="xblick"):
        threading.Timer(0.3, gate.set).start()
        reader.close()
    assert got == [7_000] and reader.refused == 4
    lines = [r.getMessage() for r in caplog.records if "refused (closed)" in r.getMessage()]
    assert len(lines) == 1 and "closed with 4 command(s) waiting" in lines[0], lines
    commands.close()
    clock.close()


# ------------------------------------------------------------------------- the fourth command review (C1, C2, minor)

def four_sessions():
    port = free_port()
    first = open_session(listen=[f"127.0.0.1:{port}"])
    return [first] + [open_session(connect=[f"127.0.0.1:{port}"]) for _ in range(3)]


class Stream:
    """``send`` every 20 ms in a thread of its own; ``results``: (time.monotonic(), sent)."""

    def __init__(self, commands: CommandPublisher):
        self.commands, self.results = commands, []
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        while not self._stop.wait(0.02):
            self.results.append((time.monotonic(), self.commands.send(joints={"j": 0.0}) is not None))

    def close(self):
        self._stop.set()
        self._thread.join()


@pytest.mark.parametrize("how", ["raise", "close"])
def test_a_running_sender_never_moves_to_another_reader_by_itself(how):
    """C1 of the fourth review (probe_switch.py, probe_switch2.py): a sender that names no reader commands the
    simulation, the robot's controller comes up on the same domain, then the simulation stops taking commands (its
    callback raises) or closes (its program ends). The sender was bound to the simulation by its first command: the
    robot takes nothing, send() returns None with a reason that names the simulation's session and how to go on, and
    rebind(node) on purpose moves it. Before the fix the robot took the stream within 2 s, and send() returned
    stamps."""
    a, b, c, d = four_sessions()
    sim_got, robot_got = [], []
    boom = threading.Event()

    def sim_take(command):
        if boom.is_set():
            raise RuntimeError("sim: IK failed")
        sim_got.append(command.stamp_ns)

    sim, sim_clock = CommandSubscriber(b, "robot", "arms", sim_take), Clock(b)
    commands = ready(CommandPublisher(a, "robot", "arms", ROOT))  # names no reader
    stream = Stream(commands)
    robot = clock = None
    try:
        wait_until(lambda: len(sim_got) >= 5)
        assert commands.status()["bound"] == ros.of(b).zid
        robot = CommandSubscriber(c, "robot", "arms", lambda command: robot_got.append(command.stamp_ns))
        clock = Clock(c)
        time.sleep(0.5)
        if how == "raise":
            boom.set()
        else:
            sim.close()
            sim_clock.close()
        time.sleep(ros.CLOCK_FRESH_S + 1.0)  # longer than a clock stays fresh: the old code moved within it
        stream.close()
        assert robot_got == [], robot_got
        status = commands.status()
        reason = status["last_unsent"]
        assert f"bound to the reader of session {ros.of(b).zid}" in reason and "rebind" in reason, status
        assert status["binding_ended"] and not stream.results[-1][1], status
        assert commands.send(joints={"j": 0.1}) is None
        commands.rebind(ros.of(c).zid)  # on purpose
        assert commands.send(joints={"j": 0.2}) is not None
        wait_until(lambda: len(robot_got) == 1)
    finally:
        stream.close()
        for p in (commands, robot, clock) + ((sim_clock, sim) if how == "raise" else ()):
            if p is not None:
                p.close()
        for session in (d, c, b, a):
            session.close()


def test_a_sender_that_saw_two_readers_never_binds_by_itself():
    """C1: a sender that names no reader and has seen two readers' clocks at once sends nothing ("2 readers'
    clocks"), and still nothing when one of them goes (probe_switch.py [close]: the robot took the stream 2 s after the
    simulation ended). A sender that names the node is bound to it from the start."""
    a, b, c, d = four_sessions()
    sim_got, robot_got = [], []
    sim, sim_clock = CommandSubscriber(b, "robot", "arms", sim_got.append), Clock(b)
    robot, clock = CommandSubscriber(c, "robot", "arms", robot_got.append), Clock(c)
    commands = CommandPublisher(a, "robot", "arms", ROOT)
    named = CommandPublisher(a, "robot", "arms", ROOT, node=ros.of(c).zid)
    try:
        wait_until(lambda: commands._sender.clock.several is not None)
        assert commands.send(joints={"j": 0.0}) is None and "2 readers' clocks" in commands.status()["last_unsent"]
        assert named.status()["bound"] == ros.of(c).zid
        sim.close()
        sim_clock.close()
        time.sleep(ros.CLOCK_FRESH_S + 0.5)
        assert commands.send(joints={"j": 0.1}) is None
        assert "never binds by itself" in commands.status()["last_unsent"], commands.status()
        assert ready(named).send(joints={"j": 0.2}) is not None
        wait_until(lambda: len(robot_got) == 1)
        time.sleep(0.2)
        assert len(robot_got) == 1 and sim_got == []
    finally:
        for p in (commands, named, robot, clock):
            p.close()
        for session in (d, c, b, a):
            session.close()


def test_a_reader_takes_the_commands_of_one_sender_at_a_time(monkeypatch, caplog):
    """C2 of the fourth review (probe_switch.py [two senders]): two senders to one reader. The first whose command is
    taken holds the reader; the other's commands are refused busy (counted, one line per publisher, refused/<gid>),
    and that sender says so in one warning line and sends no more (send() None, the reason names busy). The hold ends
    when the holder's token goes, or when no command of it took effect for session.COMMAND_HOLD_NS; a sender that
    comes then holds the reader, and the old holder's commands are refused busy. Before the fix the reader took both
    streams, interleaved."""
    import xblick.session
    a, b, c, d = four_sessions()
    got, refusals = [], []
    reader = CommandSubscriber(a, "robot", "arms", lambda command: got.append(command.joints["j"]),
                               on_refused=refusals.append)
    clock = Clock(a)
    first = ready(CommandPublisher(b, "robot", "arms", ROOT))
    second = ready(CommandPublisher(c, "robot", "arms", ROOT))
    third = None
    try:
        with caplog.at_level(logging.WARNING, logger="xblick"):
            assert first.send(joints={"j": 1.0}) is not None
            wait_until(lambda: got == [1.0])
            assert second.send(joints={"j": -1.0}) is not None  # it does not know yet
            wait_until(lambda: second.status()["binding_ended"] != "")
            for _ in range(5):
                assert first.send(joints={"j": 1.0}) is not None
                assert second.send(joints={"j": -1.0}) is None
                time.sleep(0.02)
            wait_until(lambda: len(got) == 6)
        assert set(got) == {1.0} and "busy" in second.status()["last_unsent"], second.status()
        assert second.status()["refused_by_reader"].startswith("1 busy"), second.status()
        assert len(refusals) == 1 and "(busy, publisher" in refusals[0], refusals
        lines = [r.getMessage() for r in caplog.records]
        assert sum("refused (busy)" in line for line in lines) == 1, lines
        assert sum("command(s) of this sender as busy" in line for line in lines) == 1, lines
        # the holder's token goes: the hold ends, and a new sender holds the reader
        first.close()
        first = None
        third = ready(CommandPublisher(d, "robot", "arms", ROOT))
        wait_until(lambda: third.send(joints={"j": 3.0}) is not None and 3.0 in got)
        # a hold ends after COMMAND_HOLD_NS without a command taken; the old holder is busy then
        monkeypatch.setattr(xblick.session, "COMMAND_HOLD_NS", 300_000_000)
        second.rebind(ros.of(a).zid)  # on purpose: its next command may be taken
        time.sleep(0.5)
        assert second.send(joints={"j": 2.0}) is not None
        wait_until(lambda: 2.0 in got)
        assert third.send(joints={"j": 3.5}) is not None
        wait_until(lambda: third.status()["binding_ended"] != "")
        assert 3.5 not in got and third.send(joints={"j": 3.6}) is None
    finally:
        for p in (first, second, third, clock, reader):
            if p is not None:
                p.close()
        for session in (d, c, b, a):
            session.close()


def block_the_command_thread(a, reader_topic, refusals: list, release: threading.Event):
    """A refused raw put whose on_refused (the reader's command thread) waits for ``release``: the commands that come
    meanwhile wait in the reader's queue, nothing takes effect."""
    key = ros.data_key(ros.of(a).domain, reader_topic, RobotState.TYPE, ros.hash_of(RobotState.TYPE))
    ros._raw(a).put(key, b"", attachment=ros.encode_attachment(1, time.time_ns(), bytes(range(16)), {"v": 1}))
    wait_until(lambda: len(refusals) == 1)
    assert not release.is_set()


def test_a_sender_refused_right_before_the_effect_holds_nothing(sessions):
    """55a (David, 2026-12-02; control's I1): only a command that passes every check holds the reader, the checks
    right before the effect among them. A sender whose command is refused late there holds nothing, and another
    sender's command is taken at once. Before the change the late sender held the reader from the receipt on, and
    the other sender's command was refused busy (its binding ended)."""
    a, b = sessions
    got, refusals = [], []
    release = threading.Event()

    def refused(reason):
        refusals.append(reason)
        release.wait(5)

    reader = CommandSubscriber(b, "robot", "arms", lambda c: got.append(c.joints["j"]), on_refused=refused)
    clock = Clock(b)
    late = ready(CommandPublisher(a, "robot", "arms", ROOT, lead=0.05))
    other = ready(CommandPublisher(a, "robot", "arms", ROOT))
    try:
        block_the_command_thread(a, reader._topic, refusals, release)
        assert late.send(joints={"j": 1.0}, stamp_ns=1_000) is not None
        wait_until(lambda: reader._waiting == 1)
        time.sleep(0.2)  # its deadline, 0.05 s ahead, passes while it waits
        release.set()
        wait_until(lambda: len(refusals) == 2)
        assert "(late, publisher" in refusals[1], refusals
        wait_until(lambda: late.status()["refused_by_reader"].startswith("1 late"))
        assert other.send(joints={"j": 2.0}, stamp_ns=2_000) is not None
        wait_until(lambda: got == [2.0])
        status = other.status()
        assert status["refused_by_reader"] == "" and status["binding_ended"] == "", status
    finally:
        release.set()
        for p in (late, other, clock, reader):
            p.close()


def test_of_two_commands_waiting_at_once_the_first_effect_holds_the_reader(sessions):
    """55a: two senders' commands that wait at once, while no publisher holds the reader, both pass the checks on
    receipt. The first one's effect gives its sender the hold; the second is refused busy right before its effect,
    and its sender's binding ends (spec 9.10.8)."""
    a, b = sessions
    got, refusals = [], []
    release = threading.Event()

    def refused(reason):
        refusals.append(reason)
        release.wait(5)

    reader = CommandSubscriber(b, "robot", "arms", lambda c: got.append(c.joints["j"]), on_refused=refused)
    clock = Clock(b)
    first = ready(CommandPublisher(a, "robot", "arms", ROOT))
    second = ready(CommandPublisher(a, "robot", "arms", ROOT))
    try:
        block_the_command_thread(a, reader._topic, refusals, release)
        assert first.send(joints={"j": 1.0}, stamp_ns=1_000) is not None
        assert second.send(joints={"j": 2.0}, stamp_ns=2_000) is not None
        wait_until(lambda: reader._waiting == 2)
        release.set()
        wait_until(lambda: len(refusals) == 2)
        assert got == [1.0] and "(busy, publisher" in refusals[1], (got, refusals)
        wait_until(lambda: "busy" in second.status()["binding_ended"])
        assert first.send(joints={"j": 1.5}) is not None
        wait_until(lambda: got == [1.0, 1.5])
    finally:
        release.set()
        for p in (first, second, clock, reader):
            p.close()


def test_a_status_without_a_clock_tells_the_sender_its_refusals(sessions, monkeypatch):
    """56a (David, 2026-12-02): a reader whose program holds back every command (control's link while another
    node's status is on the key) puts its status without zid and clock_ns, with refused/<gid> "<count> held". The
    sender reads its refusals from that status at once (refused_by_reader), but takes no clock from it: once its
    last clock is older than CLOCK_FRESH_S, it sends nothing ("no clock"). The binding stays (only busy ends it).
    Before the change the sender ignored such a status and learned the refusal only when the clock came back."""
    from xblick.controller import _status_array
    from xblick.msg import DiagnosticArray
    monkeypatch.setattr(ros, "CLOCK_FRESH_S", 0.5)
    a, b = sessions
    got = []
    reader = CommandSubscriber(b, "robot", "arms", got.append)
    clock = Clock(b)
    commands = ready(CommandPublisher(a, "robot", "arms", ROOT))
    held = None
    try:
        assert commands.send(joints={"j": 0.1}) is not None
        wait_until(lambda: len(got) == 1)
        clock.close()
        clock = None
        held = ros.of(b).node.publisher(topics.controller("robot", "arms", topics.STATUS), DiagnosticArray.TYPE)
        wait_until(lambda: held.gid in commands._sender.clock._announced)
        own = commands._sender.publisher.gid.hex()
        status = bytes(_status_array("status", "arms", {"active": "false", f"refused/{own}": "1 held"}).serialize())
        start = time.monotonic()
        held.put(status)
        wait_until(lambda: commands.status()["refused_by_reader"].startswith("1 held"), timeout=0.4)
        assert time.monotonic() - start < 0.4
        end = time.monotonic() + 0.8
        while time.monotonic() < end:  # the clockless status goes on; the last clock gets old
            held.put(status)
            time.sleep(0.02)
        assert commands.send(joints={"j": 0.2}) is None
        status_now = commands.status()
        assert "no clock" in status_now["last_unsent"] and status_now["binding_ended"] == "", status_now
    finally:
        for p in (held, clock, commands, reader):
            if p is not None:
                p.close()


def test_a_second_command_reader_in_one_session_is_refused(sessions, caplog):
    """m-a of the fourth review: a second CommandSubscriber of one topic in one session would take every command too
    (they share the session, the commands' node): it is refused when it is made, with one line, while the first
    takes commands. A reader that stopped (its callback raised) does not count; a closed one neither."""
    _, b = sessions

    def fail(command):
        raise RuntimeError("stop")

    reader = CommandSubscriber(b, "robot", "arms", fail)
    with caplog.at_level(logging.ERROR, logger="xblick"):
        with pytest.raises(ros.RosError, match="second command reader"):
            CommandSubscriber(b, "robot", "arms", fail)
    assert sum("second command reader" in r.getMessage() for r in caplog.records) == 1
    reader._subscriber.stop_commands("stopped for the test")
    again = CommandSubscriber(b, "robot", "arms", fail)
    again.close()
    reader.close()
    CommandSubscriber(b, "robot", "arms", fail).close()


def test_a_status_from_before_a_suspend_is_no_fresh_clock(sessions, monkeypatch):
    """m-c of the fourth review: the clock's freshness uses CLOCK_BOOTTIME, the deadline's clock, which goes on during
    a suspend; CLOCK_MONOTONIC stops. A suspend of 3 s right after the last status (BOOTTIME 3 s ahead, monotonic
    not): the status is no fresh clock any more, and nothing is sent. Before the fix it counted as fresh."""
    import xblick.session
    a, b = sessions
    got = []
    reader, clock = CommandSubscriber(b, "robot", "arms", got.append), Clock(b)
    commands = ready(CommandPublisher(a, "robot", "arms", ROOT))
    assert commands.send(joints={"j": 0.0}) is not None
    clock.close()  # the last status
    real = xblick.session.command_clock_ns
    monkeypatch.setattr(xblick.session, "command_clock_ns", lambda: real() + 3 * 10**9)
    assert commands.send(joints={"j": 0.1}) is None
    assert "no clock of the reader" in commands.status()["last_unsent"], commands.status()
    monkeypatch.setattr(xblick.session, "command_clock_ns", real)
    commands.close()
    reader.close()


def test_the_unsent_line_says_when_the_session_lost_its_link(caplog):
    """m-d of the fourth review: when the sender's session lost its only peer or router (probe_router.py: a router
    restart), the unsent reason says so and does not blame ROS_DOMAIN_ID."""
    port = free_port()
    a = open_session(listen=[f"127.0.0.1:{port}"])
    b = open_session(connect=[f"127.0.0.1:{port}"])
    reader, clock = CommandSubscriber(a, "robot", "arms", lambda command: None), Clock(a)
    commands = ready(CommandPublisher(b, "robot", "arms", ROOT))
    clock.close()
    reader.close()
    a.close()
    try:
        wait_until(lambda: not commands.matched and not list(ros._raw(b).info.peers_zid()))
        assert commands.send(joints={"j": 0.0}) is None
        reason = commands.status()["last_unsent"]
        assert "connected to no router and no peer" in reason and "ROS_DOMAIN_ID" not in reason, reason
    finally:
        commands.close()
        b.close()


def test_ready_waits_until_the_reader_knows_the_publisher(sessions):
    """Decision 123: ready() also waits until the command reader knows the sender's publisher, its gid in the
    status's command_publishers (spec 9.10.6); before, the reader refuses its commands unknown_publisher. A reader
    that has not seen the token (here: taken out of the reader's table) leaves ready() False although the clock is
    fresh, and the commands that are sent anyway are refused (refused/unannounced); once the token is there again,
    ready() is True and the commands are taken. No acknowledgement per command."""
    a, b = sessions
    got: list[Command] = []
    reader = CommandSubscriber(b, "robot", "arms", got.append)
    clock = Clock(b)
    commands = CommandPublisher(a, "robot", "arms", ROOT)
    try:
        ready(commands)
        gid = commands._sender.publisher.gid
        assert commands.status()["known_by_reader"] is True
        values = reader._subscriber.status_values()
        assert values[ros.PUBLISHERS_KEY].split() == [gid.hex()]
        # the reader has not seen the token yet (as just after the publisher was made)
        subscriber = reader._subscriber
        with subscriber._command_lock:
            token = subscriber._announced.pop(gid)
        wait_until(lambda: commands.status()["known_by_reader"] is False, timeout=2.0)
        assert isinstance(commands._sender.reader(), tuple)  # a command could go out: the old ready() was True
        assert not commands.ready(0.3)
        assert commands.send(joints={"j": 0.1}) is not None  # fire-and-forget: send() does not wait
        wait_until(lambda: commands.status()["refused_unannounced"].endswith("unknown_publisher"), timeout=2.0)
        assert got == []
        with subscriber._command_lock:
            subscriber._announced[gid] = token
        ready(commands)
        assert commands.send(joints={"j": 0.2}) is not None
        wait_until(lambda: len(got) == 1)
        reader.check()
    finally:
        for p in (commands, clock, reader):
            p.close()


def test_command_publishers_names_the_last_announced_first_and_is_the_readers(sessions):
    """command_publishers: the gids of the publisher tokens the reader knows, the last announced first, at most
    MAX_STATUS_PUBLISHERS; a gid goes with its token. Only the reader sets it (ControllerPublisher.status)."""
    a, b = sessions
    reader = CommandSubscriber(b, "robot", "arms", lambda command: None)
    clock = Clock(b)
    first = CommandPublisher(a, "robot", "arms", ROOT)
    second = CommandPublisher(a, "robot", "arms", ROOT)
    try:
        gids = [p._sender.publisher.gid.hex() for p in (first, second)]
        wait_until(lambda: len(reader._subscriber.status_values()[ros.PUBLISHERS_KEY].split()) == 2)
        assert reader._subscriber.status_values()[ros.PUBLISHERS_KEY].split() == gids[::-1]
        second.close()
        wait_until(lambda: reader._subscriber.status_values()[ros.PUBLISHERS_KEY].split() == gids[:1])
        with pytest.raises(ValueError, match=ros.PUBLISHERS_KEY):
            clock.publisher.status({ros.PUBLISHERS_KEY: ""})
    finally:
        for p in (first, clock, reader):
            p.close()


def test_ready_with_a_reader_that_does_not_name_its_publishers(sessions, monkeypatch, caplog):
    """A reader whose status has no command_publishers (C++'s ros::CommandReader and control's link so far): ready()
    is True as soon as a command can go out, as before, with one warning line per reader session."""
    real = ros.RosSubscriber.status_values

    def without(self):
        values = real(self)
        values.pop(ros.PUBLISHERS_KEY, None)
        return values

    monkeypatch.setattr(ros.RosSubscriber, "status_values", without)
    a, b = sessions
    got: list[Command] = []
    reader = CommandSubscriber(b, "robot", "arms", got.append)
    clock = Clock(b)
    commands = CommandPublisher(a, "robot", "arms", ROOT)
    try:
        with caplog.at_level(logging.WARNING, logger="xblick"):
            ready(commands)
            ready(commands)
        lines = [r for r in caplog.records if ros.PUBLISHERS_KEY in r.getMessage()]
        assert len(lines) == 1, [r.getMessage() for r in lines]
        assert commands.status()["known_by_reader"] is None
        assert commands.send(joints={"j": 0.1}) is not None
        wait_until(lambda: len(got) == 1, timeout=2.0)
    finally:
        for p in (commands, clock, reader):
            p.close()


def test_a_reader_made_again_in_its_session_is_not_taken_for_the_old_one(sessions):
    """Review of decision 123, m1: the list of the publishers a reader knows belongs to that reader. When its
    subscription token goes (a controller deleted and made again in one program), the sender forgets the list of that
    session at once, so that ready() waits for the new reader's own status and does not take the old reader's word."""
    a, b = sessions
    got: list[Command] = []
    reader = CommandSubscriber(b, "robot", "arms", got.append)
    clock = Clock(b)
    commands = CommandPublisher(a, "robot", "arms", ROOT)
    zid = ros.of(b).zid
    try:
        ready(commands)
        sender = commands._sender
        assert sender.clock.knows(zid, sender.publisher.gid) is True
        reader.close()
        wait_until(lambda: sender.clock.knows(zid, sender.publisher.gid) is False, timeout=2.0)
        reader = CommandSubscriber(b, "robot", "arms", got.append)
        commands.rebind(zid)  # the binding ended with the old reader's token
        ready(commands)
        assert commands.send(joints={"j": 0.1}) is not None
        wait_until(lambda: len(got) == 1)
    finally:
        for p in (commands, clock, reader):
            p.close()
