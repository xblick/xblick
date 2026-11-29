"""A robot's controller over Durchblick (controller.py): its commands (one message each, addressed, stale ones refused)
and its records, typed state, hands, status and diagnostics from publisher to subscriber, over real Zenoh sessions."""

import socket
import time

import numpy as np
import pytest

from xblick import topics
from xblick.controller import (ArmFields, Command, CommandPublisher, CommandSubscriber, ControllerPublisher,
                               ControllerSubscriber, command_of)
from xblick.msg import JointState, TFMessage, WrenchStamped
from xblick.parameters import Parameters
from xblick.robot import RobotStateSubscriber
from xblick.session import open_session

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


POSE = (np.array([0.4, 0.2, 1.0]), np.array([1.0, 0.0, 0.0, 0.0]))


def test_one_message_per_command_addressed_to_its_controller(sessions):
    a, b = sessions
    got: list[Command] = []
    other: list[Command] = []
    reader = CommandSubscriber(b, "robot", "arms", got.append)
    other_reader = CommandSubscriber(b, "robot", "arms_test", other.append)
    time.sleep(0.3)  # the subscribers reach the other session
    commands = CommandPublisher(a, "robot", "arms", ROOT)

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
    reader.check()
    for r in (reader, other_reader):
        r.close()
    commands.close()


def test_stale_and_frameless_commands_are_refused(sessions):
    a, b = sessions
    got: list[Command] = []
    refusals: list[str] = []
    reader = CommandSubscriber(b, "robot", "arms", got.append, on_refused=refusals.append)
    time.sleep(0.3)
    first = CommandPublisher(a, "robot", "arms", ROOT)
    second = CommandPublisher(a, "robot", "arms", ROOT)  # a second client of the same controller
    from xblick.controller import command_message
    first.send({"left_tcp": POSE}, stamp_ns=5_000)
    wait_until(lambda: len(got) == 1)
    # the same publisher's command again, and an older one of it (sent past CommandPublisher's own check): stale
    for stamp in (5_000, 4_000):
        first._publisher.put(bytes(command_message(Command(stamp, ROOT, {"left_tcp": POSE}, {})).serialize()))
    wait_until(lambda: len(refusals) == 2)
    assert all("not newer" in r for r in refusals) and reader.refused == 2 and len(got) == 1
    # the stamps count per publisher: a second client's own older stamp is taken, it does not block or get blocked
    second.send({"left_tcp": POSE}, stamp_ns=4_000)
    wait_until(lambda: len(got) == 2)
    assert got[1].stamp_ns == 4_000
    with pytest.raises(ValueError, match="not newer"):
        first.send(stamp_ns=5_000)  # the publisher refuses its own non-increasing stamps
    frameless = CommandPublisher(a, "robot", "arms", "")
    frameless.send({"left_tcp": POSE}, stamp_ns=6_000)
    wait_until(lambda: len(refusals) == 3)
    assert "frame" in refusals[2] and len(got) == 2
    first.send(joints={"left_shoulder_1": 0.2}, stamp_ns=7_000)  # refusals do not block what follows
    wait_until(lambda: len(got) == 3)

    # a wall-clock stamp too old (a backlog) or from the future (the clocks disagree): refused
    clock = CommandPublisher(a, "robot", "arms", ROOT)
    clock.send(joints={"left_shoulder_1": 0.2}, stamp_ns=time.time_ns() - 2_000_000_000)
    wait_until(lambda: len(refusals) == 4)
    assert "from now" in refusals[3] and len(got) == 3
    clock.send(joints={"left_shoulder_1": 0.2}, stamp_ns=time.time_ns() + 60_000_000_000)
    wait_until(lambda: len(refusals) == 5)
    assert "from now" in refusals[4] and len(got) == 3
    clock.close()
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


def put_command(session, robot, controller, payload: bytes, type_hash: str, gid: bytes = bytes(16),
                tail: dict | bytes | None = None):
    """A command sample put by hand on the controller's topic, with ROS's 33 bytes and ``tail`` (our object)."""
    from xblick import ros
    from xblick.msg import RobotState
    key = ros.data_key(session.ros.domain, topics.controller_command(robot, controller), RobotState.TYPE, type_hash)
    ros._raw(session).put(key, payload, attachment=ros.encode_attachment(1, time.time_ns(), gid,
                                                                         {"v": 1} if tail is None else tail))


@pytest.mark.parametrize("tail", [b"", b'{"x":1}', b'{"v":true}'], ids=["ros only", "another object", "v true"])
def test_a_command_without_our_object_is_refused(sessions, tail):
    """A command sample with ROS's 33 bytes only (a stock node, ros2 topic pub), or with a rest that is no object of
    ours, is refused (spec 9.9.3): on_refused and refused, nothing taken."""
    from xblick import ros
    from xblick.controller import command_message
    from xblick.msg import RobotState
    a, b = sessions
    got, refusals = [], []
    reader = CommandSubscriber(b, "robot", "arms", got.append, on_refused=refusals.append)
    time.sleep(0.3)
    payload = bytes(command_message(Command(time.time_ns(), ROOT, {}, {"j": 0.1})).serialize())
    put_command(a, "robot", "arms", payload, ros.hash_of(RobotState.TYPE), tail=tail)
    wait_until(lambda: refusals)
    assert "without xblick's part of the attachment" in refusals[0] and got == [] and reader.refused == 1
    reader.close()


def test_a_command_publisher_of_another_type_hash_is_refused_and_the_others_taken(sessions):
    """A publisher of another type hash on the command topic: its commands are refused (on_refused, refused, one
    line), and the reader goes on with the commands of the right publisher (spec 12.8). It stopped before, without
    a word to the controller."""
    a, b = sessions
    got, refusals = [], []
    reader = CommandSubscriber(b, "robot", "arms", got.append, on_refused=refusals.append)
    time.sleep(0.3)
    for _ in range(2):
        put_command(a, "robot", "arms", b"\x00\x01\x00\x00", "RIHS01_" + "0" * 64, gid=bytes(range(16)))
    wait_until(lambda: len(refusals) == 2)
    assert all("another type" in r and "publisher 00010203" in r for r in refusals), refusals
    commands = CommandPublisher(a, "robot", "arms", ROOT)
    commands.send(joints={"left_shoulder_1": 0.1})
    wait_until(lambda: len(got) == 1)
    assert reader.refused == 2 and len(refusals) == 2
    reader.check()
    commands.close()
    reader.close()


def test_a_command_stamp_ahead_from_another_publisher_does_not_block(sessions):
    """The last stamp is kept per publisher (gid): a sample stamped ahead of time by another publisher does not make
    the real client's commands stale."""
    from xblick.controller import command_message
    a, b = sessions
    got, refusals = [], []
    reader = CommandSubscriber(b, "robot", "arms", got.append, on_refused=refusals.append)
    time.sleep(0.3)
    from xblick import ros
    from xblick.msg import RobotState
    ahead = bytes(command_message(Command(time.time_ns() + 200_000_000, ROOT, {}, {"j": 0.0})).serialize())
    put_command(a, "robot", "arms", ahead, ros.hash_of(RobotState.TYPE), gid=bytes(range(16)))
    wait_until(lambda: len(got) == 1)
    commands = CommandPublisher(a, "robot", "arms", ROOT)
    commands.send(joints={"j": 0.1})
    wait_until(lambda: len(got) == 2)
    assert refusals == []
    reader.check()
    commands.close()
    reader.close()


def test_a_command_that_waited_behind_a_slow_callback_is_refused_as_too_old(sessions):
    """The age is checked again right before the callback: a backlog behind a slow callback does not run late."""
    a, b = sessions
    got, refusals = [], []

    def slow(command):
        got.append(command)
        time.sleep(0.4)

    reader = CommandSubscriber(b, "robot", "arms", slow, on_refused=refusals.append, max_age=0.2)
    time.sleep(0.3)
    commands = CommandPublisher(a, "robot", "arms", ROOT)
    for k in range(3):
        commands.send(joints={"j": 0.1 * k})
    wait_until(lambda: len(got) + len(refusals) == 3)
    assert len(got) == 1 and len(refusals) == 2 and all("from now" in r for r in refusals), refusals
    reader.check()
    commands.close()
    reader.close()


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
    assert {v.key: v.value for v in fast[0].values} == {"active": "true", "commands_rejected": "2"}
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
