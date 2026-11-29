"""Topics at run time (docs/project/one-wire-format-spec.md, section 14): one program declares and removes many
publishers and readers while a reader of ours watches ROS's graph; every token appears and goes, and a session that
closes leaves nothing behind. The same with ``ros2 topic list`` of a stock Lyrical install is in
tests/test_ros_lyrical.py (``test_ros2_topic_list_sees_topics_come_and_go``)."""

import time

from test_camera import free_port

from xblick import ros, topics
from xblick.msg import Image, JointState
from xblick.session import open_session

COUNT = 100
WAIT_S = 20.0


def _wait(predicate, what: str):
    end = time.monotonic() + WAIT_S
    while time.monotonic() < end:
        if predicate():
            return
        time.sleep(0.05)
    raise AssertionError(f"not within {WAIT_S:g} s: {what}")


def _topics(graph: ros.Graph, prefix: str) -> set[str]:
    return {t.topic for t in graph.publishers() if t.topic.startswith(prefix)}


def test_many_topics_come_and_go():
    port = free_port()
    with open_session(listen=[f"tcp/127.0.0.1:{port}"], program="run-time-a") as a, \
            open_session(connect=[f"tcp/127.0.0.1:{port}"], program="run-time-b") as b:
        graph = b.ros.graph
        names = [topics.ros_topic("runtime", i, "state") for i in range(COUNT)]
        publishers = [a.ros.node.publisher(n, JointState.TYPE) for n in names]
        readers = [a.ros.node.subscriber(n + "_image", Image.TYPE, lambda payload, sample: None)
                   for n in names[:10]]
        _wait(lambda: _topics(graph, "/runtime/") == set(names), f"{COUNT} publishers in the graph")
        assert all(t.kind == ros.PUBLISHER and t.backends is None for t in graph.publishers()
                   if t.topic.startswith("/runtime/"))
        for p in publishers[:COUNT // 2]:
            p.close()
        _wait(lambda: _topics(graph, "/runtime/") == set(names[COUNT // 2:]), "half of them gone")
        for p in publishers[COUNT // 2:]:
            p.close()
        for r in readers:
            r.close()
        _wait(lambda: not _topics(graph, "/runtime/"), "every one gone")


def test_a_closed_session_leaves_no_token():
    port = free_port()
    with open_session(listen=[f"tcp/127.0.0.1:{port}"], program="run-time-c") as watcher:
        graph = watcher.ros.graph
        other = open_session(connect=[f"tcp/127.0.0.1:{port}"], program="run-time-d")
        for i in range(10):
            other.ros.node.publisher(topics.ros_topic("gone", i), JointState.TYPE)
        _wait(lambda: len(_topics(graph, "/gone/")) == 10, "10 publishers in the graph")
        other.close()
        _wait(lambda: not _topics(graph, "/gone/"), "the closed session's tokens gone")


def _put_raw(session, topic: str, type_name: str, payload: bytes, type_hash: str, tail=None):
    """A sample as a stock node sends it: ROS's attachment, ``tail`` after it, on a key with ``type_hash``."""
    key = ros.data_key(session.ros.domain, topic, type_name, type_hash)
    attachment = ros.encode_attachment(1, time.time_ns(), bytes(16), tail)
    ros._raw(session).put(key, payload, attachment=attachment)


def test_another_type_hash_warns_strict_stops(caplog):
    """Spec 12: another hash is said and decoded; strict and command readers stop at it."""
    from xblick.msg import Header, JointState as JS, Time
    port = free_port()
    payload = bytes(JS(Header(Time(1, 2), "f"), ["a"], [1.0]).serialize())
    other = "RIHS01_" + "0" * 64
    with open_session(listen=[f"tcp/127.0.0.1:{port}"], program="hash-a") as a, \
            open_session(connect=[f"tcp/127.0.0.1:{port}"], program="hash-b") as b:
        got, strict_got = [], []
        b.ros.node.subscriber("/hash/state", JS.TYPE, lambda p, s: got.append(s))
        strict = b.ros.node.subscriber("/hash/state", JS.TYPE, lambda p, s: strict_got.append(s), strict_hash=True)
        time.sleep(1.0)
        _put_raw(a, "/hash/state", JS.TYPE, payload, other)
        _wait(lambda: got and strict.error is not None, "the lax reader's sample and the strict reader's stop")
        assert got[0].foreign and got[0].type_hash == other and not strict_got
        assert other in str(strict.error) and ros.hash_of(JS.TYPE) in str(strict.error)
        assert any("another definition" in r.getMessage() for r in caplog.records)
        # a sample of another hash that does not decode stops the lax reader too (spec 12.5)
        broken = b.ros.node.subscriber("/hash/broken", JS.TYPE, lambda p, s: JS.deserialize(p))
        time.sleep(1.0)
        _put_raw(a, "/hash/broken", JS.TYPE, b"\x00\x01\x00\x00\xff", other)
        _wait(lambda: broken.error is not None, "the reader stopped by a sample that does not decode")
        assert "does not decode" in str(broken.error)


def test_a_command_without_our_part_is_refused():
    """Spec 9.9.3: a command sample with ROS's 33 bytes only is refused with one line, one with our part taken."""
    from xblick.controller import CommandPublisher, CommandSubscriber
    from xblick.msg import RobotState
    port = free_port()
    with open_session(listen=[f"tcp/127.0.0.1:{port}"], program="cmd-a") as a, \
            open_session(connect=[f"tcp/127.0.0.1:{port}"], program="cmd-b") as b:
        taken, refused = [], []
        reader = CommandSubscriber(b, "cmdrobot", "arms", taken.append, on_refused=refused.append)
        try:
            time.sleep(1.0)
            plain = bytes(RobotState().serialize())
            _put_raw(a, "/cmdrobot/controller/arms/command", RobotState.TYPE, plain, ros.hash_of(RobotState.TYPE))
            _wait(lambda: refused, "the refusal")
            assert "without xblick's part of the attachment" in refused[0] and not taken
            from xblick.controller import ControllerPublisher
            state = ControllerPublisher(b, "cmdrobot", "arms", ["time"], [], "base")  # the reader's clock (9.10.7)
            sender = CommandPublisher(a, "cmdrobot", "arms", root_frame="base")
            _wait(lambda: (state.status({}), sender.send(joints={"j": 0.1}), taken)[2], "a command of ours")
            sender.close()
            state.close()
        finally:
            reader.close()
