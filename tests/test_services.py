"""Services, latched topics and actions (services.py, actions.py) between two sessions on loopback; the CDR bytes of
the ROS 2 types they use against ROS 2's layout written out by hand; the xblick service and xblick action commands."""

import struct
import threading
import time
from dataclasses import dataclass, field

import pytest
from test_camera import sessions, wait_until  # noqa: F401 - sessions is a fixture

from xblick import cli
from xblick.actions import ActionClient, ActionServer, ActionTypes, GoalRejected, action_types
from xblick.cdr import CdrError, Reader, Writer
from xblick.msg import (CancelGoalRequest, CancelGoalResponse, CompressedImage, GoalInfo, GoalStatus, GoalStatusArray,
                        Header, Message, PythonMessage, Time, TriggerRequest, TriggerResponse, UUID, from_values,
                        message_type, response_type_of, service_types, to_values)
from xblick.parameters import Parameters, find_nodes, parse_flow
from xblick.services import LatchedPublisher, LatchedSubscriber, ServiceClient, ServiceServer

CDR_LE = b"\x00\x01\x00\x00"
NODE = "unit/services/x"


# ---------------------------------------------------------------------------------------- types of this test


@dataclass
class EchoRequest(PythonMessage):
    """unit_msgs/srv/Echo: ``string text`` -> ``string text, sensor_msgs/CompressedImage image``."""

    TYPE = "unit_msgs/srv/Echo_Request"

    text: str = ""

    def write(self, w: Writer):
        w.string(self.text)

    @classmethod
    def read(cls, r: Reader):
        return cls(r.string())


@dataclass
class EchoResponse(PythonMessage):
    TYPE = "unit_msgs/srv/Echo_Response"

    text: str = ""
    image: CompressedImage = field(default_factory=CompressedImage)

    def write(self, w: Writer):
        w.string(self.text)
        self.image.write(w)

    @classmethod
    def read(cls, r: Reader):
        text = r.string()
        image = CompressedImage.read(r)
        image.data = bytes(image.data)
        return cls(text, image)


@dataclass
class PickGoal:
    object: str = ""
    time_limit: float = 0.0

    def write(self, w: Writer):
        w.string(self.object)
        w.f64(self.time_limit)

    @classmethod
    def read(cls, r: Reader):
        return cls(r.string(), r.f64())


@dataclass
class PickResult:
    reason: str = ""
    steps: int = 0

    def write(self, w: Writer):
        w.string(self.reason)
        w.u32(self.steps)

    @classmethod
    def read(cls, r: Reader):
        return cls(r.string(), r.u32())


@dataclass
class PickFeedback:
    steps: int = 0

    def write(self, w: Writer):
        w.u32(self.steps)

    @classmethod
    def read(cls, r: Reader):
        return cls(r.u32())


PICK = ActionTypes.of("unit_msgs/action/Pick", PickGoal, PickResult, PickFeedback)


def roundtrip(message):
    back = type(message).deserialize(message.serialize())
    assert back == message
    return back


# ------------------------------------------------------------------------------------------------- messages


def test_trigger_bytes_are_ros():
    assert bytes(TriggerRequest().serialize()) == CDR_LE + b"\x00"
    # bool, then (aligned to 4) the string's length with its NUL, the bytes, NUL
    assert bytes(TriggerResponse(True, "ok").serialize()) == (CDR_LE + b"\x01\x00\x00\x00" + struct.pack("<I", 3)
                                                              + b"ok\x00")
    roundtrip(TriggerResponse(False, "no"))


def test_uuid_is_a_fixed_array_and_goal_info_aligns_time():
    request = CancelGoalRequest(GoalInfo(UUID(bytes(range(16))), Time(5, 7)))
    assert bytes(request.serialize()) == CDR_LE + bytes(range(16)) + struct.pack("<iI", 5, 7)
    roundtrip(request)
    with pytest.raises(ValueError):
        UUID(b"\x00" * 15)
    assert UUID().zero and not UUID.new().zero


def test_status_array_and_cancel_response_bytes():
    data = GoalStatusArray([GoalStatus(GoalInfo(UUID(b"\x01" * 16), Time(1, 2)), 4)]).serialize()
    assert bytes(data) == CDR_LE + struct.pack("<I", 1) + b"\x01" * 16 + struct.pack("<iI", 1, 2) + b"\x04"
    roundtrip(GoalStatusArray([GoalStatus(GoalInfo(UUID.new(), Time(1, 2)), s) for s in (1, 2, 6)]))
    response = CancelGoalResponse(CancelGoalResponse.ERROR_GOAL_TERMINATED, [GoalInfo(UUID(b"\x02" * 16), Time(3, 4))])
    # int8, then (aligned to 4) the count, the GoalInfo
    assert bytes(response.serialize()) == (CDR_LE + b"\x03\x00\x00\x00" + struct.pack("<I", 1) + b"\x02" * 16
                                           + struct.pack("<iI", 3, 4))
    roundtrip(response)
    with pytest.raises(CdrError):
        GoalStatus(GoalInfo(), 200).write(Writer())


def test_python_message_names_and_lookup():
    assert CancelGoalRequest.ENCODING == "application/cdr;action_msgs/srv/CancelGoal_Request"
    assert CancelGoalRequest.SCHEMA == "action_msgs/srv/CancelGoal_Request"
    assert service_types("std_srvs/srv/Trigger") == (TriggerRequest, TriggerResponse)
    assert response_type_of(EchoRequest) is EchoResponse
    assert message_type("sensor_msgs/msg/CompressedImage") is CompressedImage
    with pytest.raises(KeyError, match="--types"):
        message_type("nobody_msgs/msg/Nothing")
    with pytest.raises(TypeError, match="protocol table"):
        type("Bad", (PythonMessage,), {"TYPE": "sensor_msgs/msg/Image"})
    with pytest.raises(TypeError, match="protocol table"):
        type("Bad", (Message,), {"TYPE": "unit_msgs/msg/NotThere"})
    with pytest.raises(TypeError, match="defined twice"):
        type("Other", (PythonMessage,), {"TYPE": "std_srvs/srv/Trigger_Request"})


def test_action_types_of_make_ros_messages():
    assert action_types("unit_msgs/action/Pick") is PICK and PICK.goal is PickGoal
    request = PICK.send_goal_request(UUID(b"\x01" * 16), PickGoal("cup", 2.0))
    assert PICK.send_goal_request.ENCODING == "application/cdr;unit_msgs/action/Pick_SendGoal_Request"
    assert bytes(request.serialize()) == (CDR_LE + b"\x01" * 16 + struct.pack("<I", 4) + b"cup\x00"
                                          + struct.pack("<d", 2.0))
    roundtrip(request)
    roundtrip(PICK.send_goal_response(True, Time(1, 2)))
    roundtrip(PICK.get_result_request(UUID.new()))
    roundtrip(PICK.get_result_response(GoalStatus.STATUS_ABORTED, PickResult("lost", 3)))
    assert PICK.get_result_response.deserialize(PICK.get_result_response(-1).serialize()).status == -1
    roundtrip(PICK.feedback_message(UUID.new(), PickFeedback(7)))


def test_values_both_ways():
    values = parse_flow("{text: 'a: b', image: {header: {stamp: {sec: 3}, frame_id: front}, data: ff00}}")
    message = from_values(EchoResponse, values)
    assert message.text == "a: b" and message.image.header.stamp.sec == 3 and message.image.data == b"\xff\x00"
    assert to_values(message)["image"]["data"] == "ff00"
    status = from_values(GoalStatusArray, {"status_list": [{"goal_info": {"goal_id": {"uuid": [1] * 16}},
                                                            "status": 2}]})
    assert status.status_list[0].goal_info.goal_id.uuid == b"\x01" * 16
    assert to_values(CompressedImage(Header(), "jpeg", b"\x00" * 100))["data"] == "<100 bytes>"
    for bad, match in (({"txt": "x"}, "no field txt"), ({"text": 3}, "a string")):
        with pytest.raises(ValueError, match=match):
            from_values(EchoRequest, bad)
    with pytest.raises(ValueError, match="a number"):
        from_values(PickGoal, {"time_limit": "soon"})


# ------------------------------------------------------------------------------------------- on the network


def test_command_and_read_services(sessions):  # noqa: F811
    server, client = sessions
    params = Parameters(server, "x", namespace="unit/services")  # commands find their node through list_parameters
    services = ServiceServer(server, NODE)
    seen = []
    services.add("accept", TriggerRequest, lambda r: seen.append("accept") or TriggerResponse(True, "ok"), command=True)
    services.add("boom", TriggerRequest, lambda r: 1 / 0, command=True)
    services.add("wrong", TriggerRequest, lambda r: EchoResponse("not a trigger"), command=False)

    def deferred(call):
        threading.Timer(0.2, lambda: call.reply(EchoResponse(f"back {call.request.text}"))).start()

    services.add_deferred("echo", EchoRequest, deferred)
    with pytest.raises(ValueError, match="declared already"):
        services.add("echo", EchoRequest, lambda r: None, command=False)
    c = ServiceClient(client, NODE, timeout=3.0)
    assert c.command("accept", TriggerRequest()) == TriggerResponse(True, "ok")
    assert seen == ["accept"]
    with pytest.raises(RuntimeError, match="ZeroDivisionError"):
        c.command("boom", TriggerRequest(), TriggerResponse)
    assert c.read("echo", EchoRequest("hi")).text == "back hi"
    with pytest.raises(RuntimeError, match="answers with unit_msgs/srv/Echo_Response"):
        c.read("wrong", TriggerRequest())
    services.close()
    params.close()


def test_command_without_parameters_is_not_sent(sessions):  # noqa: F811
    server, client = sessions
    services = ServiceServer(server, NODE)
    seen = []
    services.add("accept", TriggerRequest, lambda r: seen.append(1) or TriggerResponse(True), command=True)
    with pytest.raises(TimeoutError, match="whose parameters answer"):
        ServiceClient(client, NODE, timeout=0.5).command("accept", TriggerRequest())
    assert seen == []
    services.close()


def test_latched_topic_reaches_a_late_subscriber(sessions):  # noqa: F811
    server, client = sessions
    publisher = LatchedPublisher(server, f"{NODE}/state", TriggerResponse)
    publisher.publish(TriggerResponse(True, "ready"))
    got = []
    subscriber = LatchedSubscriber(client, f"{NODE}/state", TriggerResponse, got.append)
    wait_until(lambda: got, timeout=5)
    assert got[0].message == "ready"
    publisher.publish(TriggerResponse(True, "running"))
    wait_until(lambda: got[-1].message == "running", timeout=5)
    subscriber.close()
    publisher.close()


def test_action_goal_feedback_result_cancel(sessions):  # noqa: F811
    server, client = sessions
    params = Parameters(server, "x", namespace="unit/services")
    services = ServiceServer(server, NODE)
    goals = {}
    action = ActionServer(services, "pick", PICK,
                          on_goal=lambda gid, goal: goal.object != "no" and goals.setdefault(gid.hex, goal) is not None,
                          on_cancel=lambda gid: True)
    c = ActionClient(client, NODE, "pick", PICK, timeout=3.0)
    feedback, statuses = [], []
    c.on_feedback(feedback.append)
    c.on_status(statuses.append)
    with pytest.raises(GoalRejected):
        c.send_goal(PickGoal("no"))
    goal_id = c.send_goal(PickGoal("cup"))
    assert action.status_of(goal_id) == GoalStatus.STATUS_ACCEPTED
    action.set_executing(goal_id)
    time.sleep(0.3)
    action.publish_feedback(goal_id, PickFeedback(5))
    threading.Timer(0.5, lambda: action.finish(goal_id, GoalStatus.STATUS_SUCCEEDED, PickResult("done", 5))).start()
    status, got = c.result(goal_id, timeout=10, ask_every=0.2)  # held by the server, asked again
    assert status == GoalStatus.STATUS_SUCCEEDED and got == PickResult("done", 5)
    assert c.result(goal_id, timeout=3)[0] == GoalStatus.STATUS_SUCCEEDED  # a late get_result
    with pytest.raises(ValueError, match="ended already"):
        action.finish(goal_id, GoalStatus.STATUS_ABORTED, PickResult())
    assert c.result(UUID.new(), timeout=3)[0] == GoalStatus.STATUS_UNKNOWN
    assert c.cancel(goal_id).return_code == CancelGoalResponse.ERROR_GOAL_TERMINATED
    assert c.cancel(UUID.new()).return_code == CancelGoalResponse.ERROR_UNKNOWN_GOAL_ID
    second = c.send_goal(PickGoal("plate"))
    response = c.cancel()  # every goal
    assert response.return_code == CancelGoalResponse.ERROR_NONE
    assert [g.goal_id for g in response.goals_canceling] == [second]
    assert action.status_of(second) == GoalStatus.STATUS_CANCELING
    wait_until(lambda: feedback and statuses and any(s.goal_info.goal_id == second
                                                     and s.status == GoalStatus.STATUS_CANCELING
                                                     for s in statuses[-1].status_list), timeout=5)
    assert feedback[0].goal_id == goal_id and feedback[0].feedback.steps == 5
    c.close()
    action.close()
    services.close()
    params.close()


def test_cancel_of_a_goal_ended_inside_on_cancel_says_it_was_canceled(sessions):  # noqa: F811
    """Issue #59: on_cancel ends a goal at once (one waiting for its accept, say); the cancel then reports the goal
    as canceling with ERROR_NONE, not ERROR_REJECTED. A goal on_cancel ended otherwise is not reported."""
    server, client = sessions
    params = Parameters(server, "x", namespace="unit/services")
    services = ServiceServer(server, NODE)
    ends = {}

    def on_cancel(gid):
        action.finish(gid, ends.get(gid.hex, GoalStatus.STATUS_CANCELED), PickResult("stopped"))
        return True

    action = ActionServer(services, "pick", PICK, on_goal=lambda gid, goal: True, on_cancel=on_cancel)
    c = ActionClient(client, NODE, "pick", PICK, timeout=3.0)
    goal_id = c.send_goal(PickGoal("cup"))
    response = c.cancel(goal_id)
    assert response.return_code == CancelGoalResponse.ERROR_NONE
    assert [g.goal_id for g in response.goals_canceling] == [goal_id]
    assert c.result(goal_id, timeout=3)[0] == GoalStatus.STATUS_CANCELED
    other = c.send_goal(PickGoal("plate"))
    ends[other.hex] = GoalStatus.STATUS_SUCCEEDED  # ended, but not by the cancel
    response = c.cancel(other)
    assert response.return_code == CancelGoalResponse.ERROR_REJECTED and response.goals_canceling == []
    c.close()
    action.close()
    services.close()
    params.close()


def test_a_command_without_a_target_is_refused(sessions):  # noqa: F811
    """A command query without the xblick_command object naming the node (a plain get, a read) does not run its
    handler, unless the server accepts untargeted commands."""
    server, client = sessions
    seen = []
    handler = lambda r: seen.append(1) or TriggerResponse(True)  # noqa: E731
    strict = ServiceServer(server, NODE)
    strict.add("accept", TriggerRequest, handler, command=True)
    with pytest.raises(RuntimeError, match="xblick_command"):  # 0.6: CommandQuery refuses it on receipt
        ServiceClient(client, NODE, timeout=1.0).read("accept", TriggerRequest())
    plain = client.get(f"{NODE}/accept", payload=bytes(TriggerRequest().serialize()), timeout=2.0)
    errors = [r.err.payload.to_string() for r in plain if r.err is not None]
    assert errors and "xblick_command" in errors[0]
    assert seen == []
    strict.close()
    loose = ServiceServer(server, NODE, accept_untargeted=True)
    loose.add("accept", TriggerRequest, handler, command=True)
    assert ServiceClient(client, NODE, timeout=2.0).read("accept", TriggerRequest()).success
    assert seen == [1]
    loose.close()


def test_cancel_after_interrupt_also_before_the_accept(sessions):  # noqa: F811
    """xblick action send_goal's Ctrl-C: the cancel goes with the goal's id, also when the goal's accept was not
    seen; a goal the node never knows ends the wait after the timeout."""
    server, client = sessions
    params = Parameters(server, "x", namespace="unit/services")
    services = ServiceServer(server, NODE)

    def on_cancel(gid):
        threading.Timer(0.2, lambda: action.finish(gid, GoalStatus.STATUS_CANCELED, PickResult("stopped"))).start()
        return True

    action = ActionServer(services, "pick", PICK, on_goal=lambda gid, goal: True, on_cancel=on_cancel)
    c = ActionClient(client, NODE, "pick", PICK, timeout=3.0)
    goal_id = UUID.new()
    c.send_goal(PickGoal("cup"), goal_id=goal_id)  # its answer stands for one the interrupt did not wait for
    status, result = cli._cancel_after_interrupt(c, goal_id, 3.0)
    assert status == GoalStatus.STATUS_CANCELED and result.reason == "stopped"
    started = time.monotonic()
    assert cli._cancel_after_interrupt(c, UUID.new(), 0.5) is None
    assert time.monotonic() - started < 5
    c.close()
    action.close()
    services.close()
    params.close()


def test_xblick_service_call_and_action_send_goal(capsys):
    from test_camera import free_port

    from xblick.session import close as close_session
    from xblick.session import open_session

    port = free_port()
    a = open_session(listen=[f"127.0.0.1:{port}"])
    params = Parameters(a, "x", namespace="unit/services")
    services = ServiceServer(a, NODE)
    services.add("complete", TriggerRequest, lambda r: TriggerResponse(True, "done"), command=True)
    services.add("echo", EchoRequest, lambda r: EchoResponse(r.text), command=False)

    def on_goal(goal_id, goal):
        def run():
            action.set_executing(goal_id)
            time.sleep(0.5)
            action.publish_feedback(goal_id, PickFeedback(1))
            time.sleep(0.3)
            action.finish(goal_id, GoalStatus.STATUS_SUCCEEDED, PickResult(f"picked {goal.object}", 2))
        threading.Thread(target=run, daemon=True).start()
        return True

    action = ActionServer(services, "pick", PICK, on_goal, on_cancel=lambda gid: True)
    connect = ["--connect", f"127.0.0.1:{port}", "--listen", "127.0.0.1:0", "--timeout", "5"]
    b = open_session(connect=[f"127.0.0.1:{port}"], listen=["127.0.0.1:0"])  # find_nodes leaves out its own session
    wait_until(lambda: "unit/services/x" in find_nodes(b, 0.3), timeout=10)
    close_session(b)
    assert cli.main(["service", "call", f"{NODE}/complete", "std_srvs/srv/Trigger", *connect]) == 0
    out = capsys.readouterr().out
    assert "response:\n  success: true\n  message: done" in out
    assert cli.main(["service", "call", f"{NODE}/echo", "unit_msgs/srv/Echo", "{text: hello}", "--read",
                     *connect]) == 0
    assert "text: hello" in capsys.readouterr().out
    with pytest.raises(SystemExit, match="no field txt"):
        cli.main(["service", "call", f"{NODE}/echo", "unit_msgs/srv/Echo", "{txt: hello}", *connect])
    with pytest.raises(SystemExit, match="nobody_msgs/srv/X"):
        cli.main(["service", "call", f"{NODE}/echo", "nobody_msgs/srv/X", *connect])
    assert cli.main(["action", "send_goal", f"{NODE}/pick", "unit_msgs/action/Pick", "{object: cup}", "-f",
                     *connect]) == 0
    out = capsys.readouterr().out
    assert "Goal accepted with ID:" in out and "Feedback:\n  steps: 1" in out
    assert "reason: picked cup" in out and "Goal finished with status: SUCCEEDED" in out
    action.close()
    services.close()
    params.close()
    close_session(a)
