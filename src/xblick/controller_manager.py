"""A robot's controller manager as ROS 2 services ``/<robot>/controller_manager/<service>`` (spec 9.7), as ROS 2's
controller_manager: list the controllers, activate and deactivate them, delete them, and, with Durchblick's own services,
create one from a type and a JSON config, read back the config it runs with and read a config file of the robot. The
robot's software, or a bridge to it, serves it.

::

    manager = ControllerManager(session, "robot")
    config = manager.config_file("Impedance", "robot")        # the robot's file, as a dict
    config["zenoh"]["key"] = "robot/controller/arms"
    manager.create("teleop_arms", "Impedance", config)         # inactive; RuntimeError with the reason if refused
    assert manager.config("teleop_arms") == config               # what it runs with (numbers within float32)
    manager.switch(activate=["teleop_arms"])                     # STRICT: all or nothing; waits until active
    ...
    manager.switch(deactivate=["teleop_arms"])
    manager.unload("teleop_arms")

A read (list, config, config_file) raises TimeoutError when nobody answers and RuntimeError when several managers
answer. Before a command (create, switch, unload, torque step), a read of the same node must have exactly one answer
and no "Timeout" reply, else the command is not sent (RuntimeError, or TimeoutError when none answered). This
is a best-effort check that catches two nodes that both answer the read. A second node that does not answer the read
(hung, dropping queries), that appears between the read and the command, or that serves a broad key expression still
gets the command. For a torque step the read counts the controller's parameter servers, not its torque_step servers.
Then the command is sent once (session.command), to the node that answered the read (session.one_node): NotReached
(a TimeoutError) when no manager became known, nothing sent; RuntimeError with the manager's reason when it refuses;
Expired when the manager refused it as past its deadline (not executed); NoAnswer (no TimeoutError) when it went out
and no answer came, and it was not sent again; PartlyAnswered (a NoAnswer) when one answered and another got it and
did not answer in time.

Time of a command, at the worst (Zenoh not ending a query by its timeout; session.collect's deadline): the read with
the manager's ``timeout`` T (up to T + max(0.5, T) + 1 s), then ask_once with the command's timeout C (up to C for the
manager to become known, then up to C + max(0.5, C) + 1 s for the reply). ``switch()`` with the defaults (T = 2 s,
C = 2 + 5 s): up to 5 s + 7 s + 15 s = 27 s; a few ms when the manager answers at once. A manager whose read takes
longer than T gets nothing ("not sent"); before 0.5.2 the command went out. This fails safe.

Node and deadline: when the read's answer names its session and its clock (``session.answer_attachment``), the
command names that node and carries a deadline, the time the caller stops waiting. Only a manager or controller
whose own code checks them refuses a command meant for another node or one past its deadline, and a request without
our command object (a stock ROS client such as ``ros2 control switch_controllers`` or ``ros2 service call``, spec
9.9.3); no manager or torque-step server in this repository does, they belong to the robot's software. Such a
server builds ``session.CommandQuery(query, zid, service)`` (C++ ``xblick::CommandQuery(query, zid, service)``) for
each request: its defaults (``ros_head`` and ``command`` on) are a command service's, so do not pass
``command=False``, which executes a stock client's request. It calls ``check_node()`` on receipt and
``check_deadline()`` right before the effect, answers with ``session.answer_attachment`` and refuses with
``session.refuse``; it replies and drops the query at once. Any other receiver executes the command as before: when
it gets it, also after the caller gave up (NoAnswer). The caller cannot tell which before it has an answer
(``ControllerManager.last_checked`` afterwards). An error reply while another node still holds the query is
PartlyAnswered: another node may still execute the command. Check the robot's state before acting on a NoAnswer.
"""

from __future__ import annotations

import json
import time

import zenoh

from . import _core, ros, topics
from .msg import (
    CreateControllerRequest,
    CreateControllerResponse,
    Duration,
    GetConfigFileRequest,
    GetConfigFileResponse,
    GetControllerConfigRequest,
    GetControllerConfigResponse,
    ListControllersRequest,
    ListControllersResponse,
    SwitchControllerRequest,
    SwitchControllerResponse,
    TorqueStepRequest,
    TorqueStepResponse,
    UnloadControllerRequest,
    UnloadControllerResponse,
)
from .session import ASK_PERIOD, READ_OBJECT, CommandTarget, checked, command, command_clock_ns, count, replies, target_of, timed_out

P = _core.protocol

STATES = ("unconfigured", "inactive", "active", "finalized")
# the ROS service types of the services (spec 9.7, 9.9: ROS services on ROS's keys)
SERVICE_TYPES = {P.LIST_CONTROLLERS: "controller_manager_msgs/srv/ListControllers",
                 P.SWITCH_CONTROLLER: "controller_manager_msgs/srv/SwitchController",
                 P.UNLOAD_CONTROLLER: "controller_manager_msgs/srv/UnloadController",
                 P.CREATE_CONTROLLER: "xblick_msgs/srv/CreateController",
                 P.GET_CONTROLLER_CONFIG: "xblick_msgs/srv/GetControllerConfig",
                 P.GET_CONFIG_FILE: "xblick_msgs/srv/GetConfigFile",
                 P.TORQUE_STEP: "xblick_msgs/srv/TorqueStep",
                 P.LIST_PARAMETERS: "rcl_interfaces/srv/ListParameters"}


def _client(session, name: str, service: str) -> ros.RosClient:
    """A ROS client of the service ``/<name>/<service>``."""
    return ros.of(session).node.client(f"{topics.topic(name)}/{service}", SERVICE_TYPES[service])


def _ask(session, client: ros.RosClient, request, timeout: float) -> list:
    """A read: one request (its own sequence number) after the other until a reply came or ``timeout`` passed."""
    end = time.monotonic() + timeout
    while True:
        answers = replies(session, client.key, max(end - time.monotonic(), 0.01),
                          **client.request_options(request.serialize(), READ_OBJECT))
        if answers or time.monotonic() >= end:
            return answers
        time.sleep(min(ASK_PERIOD, max(0.0, end - time.monotonic())))


def _read(session, client: ros.RosClient, request, response_type, timeout: float):
    """A request that only reads, asked again while nothing answers; exactly one answer."""
    answers = _ask(session, client, request, timeout)
    errors = [reply.err.payload.to_string() for reply in answers if reply.err is not None and not timed_out(reply)]
    if errors:
        raise RuntimeError(errors[0])
    ok = [reply.ok for reply in answers if reply.ok is not None]
    if not ok:
        raise TimeoutError(f"no answer from {client.topic} within {timeout:g} s")
    if len(ok) > 1:
        raise RuntimeError(f"{len(ok)} nodes answer {client.topic}: one robot, one controller manager")
    return response_type.deserialize(ok[0].payload.to_bytes())


def _command(session, client: ros.RosClient, request, response_type, timeout: float, to: CommandTarget | None):
    """A command, sent once to ``to`` (session.command, our command object after ROS's 33 bytes); its one answer and
    whether its node checked node and deadline (session.checked)."""
    ok = command(session, client.key, timeout, to, client, payload=bytes(request.serialize()))
    return response_type.deserialize(ok[0].payload.to_bytes()), checked(ok[0], to, ros_head=True)


def _count(session, reader: ros.RosClient, request, timeout: float, what: str) -> CommandTarget | None:
    """The best-effort check before a command: the read ``reader`` of the same node must have exactly one answer and
    no "Timeout" reply, else nothing is sent. The command's target: the node that answered (None when its answer
    names none)."""
    try:
        answers = _ask(session, reader, request, timeout)
        answered = command_clock_ns()
        (sample,) = count(answers, reader.topic)
        return target_of(sample, answered, ros_head=True)
    except RuntimeError as error:
        raise RuntimeError(f"{error} (the command {what})") from None
    except TimeoutError as error:
        raise TimeoutError(f"{error} (the command {what})") from None


class ControllerManager:
    """The controller manager of the robot ``robot`` (its Durchblick namespace, e.g. robot). ``last_checked``: the
    manager said that it checked node and deadline before executing the last command (session.checked)."""

    def __init__(self, session, robot: str, timeout: float = 5.0):
        self.key = f"{topics.check_name(robot.strip('/'))}/{P.CONTROLLER_MANAGER}"
        self.timeout = timeout
        self.last_checked = False
        self._session = session
        self._clients: dict[str, ros.RosClient] = {}

    def _client(self, service: str) -> ros.RosClient:
        if service not in self._clients:
            self._clients[service] = _client(self._session, self.key, service)
        return self._clients[service]

    def _call(self, service: str, request, response_type, timeout: float | None = None, read: bool = False):
        timeout = self.timeout if timeout is None else timeout
        if read:
            return _read(self._session, self._client(service), request, response_type, timeout)
        # one manager, as far as a read shows (two would both execute it): its list_controllers has one answer
        self.last_checked = False
        client = self._client(service)
        to = _count(self._session, self._client(P.LIST_CONTROLLERS), ListControllersRequest(), self.timeout,
                    client.topic)
        response, self.last_checked = _command(self._session, client, request, response_type, timeout, to)
        return response

    def close(self):
        """Its ROS clients closed."""
        for client in self._clients.values():
            client.close()
        self._clients = {}

    def list(self) -> list:
        """Every controller (controller_manager_msgs ControllerState: name, state, type, ...)."""
        return self._call(P.LIST_CONTROLLERS, ListControllersRequest(), ListControllersResponse, read=True).controller

    def states(self) -> dict:
        """Name -> state (inactive, active) of every controller."""
        return {c.name: c.state for c in self.list()}

    def create(self, name: str, type: str, config: dict, timeout: float = 15.0):
        """Create the controller ``name`` of the class ``type`` from ``config``, inactive. RuntimeError with the
        reason when the manager refuses it (an existing name, an unknown type, a config the controller rejects)."""
        response = self._call(P.CREATE_CONTROLLER, CreateControllerRequest(name, type, json.dumps(config)),
                              CreateControllerResponse, timeout)
        if not response.ok:
            raise RuntimeError(f"controller {name} ({type}) not created: {response.message}")

    def config(self, name: str) -> dict:
        """The config the controller ``name`` runs with."""
        response = self._call(P.GET_CONTROLLER_CONFIG, GetControllerConfigRequest(name), GetControllerConfigResponse,
                              read=True)
        if not response.ok:
            raise RuntimeError(f"no config of controller {name}: {response.message}")
        return json.loads(response.config)

    def config_file(self, type: str, name: str) -> dict:
        """The robot's config file ``<type>/<name>``."""
        response = self._call(P.GET_CONFIG_FILE, GetConfigFileRequest(type, name), GetConfigFileResponse, read=True)
        if not response.ok:
            raise RuntimeError(f"no config file {type}/{name}: {response.message}")
        return json.loads(response.config)

    def switch(self, activate=(), deactivate=(), strict: bool = True, timeout: float = 5.0) -> str:
        """Deactivate ``deactivate``, then activate ``activate``, and wait up to ``timeout`` s for the states. STRICT
        (default): all or nothing; else BEST_EFFORT. Returns the manager's message; RuntimeError when not ok."""
        request = SwitchControllerRequest(list(activate), list(deactivate),
                                          SwitchControllerRequest.STRICT if strict else SwitchControllerRequest.BEST_EFFORT,
                                          False, Duration.from_seconds(timeout))
        response = self._call(P.SWITCH_CONTROLLER, request, SwitchControllerResponse, timeout + self.timeout)
        if not response.ok:
            raise RuntimeError(f"switch refused: {response.message}")
        return response.message

    def unload(self, name: str):
        """Delete the inactive controller ``name``. RuntimeError when it is active or unknown."""
        if not self._call(P.UNLOAD_CONTROLLER, UnloadControllerRequest(name), UnloadControllerResponse).ok:
            raise RuntimeError(f"controller {name} not unloaded (active, or unknown)")


def torque_step(session: zenoh.Session, key: str, joint: str, torque: float, duration: float,
                timeout: float = 2.0) -> None:
    """A controller's bring-up torque step (its service ``<key>/torque_step``; key: ``<robot>/controller/<topic>``):
    ``torque`` [Nm] on ``joint`` for ``duration`` [s]. RuntimeError with the reason when it refuses.

    Not sent unless exactly one controller answers a read of its parameters (``<key>/list_parameters``; every
    controller offers parameters) and none answers it late. Best effort: the read counts the controller's parameter
    servers, not its torque_step servers, so a second torque_step server without parameters (an older bridge), one
    that drops the read, or one that starts after it still gets the step (a torque_step server that checks the node,
    ``session.CommandQuery``, refuses it when it runs in another session than the one that answered the read).
    ``timeout`` [s]: how long to wait for the controller to become known and then for its answer; the step's deadline
    (module docstring) is the end of that answer's wait. Expired: refused as past its deadline, not executed.
    NoAnswer: sent once, no answer within ``timeout``; it may still be executed unless the torque_step server checks
    the deadline, which this program cannot tell (a controller's parameters that answer the read with the attachment
    do not make its torque_step server check), and it was not sent again."""
    from .msg import ListParametersRequest

    key = topics.check_name(key.strip('/'))
    reader, step = _client(session, key, P.LIST_PARAMETERS), _client(session, key, P.TORQUE_STEP)
    try:
        to = _count(session, reader, ListParametersRequest([], 0), timeout, step.topic)
        response, _ = _command(session, step, TorqueStepRequest(joint, float(torque), float(duration)),
                               TorqueStepResponse, timeout, to)
    finally:
        reader.close()
        step.close()
    if not response.ok:
        raise RuntimeError(f"torque step refused: {response.message}")
