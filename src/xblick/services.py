"""A node's own services and latched topics, as ROS 2 has them: a service answers a request with a response (both
messages in CDR), a latched topic gives its last sample to a subscriber that starts later (ROS's transient-local
durability). docs/guides/services-and-actions.md shows their use; actions.py builds ROS 2's actions on them.

    services = ServiceServer(session, "robot/policy")            # the node <namespace>/<name>
    services.add("complete", TriggerRequest, lambda request: TriggerResponse(True, "done"), command=True)
    client = ServiceClient(session, "robot/policy")
    client.command("complete", TriggerRequest())                 # -> TriggerResponse(success=True, message='done')

Keys and rules:

* A service ``<node>/<name>`` is a queryable on a key of ours (not a ROS service: ROS 2's tools do not see it yet).
  The query's payload is the request in CDR, the reply's payload the response. An error reply carries the reason as
  text.
* A *read* changes nothing: its client asks again while nothing answers (``session.ask``) and takes exactly one
  answer. A *command* may change something: its client sends it once (``session.command``), after a read of the
  node's ``list_parameters`` (a ROS service ``/<node>/list_parameters``) had exactly one answer, to that node with a
  deadline. The server
  checks node and deadline (``session.CommandQuery``) and names itself in each reply (``session.answer_attachment``).
  A node with command services therefore also offers parameters (``xblick.parameters.Parameters``), as each
  xblick node does.
* A latched topic ``<key>`` is published on change and answered on request: a queryable on the same key gives the last
  sample to a subscriber that starts later (as xblick's ``StaticTransformPublisher``).

Python only: the C++ library has no generic services. A ROS mode maps these keys to rmw_zenoh's; the data are ROS 2's
and stay as they are.
"""

from __future__ import annotations

import logging
import threading
import time
from collections.abc import Callable

import zenoh

from . import _core, ros, topics
from .msg import ListParametersRequest, Message, response_type_of
from .session import (ASK_PERIOD, INVALID_COMMAND, READ_OBJECT, CommandQuery, CommandRefused, answer_attachment, ask,
                      close_at_exit, command, command_clock_ns, count, forget_at_exit, node_id, refuse, replies,
                      target_of, timed_out)

log = logging.getLogger(__name__)
LIST_PARAMETERS_TYPE = "rcl_interfaces/srv/ListParameters"  # 0.6: parameters are ROS services
P = _core.protocol
SERVE_PERIOD_S = 0.01  # how often the services look for queries (as xblick.parameters): a call waits at most this longer
_CLOSED = object()  # _next: a queryable's channel closed with its session


# ------------------------------------------------------------------------------------------------------ services


class Call:
    """One service call as the server got it: ``request``, ``reply(response)`` and ``fail(text)``, each answers once.
    A deferred service keeps the call and answers later, from any thread."""

    def __init__(self, query: zenoh.Query, request, zid: str, checked=()):
        self.query, self.request = query, request
        self._zid, self._checked = zid, list(checked)
        self._lock = threading.Lock()
        self.answered = False

    def _first(self) -> bool:
        with self._lock:
            first, self.answered = not self.answered, True
            return first

    def reply(self, response: Message):
        if not self._first():
            return
        try:
            self.query.reply(self.query.key_expr, bytes(response.serialize()), encoding=type(response).ENCODING,
                             attachment=answer_attachment(self._zid, self._checked))
        except zenoh.ZError as error:  # the caller gave up meanwhile (its query ended): nobody to answer
            log.debug(f"{self.query.key_expr}: reply not delivered: {error}")
        finally:
            self.query.drop()

    def fail(self, text: str):
        if not self._first():
            return
        try:
            self.query.reply_err(text)
        except zenoh.ZError as error:
            log.debug(f"{self.query.key_expr}: error reply not delivered: {error}")
        finally:
            self.query.drop()


class ServiceServer:
    """The services of one node ``node_key`` (``<namespace>/<name>``), answered by a thread of its own.

    ``add(name, request_type, handler, command=...)``: ``handler(request)`` returns the response. A command is checked
    for its node on receipt and for its deadline just before the handler runs. ``add_deferred(name, request_type,
    handler)``: a read whose ``handler(call)`` answers later with ``call.reply`` (an action's get_result). An exception
    in a handler becomes the error reply ``<key>: <type>: <text>``; no input ends the serving thread.

    A command without a target (no ``xblick_command`` object naming the node: a plain ``z.get``, a read such as
    ``xblick service call --read``, a sender without the parameters read) is refused as INVALID_COMMAND before its
    handler runs, unless ``accept_untargeted``; such a command has neither its node nor its deadline checked, and a
    read is asked again while nothing answers, so a slow handler would run it twice.

    One thread answers every service of the node, one query after the other: a handler that takes long delays every
    other service of the node, a stop among them, and get_result's answers. Handlers return at once and leave long
    work to a thread of their own (as ActionServer's on_goal does)."""

    def __init__(self, session: zenoh.Session, node_key: str, accept_untargeted: bool = False):
        self.session = session
        self.accept_untargeted = accept_untargeted
        self.key = topics.check_name(node_key.strip("/"))
        self.zid = node_id(session)
        self._services: dict[str, tuple] = {}  # name -> (queryable, request_type, handler, command, deferred)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        # a daemon thread reads the queryables' channels: a callback would run in Zenoh's own thread, which is no
        # daemon (as xblick.parameters)
        self._thread = threading.Thread(target=self._serve, name=f"services {self.key}", daemon=True)
        self._thread.start()
        close_at_exit(self, f"the services of {self.key}")

    def _add(self, name: str, request_type, handler: Callable, command: bool, deferred: bool):
        key = topics.check_name(f"{self.key}/{name}")
        with self._lock:
            if name in self._services:
                raise ValueError(f"{key} is declared already")
            self._services[name] = (self.session.declare_queryable(key), request_type, handler, command, deferred)

    def add(self, name: str, request_type: type, handler: Callable, command: bool):
        """The service ``<node>/<name>``. ``command``: True when it may change something (module docstring)."""
        self._add(name, request_type, handler, command, deferred=False)

    def add_deferred(self, name: str, request_type: type, handler: Callable):
        """A read answered later: ``handler(call)`` keeps ``call`` and calls ``call.reply`` when it can."""
        self._add(name, request_type, handler, command=False, deferred=True)

    def _serve(self):
        while not self._stop.is_set():
            with self._lock:
                services = list(self._services.items())
            for name, (queryable, request_type, handler, is_command, deferred) in services:
                while (query := _next(queryable)) is not None:
                    if query is _CLOSED:
                        return
                    self._answer(name, query, request_type, handler, is_command, deferred)
            self._stop.wait(SERVE_PERIOD_S)

    def _answer(self, name: str, query: zenoh.Query, request_type, handler, is_command: bool, deferred: bool):
        key = f"{self.key}/{name}"
        received = None
        try:
            if is_command:
                received = CommandQuery(query, self.zid, key, ros_head=False, command=not self.accept_untargeted)
                received.check_node()
                if received.node is None and not self.accept_untargeted:
                    raise CommandRefused(INVALID_COMMAND, f"{key}: not executed: a command without a target (no "
                                                          "xblick_command object naming the node); a read cannot "
                                                          "call it")
            payload = query.payload
            request = request_type.deserialize(payload.to_bytes()) if payload is not None else request_type()
            if deferred:
                handler(Call(query, request, self.zid))
                return
            if received is not None:
                received.check_deadline()
            response = handler(request)
        except CommandRefused as refused:
            log.warning(str(refused))
            refuse(query, refused)
            query.drop()
            return
        except Exception as error:  # noqa: BLE001 - the caller gets the reason
            log.exception(f"{key} failed")
            Call(query, None, self.zid).fail(f"{key}: {type(error).__name__}: {error}")
            return
        Call(query, request, self.zid, received.checked if received is not None else ()).reply(response)

    def close(self):
        """Ends the services (again: nothing). Without it they end when the program ends (session.close_at_exit)."""
        forget_at_exit(self)
        self._stop.set()
        self._thread.join(timeout=2.0)
        with self._lock:
            for queryable, *_ in self._services.values():
                try:
                    queryable.undeclare()
                except zenoh.ZError:  # its session closed first
                    pass
            self._services.clear()


def _next(queryable):
    """The queryable's next query, None for none now, _CLOSED when its session closed (as Parameters._next)."""
    try:
        return queryable.try_recv()
    except zenoh.ZError as error:
        if "closed" in str(error):
            return _CLOSED
        raise


class ServiceClient:
    """Calls of another node's services (``node_key``: its ``<namespace>/<name>``). ``response_type`` None: the
    ``..._Response`` of the request's ``..._Request`` type (msg.response_type_of).

    ``read``: asked again while nothing answers, exactly one answer; TimeoutError without one, RuntimeError with the
    server's error text or when several nodes answer. ``command``: sent once, as module docstring says; it raises as
    ``session.command`` (NotReached, NoAnswer, Expired, ...) and RuntimeError with the server's error text."""

    def __init__(self, session: zenoh.Session, node_key: str, timeout: float = 2.0):
        self.session = session
        self.key = topics.check_name(node_key.strip("/"))
        self.timeout = timeout
        self._lister = None  # the ROS client of the node's list_parameters, made by the first command

    def read(self, name: str, request: Message, response_type: type | None = None, timeout: float | None = None):
        key = f"{self.key}/{name}"
        timeout = self.timeout if timeout is None else timeout
        response_type = response_type or response_type_of(type(request))
        answers = ask(self.session, key, timeout, payload=bytes(request.serialize()))
        errors = [r.err.payload.to_string() for r in answers if r.err is not None and not timed_out(r)]
        if errors:
            raise RuntimeError(errors[0])
        ok = [r.ok for r in answers if r.ok is not None]
        if not ok:
            raise TimeoutError(f"no answer from {key} within {timeout:g} s")
        if len(ok) > 1:
            raise RuntimeError(f"{len(ok)} nodes answer {key}: one name, one node")
        return decode(ok[0], response_type, key)

    def command(self, name: str, request: Message, response_type: type | None = None, timeout: float | None = None):
        key = f"{self.key}/{name}"
        timeout = self.timeout if timeout is None else timeout
        response_type = response_type or response_type_of(type(request))
        try:
            to = self._target(timeout)
        except RuntimeError as error:
            raise RuntimeError(f"{error} (the command {key})") from None
        except TimeoutError as error:
            raise type(error)(f"{error} (the command {key}: it goes to a node whose parameters answer)") from None
        ok = command(self.session, key, timeout, to, payload=bytes(request.serialize()))
        return decode(ok[0], response_type, key)

    def _target(self, timeout: float):
        """The node a command goes to: the one ROS node ``/<node>`` whose list_parameters answered (as
        parameters.ParameterClient's sets), with the deadline its answer allows."""
        if self._lister is None:
            self._lister = ros.of(self.session).node.client(topics.topic(f"{self.key}/{P.LIST_PARAMETERS}"),
                                                            LIST_PARAMETERS_TYPE)
        request = bytes(ListParametersRequest([], 0).serialize())
        end = time.monotonic() + timeout
        while True:
            answers = replies(self.session, self._lister.key, max(end - time.monotonic(), 0.01),
                              **self._lister.request_options(request, READ_OBJECT))
            if answers or time.monotonic() >= end:
                break
            time.sleep(min(ASK_PERIOD, max(0.0, end - time.monotonic())))
        answered = command_clock_ns()
        (sample,) = count(answers, self._lister.topic)
        return target_of(sample, answered, ros_head=True)

    def close(self):
        if self._lister is not None:
            self._lister.close()
            self._lister = None


def decode(sample, message_type: type, key: str):
    """The message of a reply or a sample. RuntimeError when its encoding names another CDR type (the two sides
    disagree on the service's type); an encoding without a type is taken as it is."""
    encoding = str(sample.encoding)
    if encoding.startswith("application/cdr;") and encoding != message_type.ENCODING:
        raise RuntimeError(f"{key} answers with {encoding.partition(';')[2]}, not {message_type.SCHEMA}")
    return message_type.deserialize(sample.payload.to_bytes())


# ------------------------------------------------------------------------------------------------ latched topics


class LatchedPublisher:
    """A topic whose last sample a later subscriber gets on request (ROS's transient-local durability): ``publish``
    puts it, a queryable on the same key answers with it."""

    def __init__(self, session: zenoh.Session, key: str, message_type: type):
        self.key = topics.check_name(key.strip("/"))
        self._encoding = message_type.ENCODING
        self._payload: bytes | None = None
        self._lock = threading.Lock()
        # the queryable first: a subscriber that starts after the first put asks for it
        self._queryable = session.declare_queryable(self.key, self._answer)
        self._publisher = session.declare_publisher(self.key, encoding=self._encoding)

    def publish(self, message: Message):
        payload = bytes(message.serialize())
        with self._lock:
            self._payload = payload
            self._publisher.put(payload)  # under the lock: the queryable never answers with an older sample

    def _answer(self, query: zenoh.Query):
        with self._lock:
            payload = self._payload
        if payload is not None:
            query.reply(self.key, payload, encoding=self._encoding)

    def close(self):
        for declared in (self._queryable, self._publisher):
            try:
                declared.undeclare()
            except zenoh.ZError:  # its session closed first
                pass


class LatchedSubscriber:
    """``callback(message)`` with a latched topic's last sample and each later one. A thread of its own asks for the
    last sample at the start, until an answer comes or ``timeout`` passed, and drops that answer when a newer sample
    came meanwhile. The callback runs in Zenoh's thread or in that one; an error in decoding or in the callback is
    logged."""

    def __init__(self, session: zenoh.Session, key: str, message_type: type, callback: Callable,
                 timeout: float = 10.0):
        self.key = topics.check_name(key.strip("/"))
        self._type, self._callback = message_type, callback
        self._closed = threading.Event()
        self._lock = threading.Lock()
        self._live = False  # a sample came on the topic: a later answer to the start's query is older
        self._subscriber = session.declare_subscriber(self.key, self._on_sample)
        self._asker = threading.Thread(target=self._ask, args=(session, timeout), daemon=True,
                                       name=f"latched {self.key}")
        self._asker.start()

    def _on_sample(self, sample):
        with self._lock:
            self._live = True
        self._deliver(sample.payload)

    def _ask(self, session, timeout: float):
        end = time.monotonic() + timeout
        while not self._closed.is_set() and time.monotonic() < end:
            got = [r.ok for r in replies(session, self.key, min(0.5, max(0.01, end - time.monotonic())))
                   if r.ok is not None]
            if got:
                with self._lock:
                    live = self._live
                if not live:
                    for sample in got:
                        self._deliver(sample.payload)
                return
            self._closed.wait(0.1)

    def _deliver(self, payload):
        try:
            self._callback(self._type.deserialize(payload.to_bytes()))
        except Exception:  # noqa: BLE001 - a broken sample or callback must not end Zenoh's thread
            log.exception(f"{self.key}: sample not delivered")

    def close(self):
        self._closed.set()
        try:
            self._subscriber.undeclare()
        except zenoh.ZError:  # its session closed first
            pass
        self._asker.join(timeout=2.0)
