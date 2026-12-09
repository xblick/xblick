# Services and actions

This page shows how a node offers services, latched topics and actions of its own, and how a program or the
`xblick` command uses them. They follow ROS 2: a service answers one request with one response, a latched topic gives
its last sample to a subscriber that starts later, and an action runs a goal with feedback and a result. The modules
are `xblick.services` and `xblick.actions`. They exist in Python only.

## Message types

A service, a latched topic and an action carry ROS 2 messages in CDR. The types that Durchblick's C++ core knows
derive from `xblick.msg.Message`. A type of your own derives from `xblick.msg.PythonMessage`. Write it as a dataclass
with the fields of its ROS definition, in that order, and with `write` and `read` from `xblick.cdr`:

```python
from dataclasses import dataclass

from xblick.cdr import Reader, Writer
from xblick.msg import PythonMessage


@dataclass
class CompleteRequest(PythonMessage):
    """my_msgs/srv/Complete: string reason -> bool success, string message"""

    TYPE = "my_msgs/srv/Complete_Request"

    reason: str = ""

    def write(self, w: Writer):
        w.string(self.reason)

    @classmethod
    def read(cls, r: Reader):
        return cls(r.string())
```

The name follows ROS 2: `<package>/msg/<Name>` for a message, `<package>/srv/<Name>_Request` and `_Response` for a
service. `xblick.msg` has the ROS types that services and actions need: `TriggerRequest` and `TriggerResponse`
(std_srvs/Trigger), `UUID`, `GoalInfo`, `GoalStatus`, `GoalStatusArray`, `CancelGoalRequest` and
`CancelGoalResponse` (action_msgs).

## Offer a service

A service is either a read or a command. A read changes nothing, so its caller may ask again until an answer comes.
A command may change something, so its caller sends it once. The caller first reads the node's parameters and sends
the command only when exactly one node answered. The node then checks that the command is meant for it and that its
deadline has not passed ([Node and deadline](../reference/python-api.md#node-and-deadline)). A node with commands
therefore also offers parameters.

```python
from xblick.msg import TriggerRequest, TriggerResponse
from xblick.parameters import Parameters
from xblick.services import ServiceServer

params = Parameters(session, "policy", namespace="robot")
services = ServiceServer(session, "robot/policy")
services.add("complete", CompleteRequest, lambda request: CompleteResponse(True, request.reason), command=True)
services.add("ping", TriggerRequest, lambda request: TriggerResponse(True, "alive"), command=False)
```

The service's key is `<node>/<name>`, here `robot/policy/complete`. The server answers in a thread of its own. An
exception in a handler becomes an error reply with its text. A handler that needs time answers later: register it
with `add_deferred`, keep the `Call` and call `call.reply(response)` from any thread.

One thread answers all services of a node, one query after the other. A slow handler therefore delays every other
service of the node, a stop command too. Return at once and run long work in a thread of your own.

A command service refuses a query that carries no target, that is, no `xblick_command` object naming the node.
That covers a plain Zenoh `get` and a read. Without a target, neither the node nor the deadline is checked. A read
is also sent again while nothing answers, so a slow handler would run twice. `ServiceServer(...,
accept_untargeted=True)` accepts such queries.

## Call a service

```python
from xblick.services import ServiceClient

client = ServiceClient(session, "robot/policy", timeout=2.0)
client.command("complete", CompleteRequest("done"))      # sent once
client.read("ping", TriggerRequest())                    # asked again until it answers
```

The response type is the `_Response` that belongs to the request's `_Request` type. A command raises as
`xblick.session.command` does when it was not sent or not answered: `NotReached`, `NoAnswer`, `Expired`. An error
reply of the server raises `RuntimeError` with its text.

From the command line, `xblick service call` sends a command or, with `--read`, a read:

```bash
xblick service call robot/policy/complete my_msgs/srv/Complete "{reason: done}" --types my_package.msgs
xblick service call robot/policy/ping std_srvs/srv/Trigger --read
```

`--read` on a command service fails with the server's refusal.

The command imports the module that defines the type. Name it with `--types`, or let your package name it once in its
`pyproject.toml`:

```toml
[project.entry-points."xblick.msgs"]
my_package = "my_package.msgs"
```

## Publish a latched topic

A status that changes rarely is a latched topic. A subscriber that starts later gets the last sample at once.

```python
from xblick.services import LatchedPublisher, LatchedSubscriber

status = LatchedPublisher(session, "robot/policy/status", PolicyStatus)
status.publish(PolicyStatus(state="ready"))
LatchedSubscriber(session, "robot/policy/status", PolicyStatus, print)
```

## Offer an action

An action is built from services and topics, as in ROS 2. Make its types from the goal, result and feedback types.
These are dataclasses with `write` and `read`, as above, without a `TYPE`:

```python
from xblick.actions import ActionServer, ActionTypes
from xblick.msg import GoalStatus

PICK = ActionTypes.of("my_msgs/action/Pick", PickGoal, PickResult, PickFeedback)


def on_goal(goal_id, goal):
    start_picking(goal_id, goal)  # returns at once, the work runs in a thread of its own
    return True                   # accepted


action = ActionServer(services, "pick", PICK, on_goal=on_goal, on_cancel=lambda goal_id: True)
action.set_executing(goal_id)
action.publish_feedback(goal_id, PickFeedback(steps=3))
action.finish(goal_id, GoalStatus.STATUS_SUCCEEDED, PickResult(reason="picked"))
```

`on_goal` returns True to accept the goal. `on_cancel` returns True when the goal will end. The goal is then in the
state CANCELING until `finish` ends it with STATUS_CANCELED. The server keeps the last 32 ended goals, so that a client
can still ask for their result.

| Key | Kind | Message types |
| --- | --- | --- |
| `<node>/<action>/_action/send_goal` | command | `<Action>_SendGoal_Request` and `_Response` |
| `<node>/<action>/_action/cancel_goal` | command | `action_msgs/srv/CancelGoal` |
| `<node>/<action>/_action/get_result` | read, answered when the goal has ended | `<Action>_GetResult_Request` and `_Response` |
| `<node>/<action>/_action/feedback` | topic | `<Action>_FeedbackMessage` |
| `<node>/<action>/_action/status` | latched topic | `action_msgs/msg/GoalStatusArray` |

## Send a goal

```python
from xblick.actions import ActionClient

client = ActionClient(session, "robot/picker", "pick", PICK)
client.on_feedback(print)
goal_id = client.send_goal(PickGoal(object="cup"))     # GoalRejected when the server does not accept it
status, result = client.result(goal_id)                # waits until the goal has ended
client.cancel(goal_id)                                 # or client.cancel() for every goal
```

From the command line, `xblick action send_goal` sends the goal, prints the feedback with `-f` and waits for the
result. Ctrl-C cancels the goal, also before its accept has arrived. A second Ctrl-C does not stop the cancel; the command ends within a few `--timeout` periods.

```bash
xblick action send_goal robot/picker/pick my_msgs/action/Pick "{object: cup}" -f --types my_package.msgs
```

## Status and limits

- Services and actions exist in Python only. The C++ library has no generic services.
- Services, latched topics and actions are on keys of ours, not on `rmw_zenoh`'s, so ROS 2's tools do not see them. A command still finds its node through the node's ROS service `list_parameters`. Their move to ROS entities is [issue #58](https://github.com/xblick/xblick/issues/58).
- `xblick list` and the terminal interface do not show services and actions.
- A command reaches a node only when that node offers parameters.
