# Migrating to the ROS 2 version

The ROS 2 version of `hmi` is on `master`. The ROS 1 version is on the
[`ros1`](https://github.com/tue-robotics/hmi/tree/ros1) branch.

## Interfaces: `hmi_msgs` is renamed to `hmi_interfaces`

| ROS 1 | ROS 2 |
|---|---|
| `hmi_msgs` package | `hmi_interfaces` package |
| `from hmi_msgs.msg import QueryAction` | `from hmi_interfaces.action import Query` |
| `QueryGoal`, `QueryResult`, `QueryFeedback` | `Query.Goal`, `Query.Result`, `Query.Feedback` |
| `from hmi_msgs.msg import CastAction` | `from hmi_interfaces.action import Cast` |
| `CastGoal`, `CastResult`, `CastFeedback` | `Cast.Goal`, `Cast.Result`, `Cast.Feedback` |
| `hmi_msgs/QueryActionResult` topic type | `hmi_interfaces/action/Query` action type |

The fields of `Query` are the same.

`Cast.Goal.emotion` is now a field, with default `0` (`EMOTION_NEUTRAL`). In ROS 1, `int32 emotion=0` declared a
constant, so the emotion couldn't be set. Nothing in tue-robotics uses `Cast`.

In `package.xml`, depend on `hmi_interfaces` instead of `hmi_msgs`.

## Python API

### Servers get the node

`AbstractHMIServer` gets the node it runs on, besides the name of its action. `_determine_answer` keeps its arguments.

```python
# ROS 1
class MyServer(AbstractHMIServer):
    def __init__(self):
        super().__init__(rospy.get_name())

    def _determine_answer(self, description, grammar, target, is_preempt_requested):
        ...

rospy.init_node("my_server")
server = MyServer()
rospy.spin()

# ROS 2
class MyServer(AbstractHMIServer):
    def __init__(self, node):
        super().__init__(node, node.get_fully_qualified_name())

    def _determine_answer(self, description, grammar, target, is_preempt_requested):
        ...

rclpy.init()
node = Node("my_server")
server = MyServer(node)
rclpy.spin(node, executor=MultiThreadedExecutor())
```

Spin the node in a `MultiThreadedExecutor`: with a single thread, cancel requests and new goals wait until
`_determine_answer` returns, so `is_preempt_requested()` never becomes `True`. Use `self._node` for the logger, clock,
subscriptions etc., instead of `rospy`.

The goal state follows from what `_determine_answer` does:

| `_determine_answer` | ROS 1 goal state | ROS 2 goal state |
|---|---|---|
| returns a `HMIResult` | `SUCCEEDED` | `SUCCEEDED` |
| returns `None` | `ABORTED` | `CANCELED` after a cancel request, `ABORTED` otherwise |
| raises | `ABORTED` | `ABORTED` |
| is preempted by a new goal | `PREEMPTED` (after it returns) | `ABORTED` (right away) |

ROS 2 actions have no preempted state. As in ROS 1, the server answers one goal at a time: a new goal preempts the
current one, which should return `None` as soon as `is_preempt_requested()` returns `True`. The new goal is executed
after that.

The protected methods `_set_succeeded`, `_set_aborted` and `_is_preempt_requested` are removed: the goal state is set
from the return value. `_publish_feedback()` is kept. New is `destroy()`, which destroys the action server.

### Client gets the node, and needs a spinning executor

```python
# ROS 1
client = Client("/robot/hmi")
client = Client(simple_action_client=actionlib.SimpleActionClient("/robot/hmi", QueryAction))

# ROS 2
client = Client(node, "/robot/hmi")
client = Client(node, action_client=ActionClient(node, Query, "/robot/hmi"))
```

`query(description, grammar, target, timeout=10)` keeps its arguments and its timeout behaviour: the timeout restarts
on every feedback message, and the goal is canceled when it expires without feedback. It blocks until the answer is
known, while the node **must be spun by an executor in another thread**, e.g.:

```python
executor = MultiThreadedExecutor()
executor.add_node(node)
threading.Thread(target=executor.spin, daemon=True).start()
```

Don't call `query` from a callback of a single threaded executor that spins the same node: it waits forever.

### `TimeoutException` is renamed to `HMITimeoutError`

Exception classes end in `Error` (ruff N818).

```python
# ROS 1
from hmi import TimeoutException
try:
    client.query(...)
except TimeoutException:
    ...

# ROS 2
from hmi import HMITimeoutError
try:
    client.query(...)
except HMITimeoutError:
    ...
```

It is raised in the same cases as before (timeout, or a goal that didn't succeed), and also when the server rejects the
goal or doesn't accept it within the timeout. The status in its message is a ROS 2 status name, e.g. `ABORTED`.

### Unchanged

`HMIResult`, and the helpers in `hmi.common`: `result_to_ros`, `result_from_ros` (now with `Query.Result`),
`trim_string`, `verify_grammar`, `random_sentence` and `parse_sentence`. They use the ROS 2 `grammar_parser`, whose
grammar errors are now `GrammarError`, see its
[MIGRATION.md](https://github.com/tue-robotics/grammar_parser/blob/master/MIGRATION.md).

## Executables

The executables keep their names: `ros2 run hmi multi_client`, `string_topic_answerer`, `qr_code_decoder`,
`random_answerer`, `conversation_playback`, `noop_server` and `dragonfly_restart_mock`. Their code moved from
`scripts/` and `tools/` to the modules in `hmi.nodes`, so it can be imported and tested.

| Executable | Change |
|---|---|
| `multi_client` | Finds the servers by their `hmi_interfaces/action/Query` action in its `hmi` namespace, instead of by their `QueryActionResult` topic. It still offers its action at its node name. |
| `qr_code_decoder` | Image topic `~/image` as before. Gives no answer when it is preempted or sees different QR codes, instead of answering with an empty sentence, which made `multi_client` take that as the answer. The log of the number of codes is fixed. |
| `random_answerer` | New parameter `wait_time` (5 s). Gives no answer when it is preempted, instead of a random answer. |
| `conversation_playback` | Works on Python 3 (it called `conversation.next()`). |
| `dragonfly_restart_mock` | Service `~/restart_node` as before. |
| `test_query` | Now installed. New option `--timeout`. Exits with 1 when the query fails. |
| `console_answerer` | Removed. It used `HumanInteractionAction`, which `hmi_msgs` no longer had. |
| `continue_gui` | Removed. It used PyQt4 and an old `_determine_answer` signature, so it didn't work. |
| `abstract_server.py` | No longer installed as an executable. It has no main. |

## Dependencies

- Removed: `python3-six` (Python 2), `python3-inquirer-pip` (only `console_answerer`), `catkin_lint_cmake`.
- Added: `action_msgs`, and `std_msgs` and `std_srvs`, which were already used but not declared.

## Users in tue-robotics

These use `hmi` or `hmi_msgs` and have to be changed when they move to ROS 2:

| Repository | Uses |
|---|---|
| [tue_robocup](https://github.com/tue-robotics/tue_robocup) | `robot_skills` (`api.py`: `Client`, `QueryAction`, `TimeoutException`; `mockbot.py`, `picovoice.py`, `simulation/sim_picovoice.py`), `robot_smach_states` (human interaction, navigation, designators), many challenges (`TimeoutException`, `HMIResult`), `test_tools` (`hmi_logger.py`: `QueryAction`) |
| [hmi_picovoice](https://github.com/tue-robotics/hmi_picovoice) | `AbstractHMIServer` subclass |
| [hmi_telegram](https://github.com/tue-robotics/hmi_telegram) | `AbstractHMIServer` subclass, `hmi_msgs` |
| [dragonfly_speech_recognition](https://github.com/tue-robotics/dragonfly_speech_recognition) | `AbstractHMIServer` subclass |
| [speech_recognition](https://github.com/tue-robotics/speech_recognition) | `AbstractHMIServer` subclass (Kaldi) |
| [hero_bridge](https://github.com/tue-robotics/hero_bridge) | `AbstractHMIServer` subclass (Julius) |
| [action_server](https://github.com/tue-robotics/action_server) | `TimeoutException` |
| [robot_launch_files](https://github.com/tue-robotics/robot_launch_files) | Launches the executables; `script/joke.py` uses `TimeoutException` |
| [hero_bringup](https://github.com/tue-robotics/hero_bringup) | `hmi_msgs` in the Toyota version files |
