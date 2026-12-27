# HMI: Human Machine Interface

[![CI](https://github.com/tue-robotics/hmi/actions/workflows/main.yml/badge.svg)](https://github.com/tue-robotics/hmi/actions/workflows/main.yml)

The HMI allows a robot to ask questions and get answers back, simple as that.

Coming from the ROS 1 version? See [MIGRATION.md](https://github.com/tue-robotics/hmi/blob/master/MIGRATION.md).

Questions are posed in the form of a context-free grammar,
to be used by the [grammar_parser](https://github.com/tue-robotics/grammar_parser/), and a target in that grammar.

Answering a question has two sides: a client who asks the question and a server that answers a question.
They talk through the `hmi_interfaces/action/Query` action.

## AbstractHMIServer

The `AbstractHMIServer` must be subclassed with
`_determine_answer(self, description, grammar, target, is_preempt_requested)` overridden.

The result should be a `HMIResult(sentence, semantics)`, where the semantics is a (nested) dictionary,
as returned by the grammar parser (e.g. via `semantics = grammar_parser.parse(target, sentence)`).
Return `None` when there is no answer, e.g. when `is_preempt_requested()` returns `True`.

The server gets the node it runs on and the name of its action. It answers one question at a time: a new question
preempts the current one. Spin the node in a `MultiThreadedExecutor`, so cancel requests are handled while a question
is answered:

```python
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from hmi import AbstractHMIServer, HMIResult


class YesServer(AbstractHMIServer):
    def _determine_answer(self, description, grammar, target, is_preempt_requested):
        return HMIResult("yes", {})


rclpy.init()
node = Node("yes_server")
server = YesServer(node, node.get_fully_qualified_name())
rclpy.spin(node, executor=MultiThreadedExecutor())
```

There are various examples used for testing in
[src/hmi/nodes](https://github.com/tue-robotics/hmi/tree/master/hmi/src/hmi/nodes).

## Client

The client can ask questions by using a `hmi.Client` object and
calling its `query(description, grammar, target, timeout=10)` method. `query` blocks until the question is answered,
so the node must be spun by an executor in another thread, for example:

```python
import threading

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from hmi import Client

rclpy.init()
node = Node("asker")
executor = MultiThreadedExecutor()
executor.add_node(node)
threading.Thread(target=executor.spin, daemon=True).start()

client = Client(node, "/robot/hmi")
result = client.query("What's it gonna be boy, yes or no?", "T -> yes | no", "T")
assert result.sentence == "yes" or result.sentence == "no"
```

`query` raises `hmi.HMITimeoutError` when the question isn't answered in time, or not at all.

Note that the Robot-objects from `robot_skills` already offer a HMI client via `robot.api`
and thus the `robot_smach_states` do usually not have to instantiate a Client themselves.

From the command line:

```bash
ros2 run hmi test_query --server /robot/hmi --grammar "T -> yes | no" T
```

## Behind the scenes

The way the client and server work together is not direct; there is something more happening.
There is more than one modality to interface with a robot.
You may talk with it, use text messages, QR-codes, a touch screen, whatever.
There are useful test servers as well, that reply a random fitting answer back or replay a conversation.

The HMI system allows to pose the same question to multiple servers that might answer the question,
each with their own interfacing modality.

So, the action server behind `/robot/hmi` distributes the goal (question) from the `hmi.Client`
to multiple servers.
The node that does this is the (incorrectly named maybe)
[`multi_client`](https://github.com/tue-robotics/hmi/blob/master/hmi/src/hmi/nodes/multi_client.py).

It offers its action at its own node name, and forwards each goal to all `hmi_interfaces/action/Query` servers in the
`hmi` namespace below its own namespace. E.g. when it is launched as `/robot/hmi`, it offers its action on
`/robot/hmi` and forwards to servers like `/robot/hmi/random_answerer` and `/robot/hmi/string_topic_answerer`.
Servers that appear while a question is asked get the question as well.

When an answer is received from any one, the others are cancelled and
the first answer is replied back to the client.

## Executables

| Executable | What it does |
|---|---|
| `multi_client` | Forwards questions to all HMI servers in its `hmi` namespace, see above |
| `string_topic_answerer` | Answers with the next string on the `string` topic |
| `qr_code_decoder` | Answers with the QR code in the `~/image` topic (`sensor_msgs/CompressedImage`) |
| `random_answerer` | Answers with a random sentence of the grammar after `wait_time` (parameter, 5 s) |
| `conversation_playback` | Answers with the next sentence of a fixed conversation |
| `noop_server` | Answers every question with `sentence` |
| `dragonfly_restart_mock` | Offers an empty `~/restart_node` service, like `dragonfly_speech_recognition` |
| `test_query` | Asks a question from the command line |
