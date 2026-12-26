"""Types and helpers shared by the HMI clients and servers."""

from __future__ import annotations

import json
from dataclasses import astuple, dataclass
from typing import TYPE_CHECKING, Any, Mapping

from grammar_parser.cfgparser import CFGParser
from hmi_interfaces.action import Query

if TYPE_CHECKING:
    from collections.abc import Iterator


@dataclass(frozen=True)
class HMIResult:
    """The answer to a query: the sentence and its semantics, as parsed by the grammar parser."""

    sentence: str
    semantics: Mapping

    def __iter__(self) -> Iterator[Any]:
        return iter(astuple(self))


def result_to_ros(result: HMIResult) -> Query.Result:
    """Convert a HMIResult to the result of the Query action."""
    return Query.Result(talker_id="", sentence=result.sentence, semantics=json.dumps(result.semantics))


def result_from_ros(msg: Query.Result) -> HMIResult:
    """Convert the result of the Query action to a HMIResult."""
    return HMIResult(sentence=msg.sentence, semantics=json.loads(msg.semantics))


def trim_string(data: str, max_length: int = 75, ellipsis: str = "...") -> str:
    """Trim a string to max_length characters, ending with the ellipsis when it is trimmed."""
    cutoff_length = max_length - len(ellipsis)
    return (data[:cutoff_length] + ellipsis) if len(data) > cutoff_length else data


def verify_grammar(grammar: str, target: str | None = None) -> None:
    """Verify the grammar, and that the target is a rule of it.

    Raises:
        grammar_parser.cfgparser.GrammarError: The grammar is invalid
    """
    grammar_parser = CFGParser.fromstring(grammar)
    grammar_parser.verify(target)


def random_sentence(grammar: str, target: str) -> str:
    """Generate a random sentence of the target rule of the grammar."""
    grammar_parser = CFGParser.fromstring(grammar)
    grammar_parser.verify()
    sentence: str = grammar_parser.get_random_sentence(target)
    return sentence


def parse_sentence(sentence: str, grammar: str, target: str) -> dict:
    """Parse a sentence with the target rule of the grammar, returns its semantics, empty if it can't be parsed."""
    grammar_parser = CFGParser.fromstring(grammar)
    semantics: dict = grammar_parser.parse(target, sentence)
    return semantics
