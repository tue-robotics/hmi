import json

import pytest
from grammar_parser.cfgparser import GrammarError
from hmi_interfaces.action import Query

from hmi.common import (
    HMIResult,
    parse_sentence,
    random_sentence,
    result_from_ros,
    result_to_ros,
    trim_string,
    verify_grammar,
)

GRAMMAR = """
T[{"answer": A}] -> ANSWER[A]
ANSWER["yes"] -> yes
ANSWER["no"] -> no
"""


def test_hmi_result_unpacks() -> None:
    """A HMIResult unpacks into its sentence and semantics."""
    sentence, semantics = HMIResult("yes", {"answer": "yes"})
    assert sentence == "yes"
    assert semantics == {"answer": "yes"}


def test_result_round_trip() -> None:
    """A HMIResult survives the conversion to the Query result and back."""
    result = HMIResult("yes", {"answer": "yes"})
    msg = result_to_ros(result)
    assert isinstance(msg, Query.Result)
    assert msg.talker_id == ""
    assert json.loads(msg.semantics) == {"answer": "yes"}
    assert result_from_ros(msg) == result


def test_trim_string() -> None:
    """Long strings are trimmed to 75 characters, ending with an ellipsis."""
    assert trim_string("short") == "short"
    trimmed = trim_string("x" * 100)
    assert len(trimmed) == 75
    assert trimmed.endswith("...")


def test_verify_grammar() -> None:
    """A target that isn't a rule of the grammar raises GrammarError."""
    verify_grammar(GRAMMAR, "T")
    with pytest.raises(GrammarError):
        verify_grammar(GRAMMAR, "UNKNOWN")


def test_random_sentence_parses() -> None:
    """A random sentence of the grammar parses to its semantics."""
    sentence = random_sentence(GRAMMAR, "T")
    assert sentence in {"yes", "no"}
    assert parse_sentence(sentence, GRAMMAR, "T") == {"answer": sentence}


def test_parse_sentence_no_match() -> None:
    """A sentence that doesn't match the grammar parses to empty semantics."""
    assert parse_sentence("maybe", GRAMMAR, "T") == {}
