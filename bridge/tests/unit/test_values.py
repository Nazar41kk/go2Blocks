"""The value rules (values.py). The cases in tests/fixtures/values.json are shared with the TypeScript
core (ui/tests/core-values.test.ts): both must give the same answers."""

import json
import math
from pathlib import Path

import pytest

from go2bridge import values

CASES = json.loads((Path(__file__).resolve().parents[1] / "fixtures" / "values.json").read_text())


def scope(case) -> values.Scope:
    return values.Scope(variables=dict(case.get("vars", {})), timer=lambda: case.get("timer", 0.0),
                        battery=lambda: case.get("battery", 0.0), random=lambda: case.get("random", 0.5), curve_x=case.get("curve_x", 0.0))


@pytest.mark.parametrize("case", CASES, ids=lambda c: c["name"])
def test_shared_cases(case):
    if "cond" in case:
        assert values.test(case["cond"], scope(case)) is case["expect"]
        return
    got = values.evaluate(case["value"], scope(case))
    if isinstance(case["expect"], str):
        assert got == case["expect"]
    else:
        assert isinstance(got, float) or isinstance(got, int)
        assert math.isclose(got, case["expect"], abs_tol=1e-9)


def test_results_are_never_infinite_or_nan():
    for expr in ({"v": "op", "op": "div", "a": 1, "b": 0}, {"v": "fn", "fn": "ln", "a": 0},
                 {"v": "op", "op": "pow", "a": 10, "b": 999}):
        assert math.isfinite(values.evaluate(expr, values.Scope()))


def test_too_deep_values_are_zero_not_a_crash():
    expr: object = 1
    for _ in range(values.MAX_VALUE_DEPTH + 3):
        expr = {"v": "op", "op": "add", "a": expr, "b": 1}
    # The part below the limit reads as 0; the rest still computes.
    assert values.evaluate(expr, values.Scope()) == values.MAX_VALUE_DEPTH + 1
