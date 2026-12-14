"""Values for the blocks that compute: numbers, text, variables, operators (SPIKE-style).

A *value* in a program is a number, a piece of text, or an object `{"v": ...}` (a variable, an
operator, a random number, the timer, the battery). `evaluate` turns it into a number or text.
The rules follow Scratch, which SPIKE's blocks are built on, with one kid-friendly change: a
result that is not a proper number (dividing by zero, the square root of -1) is 0, never
Infinity or NaN. ui/src/core/values.ts is the same code in TypeScript; tests/fixtures/values.json
holds cases both must answer alike.
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass, field
from typing import Callable

MAX_VALUE_DEPTH = 8
MAX_VARIABLES = 50
MAX_TEXT = 1000

_NUMBER = re.compile(r"^\s*[+-]?(\d+\.?\d*|\.\d+)([eE][+-]?\d+)?\s*$")


def to_num(x: object) -> float:
    """A number from a number or text. Anything else (empty, words, NaN, Infinity) is 0."""
    if isinstance(x, bool):
        return 1.0 if x else 0.0
    if isinstance(x, (int, float)):
        return float(x) if math.isfinite(x) else 0.0
    if isinstance(x, str) and _NUMBER.match(x):
        v = float(x)
        return v if math.isfinite(v) else 0.0
    return 0.0


def _is_numeric(x: object) -> bool:
    return isinstance(x, bool) is False and (
        isinstance(x, (int, float)) or (isinstance(x, str) and bool(_NUMBER.match(x)) and x.strip() != ""))


def to_text(x: object) -> str:
    """Text from a value: whole numbers without ".0"."""
    if isinstance(x, bool):
        return "true" if x else "false"
    if isinstance(x, (int, float)):
        v = float(x)
        if not math.isfinite(v):
            return "0"
        return str(int(v)) if v == int(v) and abs(v) < 1e21 else repr(v)
    return str(x)


def finite(v: float) -> float:
    return v if math.isfinite(v) else 0.0


def compare(a: object, b: object) -> int:
    """-1, 0 or 1. Numbers compare as numbers; otherwise as text, ignoring upper and lower case."""
    if _is_numeric(a) and _is_numeric(b):
        x, y = to_num(a), to_num(b)
        return (x > y) - (x < y)
    x, y = to_text(a).lower(), to_text(b).lower()
    return (x > y) - (x < y)


def round_half_up(x: float) -> float:
    return float(math.floor(x + 0.5))


def _mathop(fn: str, x: float) -> float:
    try:
        if fn == "abs":
            return abs(x)
        if fn == "floor":
            return float(math.floor(x))
        if fn == "ceil":
            return float(math.ceil(x))
        if fn == "sqrt":
            return math.sqrt(x) if x >= 0 else 0.0
        if fn == "sin":
            return round(math.sin(math.radians(x)), 10)
        if fn == "cos":
            return round(math.cos(math.radians(x)), 10)
        if fn == "tan":
            return round(math.tan(math.radians(x)), 10) if (x - 90) % 180 != 0 else 0.0
        if fn == "sinr":                       # in radians, for curves: sin x from 0 to 10
            return math.sin(x)
        if fn == "cosr":
            return math.cos(x)
        if fn == "tanr":
            return math.tan(x) if abs(math.cos(x)) > 1e-9 else 0.0
        if fn == "ln":
            return math.log(x) if x > 0 else 0.0
        if fn == "log":
            return math.log10(x) if x > 0 else 0.0
        if fn == "exp":
            return math.exp(x) if x < 700 else 0.0
        if fn == "pow10":
            return 10.0 ** x if x < 300 else 0.0
    except (ValueError, OverflowError):
        return 0.0
    raise ValueError(f"unknown function {fn!r}")


MATH_FUNCTIONS = ("abs", "floor", "ceil", "sqrt", "sin", "cos", "tan", "sinr", "cosr", "tanr", "ln", "log", "exp", "pow10")
OPERATORS = ("add", "sub", "mul", "div", "mod", "pow", "min", "max", "gcd", "lcm", "percent", "hypot", "avg")


LIMIT_WHOLE = 10 ** 15


def _whole(x: float) -> int:
    """A whole number from a number: rounded, sign dropped, kept below 10^15."""
    return min(int(round_half_up(abs(x))), LIMIT_WHOLE)


def _operate(op: str, x: float, y: float) -> float:
    try:
        if op == "add":
            return x + y
        if op == "sub":
            return x - y
        if op == "mul":
            return x * y
        if op == "div":
            return x / y if y != 0 else 0.0
        if op == "mod":                       # the result has the sign of the divisor, like Scratch
            return x % y if y != 0 else 0.0
        if op == "pow":
            return math.pow(x, y)
        if op == "min":
            return min(x, y)
        if op == "max":
            return max(x, y)
        if op == "gcd":                       # of whole numbers (the sign is ignored)
            return float(math.gcd(_whole(x), _whole(y)))
        if op == "lcm":
            a, b = _whole(x), _whole(y)
            g = math.gcd(a, b)
            return float(a // g * b) if g and a // g * b <= LIMIT_WHOLE else 0.0
        if op == "percent":                   # x percent of y
            return x / 100.0 * y
        if op == "hypot":                     # the hypotenuse of a right triangle with legs x and y
            return math.hypot(x, y)
        if op == "avg":
            return (x + y) / 2.0
    except (ValueError, OverflowError, ZeroDivisionError):
        return 0.0
    raise ValueError(f"unknown operator {op!r}")


@dataclass
class Scope:
    """What a value can read: the variables, the timer, the battery, a random source."""

    variables: dict = field(default_factory=dict)
    timer: Callable[[], float] = lambda: 0.0
    battery: Callable[[], float] = lambda: 0.0
    random: Callable[[], float] = lambda: 0.5      # 0 <= x < 1
    curve_x: float = 0.0                           # the x of a "walk along y = f(x)" block, else 0


def evaluate(v: object, scope: Scope, depth: int = 0) -> object:
    """The number or text a value stands for."""
    if not isinstance(v, dict):
        if isinstance(v, bool):
            return 1.0 if v else 0.0
        return v if isinstance(v, str) else to_num(v)
    if depth > MAX_VALUE_DEPTH:
        return 0.0
    kind = v["v"]
    d = depth + 1
    if kind == "var":
        return scope.variables.get(v["name"], 0.0)
    if kind == "op":
        return finite(_operate(v["op"], to_num(evaluate(v["a"], scope, d)), to_num(evaluate(v["b"], scope, d))))
    if kind == "random":
        lo, hi = to_num(evaluate(v["from"], scope, d)), to_num(evaluate(v["to"], scope, d))
        if lo > hi:
            lo, hi = hi, lo
        if lo == int(lo) and hi == int(hi):
            return float(int(lo) + int(scope.random() * (int(hi) - int(lo) + 1)))
        return lo + scope.random() * (hi - lo)
    if kind == "round":
        return round_half_up(to_num(evaluate(v["a"], scope, d)))
    if kind == "fn":
        return finite(_mathop(v["fn"], to_num(evaluate(v["a"], scope, d))))
    if kind == "join":
        return (to_text(evaluate(v["a"], scope, d)) + to_text(evaluate(v["b"], scope, d)))[:MAX_TEXT]
    if kind == "round_to":                    # places: 1 = tenths, 0 = whole numbers, -1 = tens
        places = max(-6, min(6, int(round_half_up(to_num(evaluate(v["places"], scope, d))))))
        factor = 10.0 ** places
        return finite(round_half_up(to_num(evaluate(v["a"], scope, d)) * factor) / factor)
    if kind == "length":
        return float(len(to_text(evaluate(v["a"], scope, d))))
    if kind == "timer":
        return float(scope.timer())
    if kind == "battery":
        return float(scope.battery())
    if kind == "x":
        return float(scope.curve_x)
    raise ValueError(f"unknown value {kind!r}")


def test(cond: dict, scope: Scope, depth: int = 0) -> bool:
    """The value-based checks (the robot's own checks, like pose, are the executor's)."""
    kind = cond["kind"]
    d = depth + 1
    if kind == "cmp":
        c = compare(evaluate(cond["a"], scope, d), evaluate(cond["b"], scope, d))
        return {"lt": c < 0, "eq": c == 0, "gt": c > 0}[cond["op"]]
    if kind == "and":
        return test(cond["a"], scope, d) and test(cond["b"], scope, d)
    if kind == "or":
        return test(cond["a"], scope, d) or test(cond["b"], scope, d)
    if kind == "contains":
        return to_text(evaluate(cond["b"], scope, d)).lower() in to_text(evaluate(cond["a"], scope, d)).lower()
    if kind == "between":
        x = to_num(evaluate(cond["x"], scope, d))
        lo, hi = to_num(evaluate(cond["lo"], scope, d)), to_num(evaluate(cond["hi"], scope, d))
        if lo > hi:
            lo, hi = hi, lo
        return lo <= x <= hi
    if kind == "divisible":                   # a is divisible by b (b is not 0)
        a, b = to_num(evaluate(cond["a"], scope, d)), to_num(evaluate(cond["b"], scope, d))
        return b != 0 and a == int(a) and b == int(b) and int(a) % int(b) == 0
    if kind == "bool":
        return bool(cond["value"])
    raise ValueError(f"unknown check {kind!r}")


VALUE_CONDS = ("cmp", "and", "or", "contains", "between", "divisible", "bool")
