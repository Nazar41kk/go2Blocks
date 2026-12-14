"""Program validation and clamping (contracts/program.schema.json, data-model.md)."""

from __future__ import annotations

import copy
import json
from importlib import resources

from jsonschema import Draft202012Validator

from . import config, values

_SCHEMA = json.loads(resources.files(__package__).joinpath("program.schema.json").read_text())
_VALIDATOR = Draft202012Validator(_SCHEMA)


class ProgramError(Exception):
    def __init__(self, key: str, detail: dict | None = None) -> None:
        super().__init__(key)
        self.key = key
        self.detail = detail or {}


def prepare(program: object) -> tuple[dict, list[dict]]:
    """Validate a program and clamp its values. Returns (safe_program, warnings)."""
    errors = sorted(_VALIDATOR.iter_errors(program), key=lambda e: list(e.path))
    if errors:
        raise ProgramError("invalid_program", {"message": errors[0].message})

    assert isinstance(program, dict)
    count, depth = _measure(program["body"], 1)
    if count > config.MAX_STATEMENTS:
        raise ProgramError("program_too_big", {"max": config.MAX_STATEMENTS})
    if depth > config.MAX_DEPTH:
        raise ProgramError("program_too_deep", {"max": config.MAX_DEPTH})

    _check_nesting(program["body"], 0, 0)
    names = _variable_names(program["body"])
    if len(names) > values.MAX_VARIABLES:
        raise ProgramError("program_too_big", {"max": values.MAX_VARIABLES})
    safe = copy.deepcopy(program)
    warnings: list[dict] = []
    _clamp(safe["body"], warnings)
    return safe, warnings


def _check_nesting(node: object, value_depth: int, cond_depth: int) -> None:
    """Values and checks inside values and checks may only go so deep (keeps the runner simple
    and the program small enough to read)."""
    if isinstance(node, dict):
        if isinstance(node.get("v"), str):
            value_depth += 1
        if isinstance(node.get("kind"), str):
            cond_depth += 1
        if value_depth > values.MAX_VALUE_DEPTH or cond_depth > values.MAX_VALUE_DEPTH:
            raise ProgramError("program_too_deep", {"max": values.MAX_VALUE_DEPTH})
        for child in node.values():
            _check_nesting(child, value_depth, cond_depth)
    elif isinstance(node, list):
        for child in node:
            _check_nesting(child, value_depth, cond_depth)


def _variable_names(node: object, found: set | None = None) -> set:
    found = set() if found is None else found
    if isinstance(node, dict):
        if node.get("v") == "var" or node.get("op") in ("set_var", "change_var"):
            found.add(node["name"])
        for child in node.values():
            _variable_names(child, found)
    elif isinstance(node, list):
        for child in node:
            _variable_names(child, found)
    return found


def _bodies(s: dict) -> list[list[dict]]:
    """The nested statement lists of a statement: body, and the else of an if."""
    return [s[k] for k in ("body", "else") if k in s]


def _measure(stmts: list[dict], level: int) -> tuple[int, int]:
    count, depth = len(stmts), level if stmts else level - 1
    for s in stmts:
        for body in _bodies(s):
            c, d = _measure(body, level + 1)
            count += c
            depth = max(depth, d)
    return count, depth


def _clamp_cond(cond: dict, block_id: str, warnings: list[dict]) -> None:
    if cond["kind"] == "not":
        _clamp_cond(cond["cond"], block_id, warnings)
    elif cond["kind"] in ("and", "or"):
        _clamp_cond(cond["a"], block_id, warnings)
        _clamp_cond(cond["b"], block_id, warnings)
    elif cond["kind"] == "chance" and isinstance(cond["percent"], (int, float)):
        lo, hi = config.CHANCE_RANGE
        value = cond["percent"]
        new = min(hi, max(lo, value))
        if new != value:
            warnings.append({"blockId": block_id, "key": "value_clamped",
                             "detail": {"field": "percent", "from": value, "to": new}})
        cond["percent"] = new


def _clamp(stmts: list[dict], warnings: list[dict]) -> None:
    for s in stmts:
        for (op, fld), (lo, hi) in config.LIMITS.items():
            if s["op"] != op:
                continue
            value = s[fld]
            if isinstance(value, dict):         # computed: the runner clamps it when it knows it
                continue
            new = min(hi, max(lo, value))
            if (op, fld) in config.INTEGER_FIELDS:
                new = int(round(new))
            if new != value:
                warnings.append({"blockId": s["id"], "key": "value_clamped",
                                 "detail": {"field": fld, "from": value, "to": new}})
            s[fld] = new
        if "cond" in s:
            _clamp_cond(s["cond"], s["id"], warnings)
        for body in _bodies(s):
            _clamp(body, warnings)
