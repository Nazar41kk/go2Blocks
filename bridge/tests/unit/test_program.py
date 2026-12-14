import pytest

from go2bridge.program import ProgramError, prepare


def prog(*body):
    return {"version": 1, "body": list(body)}


def test_valid_program_passes_unchanged():
    p = prog({"op": "pose", "id": "a", "pose": "stand_up"},
             {"op": "move", "id": "b", "direction": "forward", "steps": 2})
    safe, warnings = prepare(p)
    assert safe == p
    assert warnings == []


def test_values_are_clamped_with_warnings():
    p = prog({"op": "move", "id": "m", "direction": "forward", "steps": 50},
             {"op": "turn", "id": "t", "direction": "left", "degrees": 1},
             {"op": "repeat", "id": "r", "times": 999,
              "body": [{"op": "wait", "id": "w", "seconds": 60}]})
    safe, warnings = prepare(p)
    assert safe["body"][0]["steps"] == 8
    assert safe["body"][1]["degrees"] == 15
    assert safe["body"][2]["times"] == 20
    assert safe["body"][2]["body"][0]["seconds"] == 10
    assert {w["blockId"] for w in warnings} == {"m", "t", "r", "w"}
    assert p["body"][0]["steps"] == 50, "input must not be mutated"


@pytest.mark.parametrize("bad", [
    None,
    {"version": 2, "body": []},
    prog({"op": "flip", "id": "x"}),
    prog({"op": "trick", "id": "x", "trick": "front_flip"}),
    prog({"op": "move", "id": "x", "direction": "up", "steps": 1}),
    prog({"op": "move", "id": "x", "direction": "forward", "steps": 1, "speed": 5}),
])
def test_invalid_programs_rejected(bad):
    with pytest.raises(ProgramError) as e:
        prepare(bad)
    assert e.value.key == "invalid_program"


def test_depth_limit():
    inner = {"op": "wait", "id": "w", "seconds": 1}
    for i in range(6):
        inner = {"op": "repeat", "id": f"r{i}", "times": 1, "body": [inner]}
    with pytest.raises(ProgramError) as e:
        prepare(prog(inner))
    assert e.value.key == "program_too_deep"


def test_size_limit():
    body = [{"op": "wait", "id": f"w{i}", "seconds": 1} for i in range(150)]
    with pytest.raises(ProgramError) as e:
        prepare(prog({"op": "repeat", "id": "r", "times": 2, "body": body[:100]}, *body[:101]))
    assert e.value.key in ("program_too_big", "invalid_program")
