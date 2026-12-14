"""wifi.py helpers that do not need the Mac's Wi-Fi."""

import subprocess
from types import SimpleNamespace

import pytest

from go2bridge import wifi

DUMP = '''keychain: "/Users/x/Library/Keychains/login.keychain-db"
class: "genp"
attributes:
    "acct"<blob>="Go2-1"
    "svce"<blob>="Go2 Blocks robot Wi-Fi"
keychain: "/Users/x/Library/Keychains/login.keychain-db"
class: "genp"
attributes:
    "acct"<blob>="someone@example.com"
    "svce"<blob>="Other App"
keychain: "/Users/x/Library/Keychains/login.keychain-db"
class: "genp"
attributes:
    "acct"<blob>="Go2-3"
    "svce"<blob>="Go2 Blocks robot Wi-Fi"
'''


def test_reads_only_our_keychain_items():
    assert wifi.keychain_accounts(DUMP) == {"Go2-1", "Go2-3"}


@pytest.mark.parametrize("ssid,robot", [("Go2-1", True), ("Go2Edu-1", True), ("GO2_lab", True),
                                        ("go2-x", True), ("School", False), ("", False),
                                        (None, False), ("My Go2", False)])
def test_robot_networks_start_with_go2(ssid, robot):
    assert wifi.is_robot_network(ssid) is robot


def test_signal_bars():
    assert [wifi.Network("Go2-1", r).bars for r in (-45, -60, -70, -85)] == [4, 3, 2, 1]


@pytest.mark.parametrize("said,code", [
    ("Could not find network Go2-9.", "not_found"),
    ("Failed to join network Go2-1.\nError: -3924  The operation couldn't be completed.",
     "wrong_password"),
    ("Failed to join network Go2-1.\nError: -3900", "join_failed"),
])
def test_networksetup_failures(monkeypatch, said, code):
    """networksetup exits 0 when it fails and says why on stdout."""
    monkeypatch.setattr(wifi, "device", lambda: "en0")
    monkeypatch.setattr(subprocess, "run", lambda *a, **k: SimpleNamespace(stdout=said))
    with pytest.raises(wifi.WifiError) as e:
        wifi.join("Go2-1" if code != "not_found" else "Go2-9", "pw", timeout=1)
    assert e.value.code == code


def test_join_waits_for_the_robots_address(monkeypatch):
    monkeypatch.setattr(wifi, "device", lambda: "en0")
    monkeypatch.setattr(subprocess, "run", lambda *a, **k: SimpleNamespace(stdout=""))
    answers = iter([None, None, "192.168.12.20"])
    monkeypatch.setattr(wifi, "robot_address", lambda: next(answers))
    monkeypatch.setattr(wifi.time, "sleep", lambda s: None)
    wifi.join("Go2-1", "pw", timeout=5)


def test_join_refuses_other_networks():
    with pytest.raises(wifi.WifiError) as e:
        wifi.join("School", "pw")
    assert e.value.code == "not_found"
