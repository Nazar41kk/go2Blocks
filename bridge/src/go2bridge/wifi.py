"""The Mac's Wi-Fi, for the "Connect to a robot" screen (research.md R21): find the robots'
own networks (named Go2-1, Go2-2, ...), join the one a person picks, remember its password.

macOS hides Wi-Fi network names from apps without Location permission (macOS 14+; on macOS 26
every scanned name came back None, 2026-11-19). The app asks once (request_permission, needs
NSLocationWhenInUseUsageDescription in the app's Info.plist, see scripts/build-app.sh). Without
it the screen offers a field to type the network's name; joining by name works without it.

Passwords are kept in the login Keychain (service KEYCHAIN_SERVICE, one item per network), not
in a file. All functions block: call them from a thread.
"""

from __future__ import annotations

import ipaddress
import logging
import subprocess
import sys
import time
from dataclasses import dataclass

log = logging.getLogger(__name__)

ROBOT_PREFIX = "go2"                    # robot networks: Go2-1, Go2Edu-1, GO2_lab ...
KEYCHAIN_SERVICE = "Go2 Blocks robot Wi-Fi"
ROBOT_SUBNET = ipaddress.ip_network("192.168.12.0/24")    # the robot's own Wi-Fi
JOIN_TIMEOUT_S = 25.0                   # joining plus getting an address from the robot


class WifiError(Exception):
    """`code`: wrong_password | not_found | join_failed | no_wifi | unsupported."""

    def __init__(self, code: str, message: str = "") -> None:
        super().__init__(message or code)
        self.code = code


@dataclass
class Network:
    ssid: str
    rssi: int                           # dBm: -50 strong, -80 weak

    @property
    def bars(self) -> int:
        return 4 if self.rssi >= -55 else 3 if self.rssi >= -65 else 2 if self.rssi >= -75 else 1


def is_robot_network(ssid: str | None) -> bool:
    return bool(ssid) and ssid.strip().lower().startswith(ROBOT_PREFIX)


# --- permission ---------------------------------------------------------------------
_location_manager = None                # must live while macOS shows its question


def permission() -> str:
    """"allowed", "not_asked", "denied" (or restricted) or "unavailable" (not macOS, no
    CoreLocation, or Location Services off for the whole Mac)."""
    if sys.platform != "darwin":
        return "unavailable"
    try:
        import CoreLocation
    except ImportError:
        return "unavailable"
    if not CoreLocation.CLLocationManager.locationServicesEnabled():
        return "unavailable"
    manager = _location_manager or CoreLocation.CLLocationManager.alloc().init()
    status = int(manager.authorizationStatus())
    return {0: "not_asked", 1: "denied", 2: "denied", 3: "allowed", 4: "allowed"}.get(status,
                                                                                    "denied")


def request_permission() -> None:
    """Show macOS's question. Must run on the main thread of an app with a run loop (the
    packaged app: app.py calls it through AppHelper.callAfter)."""
    global _location_manager
    import CoreLocation
    if _location_manager is None:
        _location_manager = CoreLocation.CLLocationManager.alloc().init()
    _location_manager.requestWhenInUseAuthorization()


def open_permission_settings() -> None:
    subprocess.run(["open", "x-apple.systempreferences:com.apple.preference.security"
                            "?Privacy_LocationServices"], check=False)


# --- scanning -------------------------------------------------------------------------
def _interface():
    try:
        import CoreWLAN
    except ImportError as e:
        raise WifiError("unsupported", "CoreWLAN not available") from e
    iface = CoreWLAN.CWWiFiClient.sharedWiFiClient().interface()
    if iface is None:
        raise WifiError("no_wifi", "This Mac has no Wi-Fi")
    return iface


def device() -> str:
    try:
        return str(_interface().interfaceName())
    except WifiError:
        return "en0"


def scan() -> tuple[list[Network], int]:
    """Robot networks in range, strongest first, and how many networks had hidden names."""
    iface = _interface()
    if not iface.powerOn():
        raise WifiError("no_wifi", "Wi-Fi is switched off")
    found, error = iface.scanForNetworksWithName_error_(None, None)
    if found is None:
        raise WifiError("join_failed", f"Scan failed: {error}")
    best: dict[str, Network] = {}
    hidden = 0
    for net in found:
        ssid = net.ssid()
        if ssid is None:
            hidden += 1
            continue
        if is_robot_network(ssid):
            rssi = int(net.rssiValue())
            if ssid not in best or rssi > best[ssid].rssi:
                best[ssid] = Network(str(ssid), rssi)
    return sorted(best.values(), key=lambda n: (-n.rssi, n.ssid)), hidden


def current_ssid() -> str | None:
    """The network the Mac is on (None: none, or its name is hidden without permission)."""
    try:
        ssid = _interface().ssid()
    except WifiError:
        return None
    return str(ssid) if ssid else None


def robot_address() -> str | None:
    """This Mac's address on a robot's own Wi-Fi (192.168.12.x), if it has one."""
    out = subprocess.run(["ipconfig", "getifaddr", device()], capture_output=True, text=True,
                         timeout=3).stdout.strip()
    try:
        return out if ipaddress.ip_address(out) in ROBOT_SUBNET else None
    except ValueError:
        return None


# --- joining --------------------------------------------------------------------------
def join(ssid: str, password: str, timeout: float = JOIN_TIMEOUT_S) -> None:
    """Join `ssid` and wait until the robot has given this Mac an address. Raises WifiError."""
    if not is_robot_network(ssid):
        raise WifiError("not_found", f"{ssid} is not a robot network")
    started = time.monotonic()
    out = subprocess.run(["networksetup", "-setairportnetwork", device(), ssid, password],
                         capture_output=True, text=True, timeout=timeout).stdout.strip()
    # networksetup exits 0 even when it fails; it says why on stdout.
    if out:
        log.info("networksetup: %s", out)
        lower = out.lower()
        if "could not find network" in lower:
            raise WifiError("not_found", out)
        if "-3924" in out or "-3905" in out or "password" in lower or "authenticat" in lower:
            raise WifiError("wrong_password", out)
        if "failed" in lower or "error" in lower:
            raise WifiError("join_failed", out)
    while time.monotonic() - started < timeout:
        if robot_address():
            log.info("Joined %s in %.1f s", ssid, time.monotonic() - started)
            return
        time.sleep(0.5)
    raise WifiError("join_failed", f"No address from {ssid} after {timeout:.0f} s")


# --- passwords (login Keychain) ------------------------------------------------------
def saved_password(ssid: str) -> str | None:
    if sys.platform != "darwin":
        return None
    done = subprocess.run(["security", "find-generic-password", "-s", KEYCHAIN_SERVICE,
                           "-a", ssid, "-w"], capture_output=True, text=True, timeout=5)
    return done.stdout.rstrip("\n") if done.returncode == 0 else None


def known_networks() -> set[str]:
    """Networks with a saved password (the passwords themselves are not read)."""
    if sys.platform != "darwin":
        return set()
    dump = subprocess.run(["security", "dump-keychain"], capture_output=True, text=True,
                          timeout=10).stdout
    return keychain_accounts(dump)


def keychain_accounts(dump: str) -> set[str]:
    """Our items' accounts in `security dump-keychain` output. Each item lists its attributes
    alphabetically, so "acct" (the network) comes before "svce" (our service name)."""
    known, account = set(), None
    for line in dump.splitlines():
        line = line.strip()
        if line.startswith("keychain:"):
            account = None
        elif line.startswith('"acct"'):
            value = line.split("=", 1)[1].strip()
            account = value[1:-1] if value.startswith('"') and value.endswith('"') else None
        elif line.startswith('"svce"') and f'"{KEYCHAIN_SERVICE}"' in line and account:
            known.add(account)
    return known


def save_password(ssid: str, password: str) -> None:
    subprocess.run(["security", "add-generic-password", "-U", "-s", KEYCHAIN_SERVICE,
                    "-a", ssid, "-w", password, "-l", f"{KEYCHAIN_SERVICE}: {ssid}"],
                   capture_output=True, timeout=5, check=False)


def forget_password(ssid: str) -> None:
    subprocess.run(["security", "delete-generic-password", "-s", KEYCHAIN_SERVICE, "-a", ssid],
                   capture_output=True, timeout=5, check=False)
