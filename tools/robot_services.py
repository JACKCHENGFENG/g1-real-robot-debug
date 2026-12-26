#!/usr/bin/env python3
"""Read or switch the two G1 services used by the fast-grasp session.

Only ``g1_arm_example`` (the built-in arm owner that must be disabled before
the real stack) and ``video_hub_pc4`` (which holds the D435i) can be switched.
``ai_sport`` and every other service are read-only here by construction; the
session must never stop the locomotion/sport service.

This runs in a separate process from ROS.  It uses the Unitree SDK over the
wired interface, so the ROS DDS environment variables are removed before the
SDK is imported.

    python3 tools/robot_services.py status
    python3 tools/robot_services.py switch g1_arm_example off
    python3 tools/robot_services.py switch video_hub_pc4 off
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path

SDK = Path(os.environ.get("UNITREE_SDK_PATH", "/home/kailab0003/unitree_sdk2_python"))
if str(SDK) not in sys.path:
    sys.path.insert(0, str(SDK))

ALLOWED = ("g1_arm_example", "video_hub_pc4")
FORBIDDEN = {"ai_sport"}

# Unitree's ServiceList status is inverted relative to the service-switch
# boolean: 0 means running (on), 1 means stopped (off).  Keep the mapping in
# these helpers so the CLI, the session code and the tests cannot drift apart.
STATUS_ON = 0
STATUS_OFF = 1


def service_is_on(status):
    """Return True only for Unitree's running status (0)."""
    return status == STATUS_ON


def service_status(want_on: bool) -> int:
    """Return the ServiceList status expected after switching on/off."""
    return STATUS_ON if want_on else STATUS_OFF


def service_meaning(status) -> str:
    """Human-readable status label; unknown values stay visible as '?'."""
    if status == STATUS_ON:
        return "on"
    if status == STATUS_OFF:
        return "off"
    return "?"


def _client(interface: str):
    # The SDK uses its own DDS layer, not ROS; drop ROS discovery settings
    # before the SDK is imported (do this here so importing this module for
    # tests does not mutate the caller's environment).
    for key in ("CYCLONEDDS_URI", "RMW_IMPLEMENTATION", "ROS_DOMAIN_ID"):
        os.environ.pop(key, None)

    from unitree_sdk2py.core.channel import ChannelFactoryInitialize
    from unitree_sdk2py.go2.robot_state.robot_state_client import RobotStateClient

    ChannelFactoryInitialize(0, interface)
    client = RobotStateClient()
    client.SetTimeout(3.0)
    client.Init()
    return client


def _services(client):
    code, services = client.ServiceList()
    if code != 0:
        raise SystemExit(f"ServiceList failed: code={code}")
    return {str(s.name): int(s.status) for s in services}


def _selected(status):
    return {
        "g1_arm_example": status.get("g1_arm_example"),
        "video_hub_pc4": status.get("video_hub_pc4"),
        "ai_sport": status.get("ai_sport"),
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--interface", default="enp7s0f1")
    ap.add_argument("--json", action="store_true", help="status: print JSON")
    sub = ap.add_subparsers(dest="command", required=True)
    sub.add_parser("status")
    sw = sub.add_parser("switch")
    sw.add_argument("name")
    sw.add_argument("state", choices=("on", "off"))
    args = ap.parse_args(argv)

    client = _client(args.interface)
    before = _services(client)
    if args.command == "status":
        if args.json:
            print(json.dumps(_selected(before), sort_keys=True))
        else:
            for name, value in sorted(_selected(before).items()):
                print(f"{name}: status={value} ({service_meaning(value)})")
        return 0

    name = args.name
    if name in FORBIDDEN:
        raise SystemExit(
            f"refusing to switch {name}: ai_sport must stay running (hard rule 1)"
        )
    if name not in ALLOWED:
        raise SystemExit(
            f"refusing to switch {name}: only {', '.join(ALLOWED)} are allowed"
        )
    want_on = args.state == "on"
    currently_on = service_is_on(before.get(name))
    if currently_on != want_on:
        code = client.ServiceSwitch(name, want_on)
        if code != 0:
            raise SystemExit(f"ServiceSwitch({name}, {want_on}) failed: code={code}")
    wanted_status = service_status(want_on)
    # ServiceSwitch() returns before the supervisor has necessarily refreshed
    # ServiceList().  Poll briefly so a successful switch is not reported as a
    # failure (observed on g1_arm_example right after a reboot).  On 2026-12-18
    # switching g1_arm_example off took longer than the old 8 s window: the call
    # eventually succeeded (~15 s), but the early timeout aborted the grasp run
    # before any stack or motion.  Keep a wider margin.
    deadline = time.monotonic() + 30.0
    after = before
    while time.monotonic() < deadline:
        after = _services(client)
        if after.get(name) == wanted_status:
            break
        time.sleep(0.25)
    print(json.dumps(_selected(after), sort_keys=True))
    if after.get(name) != wanted_status:
        raise SystemExit(f"{name} did not reach the requested state")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
