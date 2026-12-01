#!/usr/bin/env python3
"""Set the Franka joint stiffness K (libfranka setJointImpedance) for position-mode runs.

libfranka refuses ``setJointImpedance`` while a control loop runs, and the position action
controller starts the loop as soon as it is active. So this does, in one go:

  1. deactivate the position action controller (hardware stops the arm's control loop)
  2. call ``set_joint_stiffness`` on every selected arm and check each reply
  3. activate the controller again (hardware restarts the loop with the new K)
  4. confirm the controller is ``active``

Step 3 always runs, also when step 2 failed, so the arm is back under control either way.
Exit code 0 only when every arm replied ``success`` and the controller is active again.

Services:
  single arm launch (``robot_side:=left|right``): ``/service_server/set_joint_stiffness``
  dual launch (``robot_side:=dual``): ``/left_service_server/...`` and ``/right_service_server/...``
  (per-arm nodes of the jw_ws ``franka_hardware`` copy, 11-30; ``/service_server`` exists on both
  arms under the same name, so its single reply cannot confirm both).

Examples (source jh_ws, then jw_ws first):
  python3 scripts/tools/set_joint_stiffness.py --arm right --k 1000
  python3 scripts/tools/set_joint_stiffness.py --arm both --default
  python3 scripts/tools/set_joint_stiffness.py --arm left --k 3000 3000 3000 2500 2500 2000 2000
"""
from __future__ import annotations

import argparse
import sys
import time

import rclpy
from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import ListControllers, SwitchController
from franka_msgs.srv import SetJointStiffness

DEFAULT_K = [3000.0, 3000.0, 3000.0, 2500.0, 2500.0, 2000.0, 2000.0]  # libfranka / Desk default
K_MIN, K_MAX = 10.0, 5000.0  # sanity bounds for this tool (not a libfranka limit)


def parse_args(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--arm", required=True, choices=["left", "right", "both"],
                    help="which arm(s); 'both' needs the dual launch")
    k = ap.add_mutually_exclusive_group(required=True)
    k.add_argument("--k", type=float, nargs="+", help="one value for all 7 joints, or 7 values")
    k.add_argument("--default", action="store_true", help="3000 3000 3000 2500 2500 2000 2000")
    ap.add_argument("--controller", default="",
                    help="position action controller name (default: found from list_controllers)")
    ap.add_argument("--controller-manager", default="/controller_manager")
    ap.add_argument("--service", default="",
                    help="override the service name (one arm only), e.g. /service_server/set_joint_stiffness")
    ap.add_argument("--settle-s", type=float, default=1.0,
                    help="wait after deactivate before calling the service [s]")
    ap.add_argument("--timeout-s", type=float, default=10.0, help="per call timeout [s]")
    ap.add_argument("--dry-run", action="store_true", help="print the plan, change nothing")
    return ap.parse_args(argv)


def stiffness(args) -> list[float]:
    if args.default:
        return list(DEFAULT_K)
    values = [float(v) for v in args.k]
    if len(values) == 1:
        values *= 7
    if len(values) != 7:
        raise SystemExit(f"--k needs 1 or 7 values, got {len(values)}")
    bad = [v for v in values if not (K_MIN <= v <= K_MAX)]
    if bad:
        raise SystemExit(f"--k values must be within [{K_MIN}, {K_MAX}] Nm/rad, got {bad}")
    return values


def call(node, client, request, timeout_s: float, what: str):
    if not client.wait_for_service(timeout_sec=timeout_s):
        raise RuntimeError(f"{what}: service {client.srv_name} not available")
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_s)
    if not future.done() or future.result() is None:
        raise RuntimeError(f"{what}: no reply from {client.srv_name} within {timeout_s:.0f} s")
    return future.result()


def controllers(node, cm: str, timeout_s: float) -> dict[str, str]:
    client = node.create_client(ListControllers, f"{cm}/list_controllers")
    reply = call(node, client, ListControllers.Request(), timeout_s, "list_controllers")
    return {c.name: c.state for c in reply.controller}


def switch(node, cm: str, name: str, activate: bool, timeout_s: float) -> bool:
    client = node.create_client(SwitchController, f"{cm}/switch_controller")
    request = SwitchController.Request()
    if activate:
        request.activate_controllers = [name]
    else:
        request.deactivate_controllers = [name]
    request.strictness = SwitchController.Request.STRICT
    request.activate_asap = True
    request.timeout = Duration(sec=int(timeout_s))
    return bool(call(node, client, request, timeout_s + 2.0, "switch_controller").ok)


def main(argv=None) -> int:
    args = parse_args(sys.argv[1:] if argv is None else argv)
    values = stiffness(args)

    rclpy.init()
    node = rclpy.create_node("set_joint_stiffness_tool")
    try:
        states = controllers(node, args.controller_manager, args.timeout_s)
        position = [n for n in states if n.endswith("_position_action_controller")]
        name = args.controller or (position[0] if len(position) == 1 else "")
        if not name or name not in states:
            print(f"ERROR: position action controller not found (controllers: {sorted(states)}). "
                  "Is T1 up with command_interface:=position? Use --controller to name it.")
            return 2
        dual = name.startswith("dual_")
        arms = ["left", "right"] if args.arm == "both" else [args.arm]
        if args.arm == "both" and not dual:
            print(f"ERROR: --arm both needs the dual launch; running controller is {name}")
            return 2
        if not dual and not name.startswith(f"{args.arm}_"):
            print(f"ERROR: controller {name} does not drive the {args.arm} arm")
            return 2
        if args.service:
            if len(arms) != 1:
                print("ERROR: --service works with one arm only")
                return 2
            services = {arms[0]: args.service}
        elif dual:
            services = {arm: f"/{arm}_service_server/set_joint_stiffness" for arm in arms}
        else:
            services = {arms[0]: "/service_server/set_joint_stiffness"}

        print(f"controller {name} ({states[name]}), K {values}")
        for arm, srv in services.items():
            print(f"  {arm}: {srv}")
        if args.dry_run:
            print("dry run: nothing changed")
            return 0
        if states[name] != "active":
            print(f"ERROR: {name} is {states[name]}, expected active. Activate it or restart T1 first.")
            return 2

        clients = {arm: node.create_client(SetJointStiffness, srv) for arm, srv in services.items()}
        for arm, client in clients.items():  # check before stopping the control loop
            if not client.wait_for_service(timeout_sec=args.timeout_s):
                print(f"ERROR: {client.srv_name} not available ({arm}); controller left active, K unchanged. "
                      "Dual needs the jw_ws franka_hardware build with per-arm service nodes.")
                return 2

        t0 = time.monotonic()
        if not switch(node, args.controller_manager, name, activate=False, timeout_s=args.timeout_s):
            print(f"ERROR: deactivating {name} failed; K unchanged")
            return 1
        print(f"deactivated {name}")
        time.sleep(max(0.0, args.settle_s))

        results = {}
        try:
            for arm, client in clients.items():
                request = SetJointStiffness.Request()
                request.joint_stiffness = values
                reply = call(node, client, request, args.timeout_s, f"set_joint_stiffness {arm}")
                results[arm] = (bool(reply.success), reply.error)
                print(f"  {arm}: success={reply.success} {reply.error}".rstrip())
        finally:
            ok_on = switch(node, args.controller_manager, name, activate=True, timeout_s=args.timeout_s)
            print(f"{'activated' if ok_on else 'ERROR: activating failed for'} {name} "
                  f"({time.monotonic() - t0:.1f} s without control)")

        state = controllers(node, args.controller_manager, args.timeout_s).get(name, "missing")
        all_set = len(results) == len(clients) and all(ok for ok, _ in results.values())
        print(f"{name}: {state}")
        if all_set and state == "active":
            print(f"OK: K {values} on {', '.join(arms)} at {time.strftime('%H:%M:%S')}")
            return 0
        print("FAILED: check the lines above and the T1 log (reflex, libfranka command exception)")
        return 1
    except RuntimeError as error:
        print(f"ERROR: {error}")
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
