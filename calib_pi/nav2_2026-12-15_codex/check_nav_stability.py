"""Require all navigation lifecycle nodes to remain active for 30 seconds."""
import time

import rclpy
from lifecycle_msgs.srv import GetState

rclpy.init()
node = rclpy.create_node("codex_nav_stability")
names = ("controller_server", "smoother_server", "planner_server", "behavior_server", "bt_navigator", "waypoint_follower", "velocity_smoother")
clients = {name: node.create_client(GetState, f"/{name}/get_state") for name in names}
deadline = time.monotonic() + 60
active_since = None
last_report = 0
try:
    while True:
        futures = {name: client.call_async(GetState.Request()) for name, client in clients.items() if client.service_is_ready()}
        end = time.monotonic() + 2
        while any(not future.done() for future in futures.values()) and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        states = {name: future.result().current_state.label if future.done() and future.result() else "no response" for name, future in futures.items()}
        ready = len(states) == len(names) and all(state == "active" for state in states.values())
        now = time.monotonic()
        if ready and active_since is None:
            active_since = now
            print("All seven navigation nodes active; observing 30 seconds", flush=True)
        if active_since is not None:
            if not ready:
                raise RuntimeError(f"Navigation lost active state: {states}")
            if now - active_since >= 30:
                print("NAV STABILITY PASSED: all seven nodes continuously active for 30s", flush=True)
                break
        elif now > deadline:
            raise RuntimeError(f"Navigation did not finish activation: {states}")
        if now - last_report > 10:
            print(states, flush=True)
            last_report = now
        end = time.monotonic() + 1
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
finally:
    node.destroy_node()
    rclpy.shutdown()
