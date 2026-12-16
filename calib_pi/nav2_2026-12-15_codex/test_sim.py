"""Compare the handoff's Nav2 variants using simulated sensors, without motor hardware."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import yaml


REPO = Path.home() / "hemabot_ros2"
DATA = REPO / "calib_pi/mapeamento_2026-12-15"
TOOLS = DATA / "ferramentas"
OUT = Path(__file__).resolve().parent
ENV = dict(os.environ, ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID="92")


def abort(signum, frame):
    raise KeyboardInterrupt


signal.signal(signal.SIGTERM, abort)
signal.signal(signal.SIGHUP, abort)


def main():
    processes = subprocess.check_output(["ps", "-eo", "comm="], text=True)
    if any(p.strip().startswith("ros2_control") for p in processes.splitlines()):
        raise RuntimeError("Physical controller is running; simulation refused")
    OUT.mkdir(exist_ok=True)
    urdf = OUT / "robot.urdf"
    with urdf.open("w") as stream:
        subprocess.run(["xacro", str(REPO / "install/d_hospital_description/share/d_hospital_description/urdf/d_hospital.xacro")], stdout=stream, check=True, env=ENV)
    results = []
    for variant in sys.argv[1:] or ["T1", "T2", "T3"]:
        params = yaml.safe_load((REPO / "src/d_hospital_navigation2/config/nav2_params_minihema.yaml").read_text())
        controller = params["controller_server"]["ros__parameters"]
        controller["general_goal_checker"]["xy_goal_tolerance"] = 0.15
        dwb = controller["FollowPath"]
        dwb["xy_goal_tolerance"] = 0.15
        for layer in ("local_costmap", "global_costmap"):
            params[layer][layer]["ros__parameters"]["inflation_layer"]["inflation_radius"] = 0.25
        if variant == "T1":
            dwb["critics"].remove("GoalAlign")
        elif variant in ("T2", "T3"):
            dwb["PathAlign.forward_point_distance"] = -0.3
            dwb["GoalAlign.forward_point_distance"] = -0.3
        else:
            raise ValueError(variant)
        if variant == "T3":
            dwb["sim_time"] = 2.5
            dwb["max_vel_theta"] = 0.25
        config = OUT / f"{variant}.yaml"
        config.write_text(yaml.safe_dump(params, sort_keys=False))
        children = []
        streams = []

        def start(name, args, extra_env=None):
            stream = (OUT / f"{variant}_{name}.log").open("w")
            streams.append(stream)
            child = subprocess.Popen(args, stdout=stream, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True, env=dict(ENV, **(extra_env or {})))
            children.append(child)
            return child

        print(f"START {variant}: localhost only, domain 92, simulated sensors", flush=True)
        try:
            start("robot", ["python3", str(TOOLS / "claude_nav/robo_falso.py"), str(DATA / "mapa_volta3_5cm.yaml")])
            start("tf", ["ros2", "run", "robot_state_publisher", "robot_state_publisher", str(urdf)])
            start("mux", ["ros2", "run", "twist_mux", "twist_mux", "--ros-args", "--params-file", str(REPO / "src/d_hospital_teleop/config/twist_mux.yaml"), "-r", "/cmd_vel_out:=/diff_controller/cmd_vel_unstamped"])
            start("localization", ["ros2", "launch", "d_hospital_navigation2", "localization_launch.py", f"map:={DATA / 'mapa_volta3_5cm.yaml'}", "use_sim_time:=false", f"params_file:={config}"])
            time.sleep(9)
            pose = subprocess.run(["python3", str(OUT / "set_sim_pose.py")], text=True, capture_output=True, timeout=15, env=ENV)
            (OUT / f"{variant}_pose.log").write_text(pose.stdout + pose.stderr)
            print(pose.stdout.strip(), flush=True)
            pose.check_returncode()
            start("navigation", ["ros2", "launch", "d_hospital_navigation2", "navigation_launch.py", "use_sim_time:=false", f"params_file:={config}"])
            time.sleep(14)
            start("stop", ["python3", str(OUT / "sim_stop.py")])
            try:
                trial = subprocess.run(["python3", "-u", str(TOOLS / "claude_nav/vai1m.py"), "1.0"], text=True, capture_output=True, timeout=60, env=ENV)
            except subprocess.TimeoutExpired as exc:
                output = exc.stdout or b""
                errors = exc.stderr or b""
                trial = subprocess.CompletedProcess(exc.cmd, 124, output.decode() if isinstance(output, bytes) else output, errors.decode() if isinstance(errors, bytes) else errors)
            (OUT / f"{variant}_result.log").write_text(trial.stdout + trial.stderr)
            print(trial.stdout.strip(), flush=True)
            if trial.stderr:
                print(trial.stderr[-1500:], flush=True)
            results.append({"variant": variant, "returncode": trial.returncode, "output": trial.stdout, "stderr": trial.stderr})
        finally:
            for child in reversed(children):
                try:
                    os.killpg(child.pid, signal.SIGINT)
                except ProcessLookupError:
                    pass
            time.sleep(5)
            for child in reversed(children):
                try:
                    os.killpg(child.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                child.wait()
            for stream in streams:
                stream.close()
            (OUT / "results.json").write_text(json.dumps(results, ensure_ascii=False, indent=2))
            print(f"STOP {variant}: simulation processes closed", flush=True)


if __name__ == "__main__":
    main()
