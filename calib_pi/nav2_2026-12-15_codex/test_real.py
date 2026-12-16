"""One guarded 1m real test; requires a person to release the separate keyboard stop."""
import os
from pathlib import Path
import signal
import subprocess
import time

REPO = Path.home() / "hemabot_ros2"
BASE = Path(__file__).resolve().parent
OUT = BASE / time.strftime("tentativa_%Y%m%d_%H%M%S")
DATA = REPO / "calib_pi/mapeamento_2026-12-15"
TOOLS = DATA / "ferramentas"
ENV = dict(os.environ, ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID="77", PYTHONUNBUFFERED="1")


def abort(signum, frame):
    raise KeyboardInterrupt


signal.signal(signal.SIGTERM, abort)
signal.signal(signal.SIGHUP, abort)


def main():
    if "192.168.1.156" not in subprocess.check_output(["hostname", "-I"], text=True).split():
        raise RuntimeError("Wrong robot IP")
    running = subprocess.check_output(["ps", "-eo", "comm="], text=True)
    if any(p.strip().startswith("ros2_control") for p in running.splitlines()):
        raise RuntimeError("A physical controller is already running")
    OUT.mkdir()
    (BASE / "release_enabled").unlink(missing_ok=True)
    print(f"OUTPUT DIRECTORY: {OUT}", flush=True)
    children, streams = [], []

    def start(name, command):
        stream = (OUT / f"real_{name}.log").open("w")
        streams.append(stream)
        child = subprocess.Popen(command, stdout=stream, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True, env=ENV)
        children.append(child)

    def run(name, command, timeout):
        result = subprocess.run(command, env=ENV, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=timeout)
        (OUT / f"real_{name}.log").write_text(result.stdout)
        print(result.stdout, flush=True)
        result.check_returncode()
        return result.stdout

    try:
        print("PREPARING REAL ROBOT: keyboard must remain stopped", flush=True)
        start("bringup", ["ros2", "launch", "minihema_launch", "minihema_launch.py"])
        time.sleep(17)
        controllers = run("controllers", ["ros2", "control", "list_controllers"], 20)
        if not any("diff_controller" in line and "active" in line for line in controllers.splitlines()):
            raise RuntimeError("diff_controller not active")
        run("preflight", ["python3", str(BASE / "check_hardware.py")], 20)
        start("localization", ["ros2", "launch", "d_hospital_navigation2", "localization_launch.py", f"map:={DATA / 'mapa_volta3_5cm.yaml'}", "use_sim_time:=false", f"params_file:={BASE / 'T1.yaml'}"])
        time.sleep(8)
        pose = run("pose", ["python3", str(TOOLS / "claude_acha_pose.py"), "--define"], 240)
        if "AMCL: x" not in pose:
            raise RuntimeError("Initial pose could not be set unambiguously")
        run("preflight_after_pose", ["python3", str(BASE / "check_hardware.py")], 20)
        start("bag", ["ros2", "bag", "record", "-o", str(OUT / f"real_bag_{int(time.time())}"), "/scan", "/odom", "/diff_controller/odom", "/imu_broadcaster/imu", "/joint_states", "/cmd_vel", "/cmd_vel_joy", "/amcl_pose", "/diff_controller/cmd_vel_unstamped", "/parada/liberado", "/tf", "/tf_static"])
        start("navigation", ["ros2", "launch", "d_hospital_navigation2", "navigation_launch.py", "use_sim_time:=false", f"params_file:={BASE / 'T1.yaml'}"])
        run("lifecycle_stability", ["python3", str(BASE / "check_nav_stability.py")], 100)
        guarded_client = OUT / "vai1m_confirmado.py"
        client_source = (TOOLS / "claude_nav/vai1m.py").read_text()
        old_discovery = "gira(4); falta=[k for k in('scan','imu','j','odom') if k not in T]"
        new_discovery = """gira(4)
freshness = {'scan': .7, 'imu': .4, 'j': .5, 'odom': .5}
discovery_deadline = time.time() + 26
while any(k not in T or time.time()-T[k] > age for k,age in freshness.items()) and time.time() < discovery_deadline:
    gira(.1)
falta=[k for k,age in freshness.items() if k not in T or time.time()-T[k] > age]"""
        if client_source.count(old_discovery) != 1:
            raise RuntimeError("Unexpected original client discovery code")
        client_source = client_source.replace(old_discovery, new_discovery)
        ready_marker = "print('aguardando a parada ser liberada (tecla r)...'"
        if client_source.count(ready_marker) != 1:
            raise RuntimeError("Unexpected original client release code")
        chat_gate = f"""print('READY TO ASK OPERATOR: sensors and route checked; waiting for confirmation in chat', flush=True)
chat_deadline = time.time()+600
while not os.path.exists({str(OUT / 'operator_ready')!r}):
    rclpy.spin_once(n, timeout_sec=.05)
    if time.time() > chat_deadline: sys.exit('operator did not confirm readiness')
    if any(time.time()-T[k] > age for k,age in freshness.items()): sys.exit('sensor data became stale while waiting for confirmation')
with open({str(BASE / 'release_enabled')!r}, 'w') as release_file: release_file.write('operator confirmed readiness')
"""
        client_source = client_source.replace(ready_marker, chat_gate + ready_marker)
        guarded_client.write_text("import os\n" + client_source.replace("time.time()+120", "time.time()+600"))
        trial = subprocess.Popen(["python3", "-u", str(guarded_client), "1.0"], env=ENV, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        children.append(trial)
        with (OUT / "real_result.log").open("w") as log:
            for line in trial.stdout:
                print(line, end="", flush=True)
                log.write(line)
                log.flush()
        if trial.wait(timeout=5) != 0:
            raise RuntimeError("Real test refused or failed; see real_result.log")
    finally:
        (BASE / "release_enabled").unlink(missing_ok=True)
        for child in reversed(children):
            if child.poll() is None:
                try:
                    if os.getpgid(child.pid) == child.pid:
                        os.killpg(child.pid, signal.SIGINT)
                    else:
                        child.send_signal(signal.SIGINT)
                except ProcessLookupError:
                    pass
        time.sleep(7)
        for child in reversed(children):
            try:
                if os.getpgid(child.pid) == child.pid:
                    os.killpg(child.pid, signal.SIGKILL)
                elif child.poll() is None:
                    child.kill()
            except ProcessLookupError:
                pass
            child.wait()
        for stream in streams:
            stream.close()
        print("REAL TEST CLOSED: this test's bringup and navigation processes stopped", flush=True)


if __name__ == "__main__":
    main()
