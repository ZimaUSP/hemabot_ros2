"""Check recorded commands and odometry after the aborted physical test."""
import json
import math
from pathlib import Path
import sqlite3

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

out = Path(__file__).resolve().parent
summaries = []
for database in sorted(out.rglob("real_bag_*/*.db3")):
    connection = sqlite3.connect(f"file:{database}?mode=ro", uri=True)
    topics = {row[0]: (row[1], get_message(row[2])) for row in connection.execute("SELECT id, name, type FROM topics")}
    commands, odometry, timing = [], [], {}
    for topic, timestamp, data in connection.execute("SELECT topic_id, timestamp, data FROM messages ORDER BY timestamp"):
        name, kind = topics[topic]
        stats = timing.setdefault(name, {"count": 0, "first_ns": timestamp, "last_ns": timestamp, "max_gap_s": 0.0})
        stats["count"] += 1
        stats["max_gap_s"] = max(stats["max_gap_s"], (timestamp - stats["last_ns"]) / 1e9)
        stats["last_ns"] = timestamp
        if name not in ("/diff_controller/cmd_vel_unstamped", "/odom"):
            continue
        message = deserialize_message(data, kind)
        if name == "/diff_controller/cmd_vel_unstamped":
            commands.append((message.linear.x, message.angular.z))
        else:
            position = message.pose.pose.position
            odometry.append((position.x, position.y))
    summary = {"bag": database.parent.name, "controller_commands": len(commands), "nonzero_commands": sum(abs(v) + abs(w) > 1e-6 for v, w in commands), "max_abs_linear_command": max((abs(v) for v, w in commands), default=None), "max_abs_angular_command": max((abs(w) for v, w in commands), default=None), "odometry_samples": len(odometry), "odometry_displacement_m": math.dist(odometry[0], odometry[-1]) if odometry else None}
    summaries.append(summary)
    summary["topic_timing"] = timing
    summary["last_controller_command"] = commands[-1] if commands else None
    connection.close()
(out / "real_bag_summary.json").write_text(json.dumps(summaries, indent=2))
print(json.dumps([{**{key: value for key, value in summary.items() if key != "topic_timing"}, "max_gap_by_topic_s": {name: timing["max_gap_s"] for name, timing in summary["topic_timing"].items() if name in ("/imu_broadcaster/imu", "/joint_states", "/odom")}} for summary in summaries], indent=2))
