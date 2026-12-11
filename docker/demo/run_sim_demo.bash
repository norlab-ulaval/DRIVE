#!/bin/bash
# Headless DRIVE protocol demo on the upstream point-mass simulator (ros/launch/sim_demo.launch.py).
# A scripted operator (drive_operator.py) replaces the Foxglove panel and the joystick.

source /opt/ros/$ROS_DISTRO/setup.bash
source /home/ws/install/setup.bash

OUT=/home/ws/drive_datasets
sudo mkdir -p $OUT && sudo chown -R $(id -u):$(id -g) $OUT

echo "[demo] launching drive_ros sim_demo.launch.py (twist_mux + drive_ros_bridge + point_mass_sim + p_controller)"
ros2 launch drive_ros sim_demo.launch.py > /tmp/sim_demo.log 2>&1 &
LAUNCH_PID=$!

python3 /home/ws/docker/demo/drive_operator.py 2>&1 | grep --line-buffered "\[demo\]"
OP_RC=${PIPESTATUS[0]}

kill -INT $LAUNCH_PID 2>/dev/null; sleep 3; kill -9 $LAUNCH_PID 2>/dev/null
pkill -f drive_ros_bridge.py 2>/dev/null; pkill -f point_mass_sim.py 2>/dev/null; pkill -f p_controller.py 2>/dev/null; pkill -f twist_mux 2>/dev/null

echo "[demo] --- drive_ros_bridge log excerpt ---"
grep -E "Sampling next command|Going back|Goal reached|Target number|Confirmed geofence|Starting drive|Stopped|Error|Traceback" /tmp/sim_demo.log | sed 's/^/[demo]   /' | head -60

DS=$(ls -d $OUT/*/node_data 2>/dev/null | tail -1)
python3 - "$DS" "$OP_RC" <<'EOF'
import sys, pathlib
import pandas as pd
ds, op_rc = sys.argv[1], int(sys.argv[2])
p = pathlib.Path(ds) if ds else None
if p is None or not p.is_dir():
    print("[demo] no dataset written"); print("[demo] Part B (sim) RESULT: FAIL"); sys.exit(1)
print(f"[demo] dataset: {p}")
for f in sorted(p.glob("*.csv")):
    print(f"[demo]   {f.name}: {len(pd.read_csv(f))} rows")
if not (p / "steps.csv").exists():
    print("[demo] steps.csv missing (no drive step executed)"); print("[demo] Part B (sim) RESULT: FAIL"); sys.exit(1)
steps = pd.read_csv(p / "steps.csv")
print("[demo] steps.csv:")
print(steps.to_string(index=False, float_format=lambda v: f"{v:.3f}"))
completed = steps[steps.completion_status == "completed"]
figs = sorted(x.name for x in (p / "figs").glob("*")) if (p / "figs").is_dir() else []
print(f"[demo] figures: {figs}")
v, w = completed.commanded_linear_velocity, completed.commanded_angular_velocity
print(f"[demo] completed steps: {len(completed)}; v in [{v.min():.2f}, {v.max():.2f}] m/s, w in [{w.min():.2f}, {w.max():.2f}] rad/s")
pos = pd.read_csv(p / "positions.csv")
ok = op_rc == 0 and len(completed) >= 15 and len(pos) > 100 and len(figs) > 0
print(f"[demo] Part B (sim) RESULT: {'PASS' if ok else 'FAIL'}")
sys.exit(0 if ok else 1)
EOF
