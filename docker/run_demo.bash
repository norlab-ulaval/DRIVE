#!/bin/bash
# Entry point of osrr/norlab-ulaval__drive:demo. Argument: all (default) | eval | sim
MODE=${1:-all}
RC=0
if [ "$MODE" = all ] || [ "$MODE" = eval ]; then
  echo "[demo] ===== Part A: paper motion models on the published DRIVE datasets ====="
  python3 /home/ws/docker/eval/evaluate_paper_models.py --data /home/ws/paper_datasets || RC=1
fi
if [ "$MODE" = all ] || [ "$MODE" = sim ]; then
  echo "[demo] ===== Part B: DRIVE ROS 2 protocol on the point-mass simulator ====="
  bash /home/ws/docker/demo/run_sim_demo.bash || RC=1
fi
echo "[demo] RESULT: $([ $RC = 0 ] && echo PASS || echo FAIL)"
exit $RC
