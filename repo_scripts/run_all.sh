#!/usr/bin/env bash
# run_all.sh — reproduce the simulation results end to end (Linux/macOS).
# From the repository root:  bash repo_scripts/run_all.sh
set -euo pipefail
cd "$(dirname "$0")/.."
export MUJOCO_GL="${MUJOCO_GL:-osmesa}"

echo "== 1/4  grasp on each scene =="
for s in model.xml scenes/scene_cube.xml scenes/scene_cylinder.xml scenes/scene_bottle.xml; do
  ( cd mujoco_sim && python3 run_sim.py --scene "$s" --log "../tests_and_benchmarks/run_${s//\//_}.csv" --no-viewer )
done

echo "== 2/4  controller unit tests =="
( cd control/tests && python3 -m pytest -q )

echo "== 3/4  10-object benchmark =="
( cd tests_and_benchmarks && python3 benchmark_script.py )

echo "== 4/4  render demo (cylinder) =="
( cd mujoco_sim && ./record_demo.sh scenes/scene_cylinder.xml ) || \
  echo "  (skipped render — ffmpeg/imageio not available)"

echo "Done. See tests_and_benchmarks/ and demo_assets/."
