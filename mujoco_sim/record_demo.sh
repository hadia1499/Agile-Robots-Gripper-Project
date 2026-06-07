#!/usr/bin/env bash
# record_demo.sh — render the grasp demo offscreen and encode GIF + MP4.
# Usage: ./record_demo.sh [scene.xml]   (default: scenes/scene_cylinder.xml)
# Requires: MuJoCo (osmesa or egl), imageio, imageio-ffmpeg, ffmpeg.
set -euo pipefail
SCENE="${1:-scenes/scene_cylinder.xml}"
OUTDIR="../demo_assets/demo_frames"
export MUJOCO_GL="${MUJOCO_GL:-osmesa}"

echo "[record_demo] rendering $SCENE -> $OUTDIR"
python3 run_sim.py --scene "$SCENE" --render --out "$OUTDIR" --fps 30 \
        --log ../tests_and_benchmarks/run_log.csv --no-viewer

echo "[record_demo] encoding MP4 + GIF with ffmpeg"
ffmpeg -y -framerate 30 -i "$OUTDIR/frame_%04d.png" \
       -c:v libx264 -pix_fmt yuv420p ../demo_assets/demo.mp4
ffmpeg -y -framerate 30 -i "$OUTDIR/frame_%04d.png" \
       -vf "fps=15,scale=640:-1:flags=lanczos" ../demo_assets/demo.gif
echo "[record_demo] done: ../demo_assets/demo.mp4 and demo.gif"
