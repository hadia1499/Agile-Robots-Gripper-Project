# Headless MuJoCo simulation image (software OSMesa rendering, no GPU needed).
FROM python:3.11-slim

ENV MUJOCO_GL=osmesa \
    PYOPENGL_PLATFORM=osmesa \
    DEBIAN_FRONTEND=noninteractive

# OSMesa + ffmpeg for offscreen rendering and video encoding.
RUN apt-get update && apt-get install -y --no-install-recommends \
        libosmesa6 libosmesa6-dev libgl1-mesa-glx libglfw3 \
        ffmpeg patchelf && \
    rm -rf /var/lib/apt/lists/*

WORKDIR /app
COPY mujoco_sim/requirements.txt /app/requirements.txt
RUN pip install --no-cache-dir -r /app/requirements.txt

COPY . /app
WORKDIR /app/mujoco_sim

# Default: run the cylinder grasp headless and report success.
CMD ["python3", "run_sim.py", "--scene", "scenes/scene_cylinder.xml", \
     "--log", "/app/tests_and_benchmarks/run_log.csv", "--no-viewer"]
