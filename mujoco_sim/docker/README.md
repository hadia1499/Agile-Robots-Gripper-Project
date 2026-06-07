# Docker (headless MuJoCo)

Build and run the simulation with no local Python/GL setup:

```bash
# from the repository root
docker build -f mujoco_sim/docker/Dockerfile -t gripper-sim .
docker run --rm gripper-sim
```

This runs the cylinder grasp headless and prints the grasp result. To render
the demo inside the container, override the command:

```bash
docker run --rm -v "$PWD/demo_assets:/app/demo_assets" gripper-sim \
    bash -c "./record_demo.sh scenes/scene_cylinder.xml"
```
