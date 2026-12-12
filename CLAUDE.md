# CLAUDE.md

## What this is

Official code of "Robust, Occlusion-aware Pose Estimation for Objects Grasped by
Adaptive Hands" (Wen et al., ICRA 2020). Depth-only 6D pose estimation of an object
held by a Yale T42 adaptive hand: the hand state (finger angles) is estimated by
PSO against the point cloud, the hand's points are removed, Super4PCS (with PPF
features) generates object pose hypotheses which are clustered, ICP-refined,
pruned by physical reasoning (collision / non-touching with the hand) and by
depth rendering (OpenGL), and the best is selected by LCP score.

## Layout

- `src/perception/` catkin package `icra20_manipulation_pose`: `Hand.cpp` (hand
  model from URDF, PSO finger matching), `PoseEstimator.cpp` (Super4PCS hypotheses,
  clustering, ICP, collision/render pruning, selection), `ConfigParser.cpp`,
  `Utils.cpp`. Apps in `src/app/`: `main_realdata_auto` (one RGB-D frame),
  `run_real_all` (whole dataset, hard-coded paths), `computePPF`.
- `src/depth_sim/` catkin package `bowen_depth_sim`: GLUT/GLEW depth renderer
  (PCL simulation derivative). Shaders are found via `ros::package::getPath`.
- `src/OpenGR_4pcs/`: vendored OpenGR/Super4PCS; only its headers are used (no
  package.xml, catkin ignores it).
- `config_autodataset.yaml`: all parameters plus absolute paths of the author's machine.
- `example/`: one real frame (ellipse) without GT. `scripts/eval_all.py`: ADI
  recall evaluation (open3d, python3).

## Build / run (upstream)

ROS Kinetic, PCL 1.9, OpenCV, yaml-cpp: `bash build.sh; source devel/setup.bash;
rosrun icra20_manipulation_pose main_realdata_auto <config.yaml>`. Needs a running
roscore (ConfigParser does `rosparam load` + `ros::NodeHandle`) and an X display
(GLUT window). Outputs `best.obj`, `hand.ply`, `scene_normals.ply`,
`model2scene.txt` (object pose in camera frame) to `out_dir`.

## Docker (replication)

- `Dockerfile`: `ros:melodic-perception-bionic` (PCL 1.8.1). `docker/build_ws.sh`
  patches only the in-image copy: relinks `src/CMakeLists.txt` (symlink to Kinetic's
  toplevel.cmake), relaxes `find_package(PCL 1.9)`, drops
  `MovingLeastSquares::setNumberOfThreads` (PCL >= 1.9) and includes
  `pcl/surface/impl/mls.hpp` (MLS<PointSurfel> not precompiled in 1.8).
- `docker/fetch_data.sh <data> [--real]`: meshes/PPF (168 MB), real dataset (420 MB).
- `docker/run_demo.sh` (default CMD): starts roscore + Xvfb (Mesa swrast), writes a
  config per frame, runs the bundled example and N_PER_OBJECT real frames per
  object, scores them with `docker/adi_eval.py` (numpy-only ADI, recall at 5 mm),
  prints `[demo] RESULT: PASS|FAIL` (PASS if overall recall >= MIN_RECALL, 0.5).
- The binary segfaults at process exit in freeglut/Mesa teardown
  (`fgDeinitialize -> XCloseDisplay -> swrast_dri`), after all outputs are written;
  the demo judges success by the outputs (exit codes 139/134 are logged).
- Hard-coded `/home/bowen/debug` is created in the image.

```
docker build --progress=plain -t osrr/wenbowen123__icra20-hand-object-pose:demo .
bash docker/fetch_data.sh <data> --real
docker run --rm --name osrr_icra20hop -e NVIDIA_VISIBLE_DEVICES=void -v <data>:/data osrr/wenbowen123__icra20-hand-object-pose:demo
```

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/wenbowen123__icra20-hand-object-pose:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/wenbowen123__icra20-hand-object-pose:demo osrr/wenbowen123__icra20-hand-object-pose:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
