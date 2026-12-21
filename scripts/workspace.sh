#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
image=tdafe-round2:humble-classic
case "${1:-}" in
  image)
    exec docker build -t "$image" revision_round2/container
    ;;
  build)
    command='export MAKEFLAGS=-j3
      colcon build --base-paths src --parallel-workers 3 --cmake-args -DBUILD_TESTING=OFF'
    ;;
  test)
    # ROS launch_testing imports each test by basename. Two packages use
    # test_launch_files.py, so give each package its own pytest process.
    command='source install/setup.bash
      for suite in src/fl-dag/*/test src/multi_robot/test/test_tf_bridge_configuration.py
      do
        python3 -m pytest -q "$suite"
      done'
    ;;
  *)
    echo "Usage: bash scripts/workspace.sh {image|build|test}" >&2
    exit 2
    ;;
esac
exec docker run --rm --user "$(id -u):$(id -g)" \
  -v /etc/passwd:/etc/passwd:ro -v /etc/group:/etc/group:ro \
  -v "$PWD:$PWD" -w "$PWD" -e HOME=/tmp -e ROS_LOCALHOST_ONLY=1 \
  -e TURTLEBOT3_MODEL=burger -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  "$image" bash -ec "test -f src/fl-dag/fl_dag/package.xml && test -w . || {
    echo 'Docker cannot see a writable repository. Clone under your Linux home directory.' >&2
    exit 1
  }
  source /opt/ros/humble/setup.bash
$command"
