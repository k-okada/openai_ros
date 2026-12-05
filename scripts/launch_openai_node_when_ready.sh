#!/bin/bash
# Waits for a local llama-server's /health endpoint to come up, then execs
# openai_node.py -- so the node's own setup() (which calls client.models.list()
# at startup, see ros2_node.py/ros1_node.py) doesn't run against a server
# that's still downloading/loading the model. First launch of a new model
# can take minutes (GGUF download); a cached relaunch is usually ready in
# seconds.
#
# Used from openai.launch.xml (ROS2) and openai.launch (ROS1)'s local_llm
# option -- the trailing args this script forwards to openai_node.py are
# each launch file's own flavor (ROS2 `--ros-args -p key:=value`, ROS1
# `_key:=value` private params), this script itself only picks which
# launcher invokes it.
set -euo pipefail

PORT="$1"
TIMEOUT="$2"
shift 2

start=$SECONDS
until curl -sf "http://localhost:${PORT}/health" >/dev/null 2>&1; do
  if [ $(( SECONDS - start )) -ge "$TIMEOUT" ]; then
    echo "launch_openai_node_when_ready: llama-server on port ${PORT} did not become ready within ${TIMEOUT}s" >&2
    exit 1
  fi
  sleep 2
done

if [ "${ROS_VERSION:-1}" = "2" ]; then
  exec ros2 run openai_ros openai_node.py "$@"
else
  exec rosrun openai_ros openai_node.py "$@"
fi
