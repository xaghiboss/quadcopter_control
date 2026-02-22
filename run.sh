#!/bin/bash

echo "Building Quadcopter Control Simulation..."
./build.sh

echo "Running Simulation..."
echo "Open MeshCat URL in browser to view visualization."
echo ""
./bazel-bin/quadcopter_sim