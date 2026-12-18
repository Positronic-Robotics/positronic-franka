#!/bin/bash
# Fetches the headers and the tests of the shared kinematics core at the commit in shared_kinematics.ref into
# ./shared-kinematics. The tests hold the FR3 joint speed curve numbers (tests/fr3_speed_limits.hpp).
set -euo pipefail
ref=$(head -n 1 shared_kinematics.ref)
git clone --quiet --filter=blob:none --no-checkout https://github.com/Positronic-Robotics/shared-kinematics.git \
  shared-kinematics
git -C shared-kinematics sparse-checkout set include tests
git -C shared-kinematics checkout --quiet "$ref"
