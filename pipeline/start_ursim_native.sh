#!/bin/bash
#
# Launch the native URSim 5.12 simulator on this machine.
#
# Why this wrapper exists:
#   * URSim's Polyscope GUI requires Java 8, but the system default is Java 17. We force
#     Temurin 8 onto PATH/JAVA_HOME just for this process.
#   * URControl is a 32-bit binary that needs the bundled xmlrpc/curl libs. Those .debs
#     didn't install cleanly on Ubuntu 24.04, so we extracted them to <ursim>/extra-libs
#     and start-ursim.sh's LD_LIBRARY_PATH was updated to include that path.
#
# The GUI window opens on the local display. Once it's up, initialize the robot
# (power on + brake release) — the pipeline can also do this over the dashboard (29999).

set -e

# URSim is run from a space-free path: its vendor scripts use unquoted variables, and a
# space in the path (".../IMU calibration/...") breaks dirname/readlink resolution.
URSIM_DIR="/home/demo2/ursim-5.12.6"
JAVA8="/usr/lib/jvm/temurin-8-jdk-amd64"
ROBOT_MODEL="${1:-UR5}"

if [ ! -x "$JAVA8/bin/java" ]; then
    echo "ERROR: Temurin 8 not found at $JAVA8"
    exit 1
fi

export JAVA_HOME="$JAVA8"
export PATH="$JAVA8/bin:$PATH"

echo "Using java: $(java -version 2>&1 | head -1)"
echo "Launching URSim ($ROBOT_MODEL) from $URSIM_DIR ..."
echo "Interfaces will come up on: dashboard 29999, URScript 30002 (and 30001/30003/30004)."

cd "$URSIM_DIR"
exec ./start-ursim.sh "$ROBOT_MODEL"
