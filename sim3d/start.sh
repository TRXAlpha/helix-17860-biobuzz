#!/bin/bash
# Helix 3D sim (Linux, Mac). Needs a JDK 17+.
cd "$(dirname "$0")/.." || exit 1
exec java -Xmx400m $JOPT sim3d/Start.java "$@"
