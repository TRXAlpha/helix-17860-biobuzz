#!/bin/bash
# TELEOP SAFE vs TELEOP LITE on the simulated robot. Needs only a JDK. Not part of the robot build.
#   ./lite.sh                      the tests, sensor noise 1
#   JOPT=-Dseed=7 ./lite.sh        the same tests with other noise. A test that only passes with seed 1 proves nothing
cd "$(dirname "$0")" || exit 1
T=../TeamCode/src/main/java/org/firstinspires/ftc/teamcode
rm -rf out-lite && mkdir out-lite
javac -nowarn -d out-lite -sourcepath src src/sim/LiteTest.java src/sim/World.java \
  $T/Calib.java $T/Flywheel.java $T/CellVision.java $T/Power.java $T/ShotTable.java $T/MatchLog.java \
  $T/teleop/safe/*.java $T/teleop/lite/*.java && java $JOPT -cp out-lite sim.LiteTest
