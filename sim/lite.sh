#!/bin/bash
# TELEOP SAFE vs TELEOP LITE on the simulated robot. Needs only a JDK. Not part of the robot build.
cd "$(dirname "$0")" || exit 1
T=../TeamCode/src/main/java/org/firstinspires/ftc/teamcode
rm -rf out-lite && mkdir out-lite
javac -nowarn -d out-lite -sourcepath src src/sim/LiteTest.java src/sim/World.java \
  $T/Calib.java $T/Flywheel.java $T/CellVision.java $T/Power.java $T/ShotTable.java $T/MatchLog.java \
  $T/teleop/safe/*.java $T/teleop/lite/*.java && java -cp out-lite sim.LiteTest
