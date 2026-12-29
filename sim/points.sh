#!/bin/bash
# AUTO POINTS (the OpMode that records the auto points) on the simulated robot
cd "$(dirname "$0")" || exit 1
T=../TeamCode/src/main/java/org/firstinspires/ftc/teamcode
rm -rf out-points && mkdir out-points
javac -nowarn -d out-points -sourcepath src test/PointsCheck.java src/sim/World.java $T/Calib.java $T/Flywheel.java $T/CellVision.java \
  $T/Power.java $T/ShotTable.java $T/MatchLog.java $T/teleop/lite/*.java && java -cp out-points org.firstinspires.ftc.teamcode.teleop.lite.PointsCheck
