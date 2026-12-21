#!/bin/bash
# MATCH LOG -> SIM. Needs only a JDK. Not part of the robot build.
#   ./fit.sh path/to/lite_blue_1221_101500.csv   fit the sim to the robot, save fit.properties, replay the match
#   ./fit.sh --test                              self-test on a simulated "mystery robot"
# Get logs from the robot first:  adb pull /sdcard/FIRST/lite_logs
cd "$(dirname "$0")" || exit 1
T=../TeamCode/src/main/java/org/firstinspires/ftc/teamcode
rm -rf out-fit && mkdir out-fit
javac -nowarn -d out-fit -sourcepath src src/sim/Fit.java src/sim/FitTest.java src/sim/World.java \
  $T/Calib.java $T/Flywheel.java $T/CellVision.java $T/Power.java $T/ShotTable.java $T/MatchLog.java \
  $T/teleop/lite/*.java || exit 1
if [ "$1" = "--test" ]; then java -cp out-fit sim.FitTest; else java -cp out-fit sim.Fit "$(realpath "$1")" "${@:2}"; fi
