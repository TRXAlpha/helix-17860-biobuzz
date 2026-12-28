#!/bin/bash
# WHOLE MATCHES on random robots (sim.MatchTest). Needs only a JDK. Not part of the robot build.
#   ./match.sh            40 matches
#   ./match.sh 200 1000   200 matches, seeds 1000-1199
#   JOPT=-Dv=true ./match.sh 20      one line per match        JOPT=-Doff=slip,glitch   without that trouble
cd "$(dirname "$0")" || exit 1
T=${T:-../TeamCode/src/main/java/org/firstinspires/ftc/teamcode}; O=${O:-out-match}
rm -rf "$O" && mkdir "$O"
javac -nowarn -d "$O" -sourcepath src src/sim/MatchTest.java src/sim/World.java \
  $T/Calib.java $T/Flywheel.java $T/CellVision.java $T/Power.java $T/ShotTable.java $T/MatchLog.java \
  $T/teleop/lite/*.java && java $JOPT -cp "$O" sim.MatchTest "$@"
