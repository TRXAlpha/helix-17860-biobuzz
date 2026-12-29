#!/bin/bash
# Tests of the 3D sim. Needs only a JDK.   ./check.sh          physics      ./check.sh shots   TeleopLite shoots from every distance      ./check.sh drive [matches]   it plays matches      ./check.sh fit   learns drive + turret from a log      ./check.sh turret   aim error while driving      ./check.sh cell   do good shots stay in      ./check.sh cpu   ms of CPU per simulated second
cd "$(dirname "$0")" || exit 1
T=../TeamCode/src/main/java/org/firstinspires/ftc/teamcode
rm -rf out-test && mkdir out-test
javac -nowarn -d out-test -sourcepath src:../sim/src test/sim3d/*.java src/sim3d/*.java \
  $T/{Calib,Flywheel,CellVision,Power,ShotTable,MatchLog}.java $T/teleop/lite/*.java || exit 1
c=${C:-Check}; case "$1" in drive) c=Drive; shift;; shots) c=Shots; shift;; fit) c=FitCheck; shift;; turret) c=Turret; shift;; cell) c=Cell; shift;; cpu) c=Cpu; shift;; real) c=Real; shift;; tip) c=Tip; shift;; panel) c=Panel; shift;; auto) c=Auto; shift;; esac
mkdir -p out-test/home/settings && cp robot.properties out-test/home/      # the tests never touch your settings folder
java $JOPT -Dsim3d.home=out-test/home -cp out-test sim3d.$c "$@"
