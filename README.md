# HELIX 17860 - BIOBUZZ

## Potentiometru turela (V), masurat 29 Dec 2026
- 0.750 - fata
- 1.146 - dreapta (lateral)
- 1.648 - spate
- 0.530 - limita minima
- 2.000 - limita maxima

Valorile sunt in `Calib.java`. Le schimbi de mana? Pune si un `POT_SET` mai mare, altfel robotul poate incarca valorile vechi din `robot_calib.txt`.
Codul opreste turela putin inainte de limite: 0.57 V si 1.91 V.

## AUTO POINTS (group "calibration"): record the points for the autos
0, 0, 0 = the place where you press INIT, not a corner of the field. Put the robot exactly in the start place of the auto, INIT, START.
Drive to each point, let the sticks go, press X. D-pad up / down = other point, O = delete. Hold Triangle = drive test (2 m free, 16 s).
Files: `FIRST/lite_logs/points_red_*` or `points_blue_*` (.txt = points, .csv = every loop). Test in the sim: `sim/points.sh`.

## AUTO RED AUDIENCE / AUTO BLUE FAR (the same auto for the other side): shoot 4, GARDEN, shoot from the other side, PARK
- Start: **left side flat on the audience wall, intake toward the GARDEN, front at the end of the red GARDEN tape** (584 mm from the left wall).
- BLUE is RED turned by 180 deg: left side flat on the far wall, intake toward the blue GARDEN, front at the end of the blue tape.
- All points are at the top of `teleop/lite/AutoAudience.java` (also on the Dashboard): mm, 0 0 = bottom left corner seen from the audience.
- In the 3D sim: `sim3d/start.bat`, MATCH, choose the auto. Many runs with errors: `sim3d/check.sh auto 40` (`JOPT="-Dstart=30 -Dkind=3"`).
