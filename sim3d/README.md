# Helix 3D sim: driver practice at home

Your real TeamCode drives a 3D Helix robot on the BIOBUZZ field. Nothing in TeamCode is changed.

## Start
1. Windows: double-click `sim3d/start.bat`. It uses the Java of Android Studio. No internet, no Gradle.
   Linux / Mac: `sim3d/start.sh`.
2. The page opens by itself (http://localhost:8017). Use Chrome or Edge.
3. Plug in the PS5 controller by USB. Press a button on it. Press Start.

Changed the code? Press **Reload my code** (about 3 s). Hold OPTIONS on the controller = start again.

| Mode | What it does |
|---|---|
| Free, no clock | Drive and shoot. `B` puts 4 POLLEN into the robot, for shooting drills |
| TeleOp 2:00 | Clock, score, result saved in `runs.csv` |
| Full match | Your auto (0:30), change over (0:08), your TeleOp (2:00) |

`V` changes the camera. **Driver** is the view from the ALLIANCE AREA: practice with this one. All keys: Menu -> Keys and controller.

## How close is it to the real robot? (29 Dec, 47 minutes of real logs)
The logs with their motor powers and volts drive the sim robot blind. Part of the logs was kept back for the test.

| | Real robot | Sim before | Sim now |
|---|---|---|---|
| Full stick, m/s after 0.3 / 0.6 / 0.9 / 1.2 s | 0.62 / 1.01 / 1.22 / 1.33 | about right, a bit fast | 0.62 / 1.00 / 1.22 / 1.34 |
| Turn on the spot at full stick | 110-140 deg/s, it varies a lot | 165 | 140 |
| Turns around a point ... ahead of the drive wheels | about 85 mm | 0 | 50-75 mm |
| Flywheel speed, typical miss | | 61 ticks/s | 9 ticks/s |
| Turret after 0.5 s blind, typical miss | | 2.5 deg | 2.2 deg |
| Camera sees the tags at 1.7 / 1.9 / 2.1 m | 69 / 41 / 15 % | 100 % up to 3.5 m | 89 / 52 / 35 % (still a bit too good) |
| Balls that bounce out of the CELL again | 0 (team) | 10 % | 0 of 1600 |
| The HIVE tips at (4 fast + 4 fast) | about 7, sometimes 6 (team) | 8 | 7 in 63 %, 8 in 38 % |
| ... balls one by one / hard shots | | 8 / 8 | 7 (6 in 18 %) / 6 (7 in 39 %) |
| AUTO RED AUDIENCE: balls from the GARDEN, time left | all 4, 6 s | 1-2, 6 s | 4, 6 s |

Drive, blind: 3.6 cm off after 0.6 s, 17 cm after 2 s (real robots also hit walls, balls and people: a simple formula is not better).
Test it yourself: `./check.sh real - FOLDER_WITH_LOGS`. Learn: `./check.sh real TRAIN_FOLDER TEST_FOLDER`.
The test driver and the space bar shoot with **L2 + L1**, as in the logs (233 times L2, 96 % with L1, R2 never).
Still a guess: shot angle and scatter, bounce on tiles and walls, how often a shot misses. No log shows where a ball lands: film 20 shots.

## Make it match the real robot
A wrong number here teaches the driver a wrong habit. So measure, in this order:

1. **How fast it drives.** Best: copy a TeleopLite match log from the robot into `sim3d/settings/` and start the sim (or press RELOAD).
   `adb pull /sdcard/FIRST/lite_logs`. The sim learns speed, pull, friction and turning from it, how fast and how late the turret is, and how often the pot, the Pinpoint and the loop make trouble. It writes all that into `robot.properties` and tells you what it found: this is also a check-up of the real robot. It needs about one minute of real driving, partly at full stick.
   Without a log: film the robot. Full stick from a stop, seconds for 4 tiles (`DRIVE_T`). Full stick on the spot, seconds for 5 turns (`TURN_T`). Type both into the Menu.
2. **Shot distance and angle.** Best: copy `shot_table.csv` from the robot to `sim3d/settings/`. With 3 points over 60 cm, the sim works out both.
   Without a table: find the distance where the fixed speed puts balls in the middle of the CELL. Then film one shot from the side for the angle.
3. **How often it misses.** 20 shots from one place. Raise "Shot scatter" until the sim misses as often.
4. **Mass and balance point.** A scale, and a pipe under the robot.
5. **Balls.** Drop a POLLEN from 100 cm, roll one on the tiles. `BOUNCE_*` and `ROLL_M`.

All numbers are in `robot.properties`. Each one says where it comes from: `[CODE]`, `[PHOTO]`, `[SPEC]` or `[GUESS]`.

## The turret is not perfect, as on the real robot
`REAL_FAULTS = 1` (Menu) turns on what the 21 Dec match logs show: the pot gear is about 20 deg off and slips on, pot spikes, wrong Pinpoint poses, wrong pictures. `ODO_FREEZE_MIN`: sometimes the Pinpoint stops answering. Then the turret loses the CELL and the Driver Station says ODOMETRY FROZEN: use a fixed spot, or start the OpMode again.

The Menu shows which TeleopLite build drives. To compare with an older build: `start.bat --code d118c39` (build 18) or `--code f792ba1` (build 19). Your files do not change.

| Sim, same drive, same faults | build 18 | build 20 |
|---|---|---|
| Aim within 3 deg while driving | 18 % | 52 % |
| Aim within 3 deg standing | 23 % | 83 % |
| Jumps per minute | 4.0 | 0.2 |

## What is simulated
- Balls: weight, bounce, spin, sliding, rolling, air drag, ball on ball, ball on robot, balls that go into the CELL and bounce out.
- HIVES: a real seesaw. Nobody counts balls. It tips when they weigh enough: mostly at 7 POLLEN, sometimes at 6 (more often with hard shots) or 8, as the team sees it. With the 3 NECTAR of the start: 2 to 4 POLLEN. `./check.sh tip` counts it, `TIP_POLLEN` changes it.
- Robot: motor curves, friction and drag of the gears (under about 0.15 power it does not move), wheel grip and slip, weight shift, walls, the leaning frame legs, a ball that jams the robot.
- Turret (stiction, dead time, hard stops), flywheel dip per ball, battery sag, the REV pot curve, Pinpoint, Limelight (range, angle, blur, delay, tags hidden behind the frame), hub loop time, controller delay.
- Match clock, score, PARK. The Helix robot cannot take NECTAR, so the human player adds one only when you press `N`.
- A NECTAR does not fit under the roller. It can block the mouth. Press Circle and drive back.

## What is NOT simulated
- Other robots. Penalties. Defense.
- Shape details: the robot is a simple model from the notebook photos.
- Putting balls into a FLOWER on purpose works only if a shot falls in.
- `intake` and `stagiu` have swapped names in the robot configuration (as TeleopLite says). OpModes that do not swap them push balls the wrong way here too.

## Files
`src/sim3d/Phys.java` physics, `Sim.java` robot + match, `Main.java` + `Web.java` page and clock, `web/` picture. `src/sim`, `src/com`, `src/org` replace some FTC stand-ins of `../sim/src`.
Tests: `./check.sh` (physics), `./check.sh auto 20` (the autos), `./check.sh real` (against real logs), `./check.sh fit` (the log learner), `./check.sh shots` (hits by distance), `./check.sh drive 8` (TeleopLite plays matches).

Sources: Competition Manual sections 9 and 10, AndyMark ball weights, field numbers from [leelening/ftc-sim](https://github.com/leelening/ftc-sim) (MIT), AprilTag patterns (BSD-2-Clause, University of Michigan), [three.js](https://threejs.org) (MIT, `web/THREE-LICENSE`).
