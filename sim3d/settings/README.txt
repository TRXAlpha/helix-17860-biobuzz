This folder is the robot's /sdcard/FIRST/settings folder, for the sim.
Copy robot_calib.txt and shot_table.csv from the robot into it. The code in the sim then uses the real calibration.
With 3 or more points over 60 cm in shot_table.csv, the sim also works out the shot angle and the shot speed of the real robot from it.
These files stay on your PC. Git ignores them.
