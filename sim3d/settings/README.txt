This folder is the robot's /sdcard/FIRST/settings folder, for the sim.
Copy robot_calib.txt and shot_table.csv from the robot into it. The code in the sim then uses the real calibration.
With 3 or more points over 60 cm in shot_table.csv, the sim also works out the shot angle and the shot speed of the real robot from it.
Copy a TeleopLite match log (/sdcard/FIRST/lite_logs/lite_*.csv) into it too: the sim learns from it how fast your robot really drives and turns.
These files stay on your PC. Git ignores them.
