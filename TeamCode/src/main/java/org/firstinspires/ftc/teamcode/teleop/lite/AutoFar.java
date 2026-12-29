package org.firstinspires.ftc.teamcode.teleop.lite;

import com.acmerobotics.dashboard.config.Config;

/**
 * AUTO RED FAR + AUTO BLUE AUDIENCE: the other side of the HIVE. Field numbers: see AutoAudience.
 *
 * At the start our CELL on this side is DOWN: nothing can go in before the partner tips the HIVE. So: wait on target, shoot 4 the moment it comes up,
 * then backward into the LOADING ZONE. No tip: straight to the PARK, the 4 POLLEN stay for the TeleOp.
 *
 * START (photo of 29 Dec): intake flat on the far wall, between the corner and the FLOWER, about 58 cm from the left wall to the robot. Not in the LOADING ZONE (G304).
 */
@Config
public abstract class AutoFar extends AutoAudience {
    public static double START_X = 820, START_Y = 3246, START_H = 90;  // 3246 = front on the far wall. x from the photo
    public static double CELL_X = 1505, CELL_Y = 2230;                 // the CELL on this side
    public static double UP_S = 0.25;                                  // the camera must see it up for this long
    public static double LINE_Y = 2880;                                // out from the wall to here, turn. The same line goes to the balls and to the PARK
    public static double SWEEP_X = 0;                                  // 1300 = first drive out to here for loose balls (+2.5 s). In the sim there are none: 4 POLLEN do not tip it back
    public static double PARK_X = 130;                                 // back at the left wall, intake to the field, in the LOADING ZONE
    public static double NO_TIP_S = 23.5, PARK_AT_S = 25.3;                // no tip until here: PARK. From PARK_AT_S on only the PARK counts

    private double up;
    private boolean shot;

    @Override double[] place() { return new double[]{START_X, START_Y, START_H}; }
    @Override double[] cell() { return new double[]{CELL_X, CELL_Y}; }

    @Override
    void late(double t) {
        if (t > NO_TIP_S && step == 1) next(3);
        else if (t > PARK_AT_S && step == 10) next(3);
        else if (t > PARK_AT_S && step == 5) next(6);
    }

    @Override
    void steps(double dt) {
        double[] c = toStart(CELL_X, CELL_Y);
        noScan = step == 1;
        switch (step) {
            case 1:                                                    // 1 = wait, 10 = shoot (the same number as in AutoAudience)
                say("wait: the partner must tip the HIVE");
                up = seesOpen() ? up + dt : 0;
                if (up > UP_S) next(10);
                else if (up == 0) aimAt(c[0], c[1]);                   // look at the place where it comes up, do not search around
                break;
            case 10: say("shoot");              if (shoot(dt)) { shot = true; next(3); } break;
            case 3:  say("off the wall");       if (drive(START_X, LINE_Y, FAST, dt)) next(4); break;
            case 4:  say("turn");               if (turn(0, dt)) next(shot && SWEEP_X > START_X ? 5 : 6); break;
            case 5:  say("loose balls");        pad.left_bumper = true; if (drive(SWEEP_X, LINE_Y, 700, dt)) next(6); break;
            case 6:  say("PARK");               pad.left_bumper = shot; if (drive(PARK_X, LINE_Y, FAST, dt)) next(14); break;
            case 98: say("STOPPED: no data from the Pinpoint"); break;
            default: say("done");
        }
    }
}
