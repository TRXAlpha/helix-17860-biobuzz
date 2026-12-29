package org.firstinspires.ftc.teamcode.teleop.lite;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * AUTO RED AUDIENCE + AUTO BLUE FAR (the same auto, BLUE has its GARDEN at the far wall): shoot 4, take the GARDEN, shoot from the other side of the HIVE (it tipped), PARK.
 * It is the TeleOp with a robot at the sticks: turret, camera, flywheel, power limit, dead-Pinpoint backup and log are the TeleOp's own code.
 *
 * FIELD NUMBERS: mm, seen from the audience. 0, 0 = bottom left corner, x = right, y = away from the audience. Heading: 0 = right, 90 = away.
 * The point is the Pinpoint's: the middle between the drive wheels. Measured with AUTO POINTS on 29 Dec (red).
 * BLUE is RED turned by 180 deg (the field is made like that): it starts at the far wall, at the end of the blue GARDEN tape.
 *
 * START (photo of 29 Dec): left side flat on the audience wall, intake toward the GARDEN, front at the end of the red GARDEN tape.
 * Turret: any way you like, best to the right (toward the HIVE).
 */
@Config
public abstract class AutoAudience extends TeleopLite {
    public static double START_X = 990, START_Y = 237, START_H = 180; // 237 = half the robot. AUTO POINTS said 986, 227, 180 (SHOOT 1)
    public static double GARDEN_X = 395, GARDEN_Y = 240;              // the end of the GARDEN: front at the left wall, left side along the audience wall
    public static double JIGGLE = 250;                                // mm back and forward again, for the balls that did not go in
    public static int JIGGLES = 1;                                    // how many times
    public static double TURN_X = 650, TURN_Y = 275;                               // back up to here, then turn away from the wall
    public static double MID_X = 650, MID_Y = 1530;                   // between the red FLOWER and the HIVE frame
    public static double SHOOT2_X = 850, SHOOT2_Y = 3150;           // measured: 910, 3246 = flat on the far wall and beside the far FLOWER. This is 10 cm safer
    public static double PARK_X = 445, PARK_Y = 3065;                 // front at the left wall, partly in the LOADING ZONE
    public static double CELL_X = 1505, CELL_Y = 1430;                // the CELL that is up at the start: the turret goes there at once
    public static boolean NON_STOP = true;                            // intake + stagiu at full power until all balls are out. false = wait for the flywheel before every ball
    public static double FEED_S = 4.0, SHOOT_MAX_S = 6;               // this long with the feeder on = 4 balls are out. Not on target: give up after SHOOT_MAX_S
    public static double FAST = 1000, SLOW = 350, TURN = 140;         // mm/s, deg/s
    public static double COAST_S = 0.15;                              // log of 29 Dec: 75 mm after 500 mm/s
    public static double PARK_AT_S = 25;                              // from now on nothing counts but the PARK

    final Gamepad pad = new Gamepad();                                // the sticks the auto moves
    private final ElapsedTime time = new ElapsedTime();
    final ElapsedTime stepTime = new ElapsedTime();
    int step;
    private int jiggles;
    private double fed, lastT, fromX, fromY, stillFor, kick, lastHead;
    String what = "INIT. The start place: see the README";

    @Override
    public void start() {
        nonStop = NON_STOP;
        super.start();
        double[] c = cell();
        c = toStart(c[0], c[1]);
        aimAt(c[0], c[1]);
        time.reset();
        next(1);
    }

    @Override
    public void loop() {
        double t = time.seconds(), dt = Math.max(1e-3, t - lastT);
        lastT = t;
        pad.left_stick_y = pad.right_stick_x = pad.right_trigger = 0;
        pad.left_bumper = false;
        if (pose.gone > 10 && step > 1 && step != 10 && step != 14) step = 98;      // no Pinpoint data at all: never drive blind. It shot already, now it stands still
        if (t > 29.8) step = 99;                                      // the end of AUTO: stand still
        else late(t);
        steps(dt);
        super.loop();
    }

    // ---------- the plan. AutoFar has its own ----------

    double[] place() { return new double[]{START_X, START_Y, START_H}; }
    double[] cell() { return new double[]{CELL_X, CELL_Y}; }

    void late(double t) {
        if (t > PARK_AT_S && step == 10) next(11);
        else if (t > PARK_AT_S - 8 && step < 6) next(6);              // very late: go to the other side with what we have
    }

    void steps(double dt) {
        switch (step) {
            case 1:  say("shoot 1");            if (shoot(dt)) next(3); break;
            case 3:  say("GARDEN");             pad.left_bumper = true; if (drive(GARDEN_X, GARDEN_Y, SLOW, dt)) next(jiggles++ < JIGGLES ? 4 : 6); break;
            case 4:  say("GARDEN: back");       pad.left_bumper = true; if (drive(GARDEN_X + JIGGLE, GARDEN_Y, 600, dt)) next(3); break;
            case 6:  say("back up");            pad.left_bumper = true; if (drive(TURN_X, TURN_Y, 700, dt)) next(7); break;
            case 7:  say("turn away");          if (turn(90, dt)) next(8); break;
            case 8:  say("past the HIVE");      if (drive(MID_X, MID_Y, FAST, true, dt)) next(9); break;
            case 9:  say("to SHOOT 2");         if (drive(SHOOT2_X, SHOOT2_Y, FAST, dt)) next(10); break;
            case 10: say("shoot 2");            if (shoot(dt)) next(11); break;
            case 11: say("to the PARK line");   if (drive(SHOOT2_X, PARK_Y, 700, dt)) next(12); break;
            case 12: say("turn to the PARK");   if (turn(180, dt)) next(13); break;
            case 13: say("PARK");               if (drive(PARK_X, PARK_Y, 700, dt)) next(14); break;
            case 98: say("STOPPED: no data from the Pinpoint"); break;
            default: say("done");
        }
    }

    void next(int s) {
        step = s;
        stepTime.reset();
        fed = stillFor = kick = 0;
        double[] f = field();
        fromX = f[0];
        fromY = f[1];
    }

    // ---------- moves: they set the sticks and say true when they are done ----------

    /** Drive on the line from where this step began to a point, forward or backward, what is nearer. It turns first if it looks far to the side. */
    boolean drive(double x, double y, double speed, double dt) { return drive(x, y, speed, false, dt); }

    /** through = do not stop there, only pass by. */
    boolean drive(double x, double y, double speed, boolean through, double dt) {
        double[] f = field();
        double lx = x - fromX, ly = y - fromY, all = Math.max(1, Math.hypot(lx, ly));
        lx /= all;
        ly /= all;
        double left = (x - f[0]) * lx + (y - f[1]) * ly;              // still to go along the line
        double beside = (f[1] - fromY) * lx - (f[0] - fromX) * ly;    // + = we are left of the line
        double soon = left - Math.abs(pose.v) * COAST_S;              // it rolls on after the power is off
        if (left < (through ? 250 : 15) && (through || Math.abs(pose.v) < 90) || stepTime.seconds() > all / speed * 1.6 + 2.2) return true;
        if (left < 150 && stillFor > 0.35) return true;               // it pushes against the wall: near enough
        double way = Math.toDegrees(Math.atan2(ly, lx)), dir = Math.abs(AngleUnit.normalizeDegrees(way - f[2])) > 90 ? -1 : 1;
        double back = Math.max(-25, Math.min(25, beside * 0.12)) * Math.min(1, left / 200);     // steer back to the line, not in the last cm
        double off = AngleUnit.normalizeDegrees(way - back - f[2] + (dir < 0 ? 180 : 0));
        if (Math.abs(off) > 30 && left > 150) { spin(off, dt); return false; }
        double v = through ? speed : Math.min(speed, soon < 8 ? 0 : 90 + 3.5 * soon), real = pose.v * dir;
        v *= Math.max(0.3, 1 - Math.abs(off) / 40);
        double p = v < 1 ? 0 : dry2(v / DRIVE_MM_S + 0.0003 * (v - real), 0.15) + push(Math.abs(real) < 30, dt);
        double w = 4 * off - 0.3 * Math.toDegrees(pose.turn);
        pad.left_stick_y = (float) (-dir * Math.min(1, p));
        pad.right_stick_x = (float) -Math.max(-0.5, Math.min(0.5, w / DRIVE_DEG_S + (Math.abs(off) > 1 ? Math.copySign(0.06, off) : 0)));
        return false;
    }

    /** Turn on the spot to a field heading. */
    boolean turn(double heading, double dt) {
        double off = AngleUnit.normalizeDegrees(heading - field()[2]);
        if (Math.abs(off) < 2.5 && Math.abs(Math.toDegrees(pose.turn)) < 25 || stepTime.seconds() > 4) return true;
        spin(off, dt);
        return false;
    }

    private void spin(double off, double dt) {
        double real = Math.toDegrees(pose.turn), w = Math.copySign(Math.min(TURN, 12 + 3.5 * Math.abs(off)), off);
        if (Math.abs(off) < 2) w = 0;
        double p = w == 0 ? 0 : dry2(Math.abs(w) / DRIVE_DEG_S + 0.002 * (Math.abs(w) - real * Math.signum(w)), 0.25) + push(Math.abs(real) < 10, dt);
        pad.right_stick_x = (float) (-Math.signum(w) * Math.max(0, Math.min(1, p)));
    }

    /** The robot stands although it must move (29 Dec: at power 0.45 it stood for a second in a turn): push harder and harder. */
    private double push(boolean stands, double dt) {
        stillFor = stands ? stillFor + dt : 0;
        kick = Math.max(0, Math.min(0.6, kick + (stillFor > 0.12 ? 1.2 : -2.5) * dt));
        return kick;
    }

    private static double dry2(double u, double friction) { return u <= 0 ? 0 : friction + u * (1 - friction); }

    /** R2 until the balls are out. The TeleOp decides when it really shoots: on target, right speed, tags seen. */
    boolean shoot(double dt) {
        pad.right_trigger = 1;
        if (feeding) fed += dt;
        return fed > FEED_S || stepTime.seconds() > SHOOT_MAX_S && !feeding;
    }

    // ---------- field <-> the pose of the TeleOp (0, 0, 0 = the start place). Better than setPosition(): a Pinpoint reset can not erase it ----------

    /** Where we are on the field: x, y, heading. BLUE sees the field from its own side, so its numbers are the same. */
    double[] field() {
        double[] p = place();
        double c = Math.cos(Math.toRadians(p[2])), k = Math.sin(Math.toRadians(p[2]));
        return new double[]{p[0] + pose.x * c - pose.y * k, p[1] + pose.x * k + pose.y * c, p[2] + Math.toDegrees(pose.head)};
    }

    double[] toStart(double x, double y) {
        double[] p = place();
        double c = Math.cos(Math.toRadians(p[2])), k = Math.sin(Math.toRadians(p[2])), dx = x - p[0], dy = y - p[1];
        return new double[]{dx * c + dy * k, dy * c - dx * k};
    }

    @Override
    Gamepad sticks() { return pad; }

    void say(String s) { what = s; }

    @Override
    void moreTelemetry() {
        double[] f = field();
        telemetry.addData("AUTO", "%.1f s  %d %s", time.seconds(), step, what);
        telemetry.addData("FIELD", "x %.0f  y %.0f  h %.0f", f[0], f[1], f[2]);
    }
}
