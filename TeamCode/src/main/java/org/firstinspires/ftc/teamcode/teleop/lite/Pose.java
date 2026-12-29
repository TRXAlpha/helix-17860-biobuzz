package org.firstinspires.ftc.teamcode.teleop.lite;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.*;

/** WHERE IS THE ROBOT? mm, rad, s. The pose is the sum of the Pinpoint's MOVES, so a bad read, a stuck number or a restart of the
 *  Pinpoint never makes it jump. The drive model (drive powers -> speed) fills the holes and looks ahead. */
class Pose {
    double x, y, head, v, side, turn;                // tracking point, heading, speed forward / to the left, turn speed
    boolean blind;                                   // X or Y is stuck
    boolean frozen, lost, fault;                           // a Pinpoint number is stuck, the heading is stuck, the Pinpoint reports an error
    final double[] raw = new double[3];              // the last good Pinpoint numbers: X, Y, heading
    private final double[] same = new double[3];     // how far the robot must have moved while this number stayed the same
    private final GoBildaPinpointDriver odo;
    private double x0, y0, head0, keepX, keepY, span, modelV, modelTurn, goalV, goalTurn;        // x0, y0, head0: at the last good read
    private double gripV = 1, gripTurn = 1;          // 1 = the robot goes as the motors want, 0 = it is stopped by a wall
    private int bad;
    int gone;                                        // loops in a row without an answer from the Pinpoint
    private static double fast = 1, spin = 1;        // learned: speed of this robot / DRIVE_MM_S, DRIVE_DEG_S

    // The Control Hub's own gyro. 29 Dec: the Pinpoint's heading stayed at 0 for whole runs and it still said READY
    boolean onHub;                                   // the Pinpoint's heading is dead: the hub's gyro gives the heading
    double hubHead;
    private final IMU hub;
    private Quaternion q0;
    private double hubAt, hubTurn, pinTurn, lastPin; // hub heading at the last good read; what both gyros turned in the last seconds
    private int loops;
    boolean dead;                                    // the drive motors turn the robot, but the Pinpoint does not see it
    private double mustTurn, didTurn;

    Pose(HardwareMap hw) {
        IMU found = hw.tryGet(IMU.class, "imu");
        if (found == null) for (IMU any : hw.getAll(IMU.class)) found = any;             // it may have another name
        hub = found;
        if (hub != null) hub.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(     // any mounting works: see hubYaw()
                RevHubOrientationOnRobot.LogoFacingDirection.UP, RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
        odo = hw.get(GoBildaPinpointDriver.class, "pinpoint");
        odo.setOffsets(-44.3, -6.6, DistanceUnit.MM);
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.REVERSED, GoBildaPinpointDriver.EncoderDirection.FORWARD);
        odo.resetPosAndIMU();                        // pose = 0, 0, 0 at INIT (keep the robot still)
    }

    String hubNote() { return hub == null ? "MISSING: no 'imu' in the robot configuration" : q0 == null && hubYaw() == 0 && q0 == null ? "NO ANSWER" : "OK"; }

    double[] pinpoint() {
        odo.update();
        Pose2D p = odo.getPosition();
        return new double[]{p.getX(DistanceUnit.MM), p.getY(DistanceUnit.MM), p.getHeading(AngleUnit.RADIANS)};
    }

    /** Turn around the vertical since INIT. The turn from one orientation to another does not depend on how the hub is mounted. */
    private double hubYaw() {
        Quaternion q = hub.getRobotOrientationAsQuaternion();
        if (q == null || q.acquisitionTime == 0) return hubHead;             // no answer: keep the last one
        if (q0 == null) q0 = q;
        double w = q.w * q0.w + q.x * q0.x + q.y * q0.y + q.z * q0.z, z = -q.w * q0.z - q.x * q0.y + q.y * q0.x + q.z * q0.w;
        return AngleUnit.normalizeRadians(2 * Math.atan2(z, w));
    }

    /** Both gyros must turn the same. The Pinpoint turns much less than the hub = it is dead: use the hub from now on. */
    private void compareGyros(double pin, double power, double dt) {
        double step = AngleUnit.normalizeRadians(pin - lastPin);
        lastPin = pin;
        boolean real = Math.abs(step) < 12 * dt + 0.02;
        // Tested on the logs of 29 Dec: finds all 5 runs with a dead heading, no false alarm in the 5 good ones
        if (Math.abs(power) > 0.4) mustTurn += Math.abs(modelTurn) * dt;     // a weak push may be too little to turn at all
        mustTurn = mustTurn * (1 - dt / 4);
        didTurn = (didTurn + (real ? Math.abs(step) : 0)) * (1 - dt / 4);
        if (mustTurn > 0.45) dead = didTurn < (dead ? 0.5 : 0.1) * mustTurn;
        if (hub == null) return;
        if (real) pinTurn += step;
        if (onHub || loops++ % 3 == 0) {                                     // reading the hub costs time: every 3rd loop is enough
            double now = hubYaw();
            hubTurn += AngleUnit.normalizeRadians(now - hubHead);
            hubHead = now;
        }
        double miss = hubTurn - pinTurn;
        if (!onHub && Math.abs(miss) > 0.25 && Math.abs(hubTurn) > 1.5 * Math.abs(pinTurn)) {
            onHub = true;
            head0 += miss;
            hubAt = hubHead;
        }
        hubTurn *= 1 - dt / 3;
        pinTurn *= 1 - dt / 3;
    }

    /** Every loop. forward, left = the drive powers, as a part of 12 V. */
    void read(double dt, double forward, double left) {
        double[] now = pinpoint(), move = new double[3];
        fault = odo.getDeviceStatus().name().startsWith("FAULT") || Double.isNaN(now[0] + now[1] + now[2]);
        gone = fault ? gone + 1 : 0;
        if (gone > 3) now = raw.clone();                                     // the Pinpoint does not answer: its numbers are garbage (29 Dec)
        compareGyros(now[2], left, dt);
        double pinMid = raw[2] + AngleUnit.normalizeRadians(now[2] - raw[2]) / 2;            // X and Y are counted along this heading
        goalV = TeleopLite.dry(forward, 0.15) * TeleopLite.DRIVE_MM_S * fast;
        goalTurn = TeleopLite.dry(left, 0.20) * Math.toRadians(TeleopLite.DRIVE_DEG_S) * spin;
        modelV = soon(modelV, goalV, dt);
        modelTurn = soon(modelTurn, goalTurn, dt);
        span += dt;
        // 1. A number that stays the same while the robot must move is stuck: take the model.
        double[] model = {modelV * Math.cos(raw[2]), modelV * Math.sin(raw[2]), modelTurn};
        boolean was = frozen;
        frozen = false;
        for (int i = 0; i < 3; i++) {
            move[i] = i < 2 ? now[i] - raw[i] : AngleUnit.normalizeRadians(now[i] - raw[i]);
            boolean weak = i == 2 && Math.abs(left) < 0.4;                     // too weak to be sure that it turns
            same[i] = move[i] != 0 ? 0 : weak ? same[i] : same[i] + Math.abs(model[i]) * dt;
            if (i == 2 && onHub) move[i] = AngleUnit.normalizeRadians(hubHead - hubAt);
            else if (same[i] > (i < 2 ? 120 : 0.1) || i == 2 && dead || gone > 3) { move[i] = model[i] * span; frozen = true; }
        }
        lost = (same[2] > 0.1 || dead || gone > 3) && !onHub;
        blind = same[0] > 120 || same[1] > 120 || gone > 3;
        if (frozen && !was) { keepX = x0; keepY = y0; }
        if (was && !frozen && Math.hypot(move[0], move[1]) < 30) { x0 = keepX; y0 = keepY; }     // it was a wall: we stood still
        // 2. ONE RULE: faster than the robot can go = a bad read. Go on with the last speeds. 3 in a row = the Pinpoint started again.
        boolean ok = Math.hypot(move[0], move[1]) < 3000 * span + 5 && Math.abs(move[2]) < 12 * span + 0.02 && (!fault || frozen || onHub);
        if (ok) {
            double c = Math.cos(pinMid), s = Math.sin(pinMid);
            v = (move[0] * c + move[1] * s) / span;
            side += 0.3 * ((move[1] * c - move[0] * s) / span - side);
            turn = move[2] / span;
            if (!frozen) { fast = learn(fast, v, modelV, goalV); spin = learn(spin, turn, modelTurn, goalTurn); }
        }
        gripV += (grip(v, modelV, 200) - gripV) * Math.min(1, dt / 0.15);       // slowly: one bad read must not change it
        gripTurn += (grip(turn, modelTurn, 0.5) - gripTurn) * Math.min(1, dt / 0.15);
        double mid = head0 + turn * span / 2;
        x = x0 + (v * Math.cos(mid) - side * Math.sin(mid)) * span;
        y = y0 + (v * Math.sin(mid) + side * Math.cos(mid)) * span;
        head = head0 + turn * span;
        bad = ok || fault ? 0 : bad + 1;
        if (!ok && bad < 3) return;
        x0 = x; y0 = y; head0 = head;
        System.arraycopy(now, 0, raw, 0, 3);
        hubAt = hubHead;
        span = bad = 0;
    }

    /** No heading, but X and Y are fine: the camera is the compass. */
    void turnBy(double a) { head += a; head0 += a; }

    /** The turret pivot t seconds from now, if the sticks stay: {x, y, heading, speed x, speed y}. */
    double[] ahead(double t) {
        // Pushing against a wall: the motors want to go but the robot does not. Then the goal does not count
        double v1 = soon(v, gripV * goalV + (1 - gripV) * v, t), turn1 = soon(turn, gripTurn * goalTurn + (1 - gripTurn) * turn, t);
        double h = head + (turn + turn1) / 2 * t, mid = (head + h) / 2;
        double way = (v + v1) / 2 * t, pivot = TeleopLite.PIVOT_FWD_MM, left = side + turn1 * pivot;
        return new double[]{x + way * Math.cos(mid) - side * t * Math.sin(mid) + pivot * Math.cos(h),
                y + way * Math.sin(mid) + side * t * Math.cos(mid) + pivot * Math.sin(h), h,
                v1 * Math.cos(h) - left * Math.sin(h), v1 * Math.sin(h) + left * Math.cos(h)};
    }

    private static double grip(double real, double model, double min) { return Math.abs(model) < min ? 1 : Turret.clamp(1.5 * real / model, 0, 1); }

    /** The robot is heavy: t seconds later the speed is on its way from now to goal. */
    private static double soon(double now, double goal, double t) { return goal + (now - goal) * Math.exp(-t / 0.2); }

    /** Steady driving: correct the model by real / goal. Against a wall (under 0.3) it learns nothing. */
    private static double learn(double k, double real, double model, double goal) {
        double q = real / goal;
        return Math.abs(model - goal) < 0.1 * Math.abs(goal) && q > 0.3 && q < 2 ? k * (1 + 0.03 * (q - 1)) : k;
    }
}
