package org.firstinspires.ftc.teamcode.teleop.lite;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.*;

/** WHERE IS THE ROBOT? mm, rad, s. The pose is the sum of the Pinpoint's MOVES, so a bad read, a stuck number or a restart of the
 *  Pinpoint never makes it jump. The drive model (drive powers -> speed) fills the holes and looks ahead. */
class Pose {
    double x, y, head, v, side, turn;                // tracking point, heading, speed forward / to the left, turn speed
    boolean frozen, lost, fault;                           // a Pinpoint number is stuck, the heading is stuck, the Pinpoint reports an error
    final double[] raw = new double[3];              // the last good Pinpoint numbers: X, Y, heading
    private final double[] same = new double[3];     // how far the robot must have moved while this number stayed the same
    private final GoBildaPinpointDriver odo;
    private double x0, y0, head0, keepX, keepY, span, modelV, modelTurn, goalV, goalTurn;        // x0, y0, head0: at the last good read
    private int bad;
    private static double fast = 1, spin = 1;        // learned: speed of this robot / DRIVE_MM_S, DRIVE_DEG_S

    Pose(HardwareMap hw) {
        odo = hw.get(GoBildaPinpointDriver.class, "pinpoint");
        odo.setOffsets(-44.3, -6.6, DistanceUnit.MM);
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.REVERSED, GoBildaPinpointDriver.EncoderDirection.FORWARD);
        odo.resetPosAndIMU();                        // pose = 0, 0, 0 at INIT (keep the robot still)
    }

    double[] pinpoint() {
        odo.update();
        Pose2D p = odo.getPosition();
        return new double[]{p.getX(DistanceUnit.MM), p.getY(DistanceUnit.MM), p.getHeading(AngleUnit.RADIANS)};
    }

    /** Every loop. forward, left = the drive powers, as a part of 12 V. */
    void read(double dt, double forward, double left) {
        double[] now = pinpoint(), move = new double[3];
        fault = odo.getDeviceStatus().name().startsWith("FAULT");
        goalV = TeleopLite.dry(forward, 0.14) * TeleopLite.DRIVE_MM_S * fast;
        goalTurn = TeleopLite.dry(left, 0.30) * Math.toRadians(TeleopLite.DRIVE_DEG_S) * spin;
        modelV = soon(modelV, goalV, dt);
        modelTurn = soon(modelTurn, goalTurn, dt);
        span += dt;
        // 1. A number that stays the same while the robot must move is stuck: take the model.
        double[] model = {modelV * Math.cos(raw[2]), modelV * Math.sin(raw[2]), modelTurn};
        boolean was = frozen;
        frozen = false;
        for (int i = 0; i < 3; i++) {
            move[i] = i < 2 ? now[i] - raw[i] : AngleUnit.normalizeRadians(now[i] - raw[i]);
            same[i] = move[i] == 0 ? same[i] + Math.abs(model[i]) * dt : 0;
            if (same[i] > (i < 2 ? 120 : 0.1)) { move[i] = model[i] * span; frozen = true; }
        }
        lost = same[2] > 0.1;
        if (frozen && !was) { keepX = x0; keepY = y0; }
        if (was && !frozen && Math.hypot(move[0], move[1]) < 30) { x0 = keepX; y0 = keepY; }     // it was a wall: we stood still
        // 2. ONE RULE: faster than the robot can go = a bad read. Go on with the last speeds. 3 in a row = the Pinpoint started again.
        boolean ok = Math.hypot(move[0], move[1]) < 3000 * span + 5 && Math.abs(move[2]) < 12 * span + 0.02 && (!fault || frozen);
        if (ok) {
            double mid = raw[2] + move[2] / 2, c = Math.cos(mid), s = Math.sin(mid);
            v = (move[0] * c + move[1] * s) / span;
            side += 0.3 * ((move[1] * c - move[0] * s) / span - side);
            turn = move[2] / span;
            if (!frozen) { fast = learn(fast, v, modelV, goalV); spin = learn(spin, turn, modelTurn, goalTurn); }
        }
        double mid = head0 + turn * span / 2;
        x = x0 + (v * Math.cos(mid) - side * Math.sin(mid)) * span;
        y = y0 + (v * Math.sin(mid) + side * Math.cos(mid)) * span;
        head = head0 + turn * span;
        bad = ok || fault ? 0 : bad + 1;
        if (!ok && bad < 3) return;
        x0 = x; y0 = y; head0 = head;
        System.arraycopy(now, 0, raw, 0, 3);
        span = bad = 0;
    }

    /** No heading from the Pinpoint: the camera is the compass. */
    void turnBy(double a) { head += a; head0 += a; }

    /** The turret pivot t seconds from now, if the sticks stay: {x, y, heading, speed x, speed y}. */
    double[] ahead(double t) {
        double v1 = soon(v, goalV, t), turn1 = soon(turn, goalTurn, t), h = head + (turn + turn1) / 2 * t, mid = (head + h) / 2;
        double way = (v + v1) / 2 * t, pivot = TeleopLite.PIVOT_FWD_MM, left = side + turn1 * pivot;
        return new double[]{x + way * Math.cos(mid) - side * t * Math.sin(mid) + pivot * Math.cos(h),
                y + way * Math.sin(mid) + side * t * Math.cos(mid) + pivot * Math.sin(h), h,
                v1 * Math.cos(h) - left * Math.sin(h), v1 * Math.sin(h) + left * Math.cos(h)};
    }

    /** The robot is heavy: t seconds later the speed is on its way from now to goal. */
    private static double soon(double now, double goal, double t) { return goal + (now - goal) * Math.exp(-t / 0.2); }

    /** Steady driving: correct the model by real / goal. Against a wall (under 0.3) it learns nothing. */
    private static double learn(double k, double real, double model, double goal) {
        double q = real / goal;
        return Math.abs(model - goal) < 0.1 * Math.abs(goal) && q > 0.3 && q < 2 ? k * (1 + 0.03 * (q - 1)) : k;
    }
}
