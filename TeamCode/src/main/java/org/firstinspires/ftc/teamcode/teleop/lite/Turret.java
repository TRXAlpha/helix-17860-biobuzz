package org.firstinspires.ftc.teamcode.teleop.lite;

import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.teamcode.Calib;

/** THE TURRET. Deg: 0 = front, + = left. Times in ms. A power moves it only T_DELAY later, so this class remembers what it sent:
 *    read()  the motor model says where the turret must be now, the pot corrects it (one bad reading changes nothing)
 *    aim()   works out where it will be T_DELAY from now, and pushes on THAT error */
class Turret {
    final double min, max;                           // soft limits
    double deg, vel, volts;                          // angle, speed (deg/s), pot volts
    int bad;                                         // bad pot readings in a row
    boolean holds;                                   // on target: no push
    double restUntil, rest = 500;                    // jammed: the motor rests, every time longer. WRONG WAY: until Share
    private final DcMotor motor;
    private final AnalogInput pot;
    private final double[] sentAt = new double[32], sent = new double[32];         // the last powers (+ = left, part of 12 V)
    private int n;
    private double last, before, must, did, went, mark, stillDeg, stillAt;
    private double kick = TeleopLite.T_KICK, fric = TeleopLite.T_FRIC, gain = 1;   // learned: power to break loose, friction, motor speed

    Turret(HardwareMap hw) {
        motor = hw.dcMotor.get("turret");
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        pot = hw.get(AnalogInput.class, "potTurela");
        double a = Calib.turretDeg(Calib.V_LIMIT_MIN), b = Calib.turretDeg(Calib.V_LIMIT_MAX);
        min = Math.min(a, b);
        max = Math.max(a, b);
    }

    /** INIT: the turret may be turned by hand. Take over the pot angle. */
    void start() {
        volts = pot.getVoltage();
        deg = last = before = mark = Calib.turretDeg(volts);
    }

    boolean noSignal() { return !(volts > 0.03 && volts < 3.25); }

    void read(double now, double dt) {
        run(now - dt * 1000, now);
        volts = pot.getVoltage();
        double seen = noSignal() ? deg : Calib.turretDeg(volts), miss = seen - deg, push = push(now);
        // ONE RULE: a reading the turret can not have reached is a bad contact. 4 in a row that agree = it is real.
        bad = noSignal() || Math.abs(miss) > 6 + 0.04 * Math.abs(vel) ? bad + 1 : 0;
        if (bad >= 4 && !noSignal() && Math.abs(seen - last) < 12) { deg = seen; vel = miss = bad = 0; }
        last = seen;
        if (bad > 0) return;
        // It is pushed but stands still = it sticks: push harder and harder until it moves
        if (Math.abs(seen - stillDeg) > 2) kick = Math.min(kick, 0.5 * (kick + TeleopLite.T_KICK));      // it moves: less
        if (holds || sent[n] == 0 || Math.abs(seen - stillDeg) > 2) { stillDeg = seen; stillAt = now; }
        kick = clamp(kick + (now - stillAt > 130 ? 0.6 : -0.2) * dt, TeleopLite.T_KICK, 0.6);
        if (Math.abs(vel) > 100 && push * vel > 0) gain = clamp(gain + 0.004 * clamp(miss * Math.signum(vel), -3, 3), 0.5, 1.6);
        deg += (holds ? 0.1 : 0.5) * miss;                       // it holds = nothing pushes: average the noise away
        vel += (holds ? 0 : 0.22) * miss / dt;
    }

    /** ahead = the target T_DELAY from now, rate = its speed (deg/s). Returns the power it sent, + = left. */
    double aim(double now, double dt, double battery, double target, double ahead, double rate, boolean freeze) {
        double deg0 = deg, vel0 = vel, full = TeleopLite.T_DEG_S * gain;
        run(now, now + TeleopLite.T_DELAY * 1000);               // -> deg, vel when a power sent now starts to work
        boolean sticks = !holds && now - stillAt > 130;
        if (sticks && Math.abs(target - deg0) > 2) { deg = deg0; vel = 0; }                     // the pot says it stands: do not believe "it will arrive soon" (29 Dec: 10 deg off, no push)
        double miss = ahead - deg, want = clamp(rate + TeleopLite.kPos * miss, -full, full), change = want - vel;
        deg = deg0;
        vel = vel0;
        if (!holds && vel * want > -300 && Math.abs(miss) < 10)           // it comes late: more friction than we think
            fric = clamp(fric + 0.02 * dt * clamp(miss * Math.signum(want), -4, 4), 0.04, 0.3);
        double loose = sticks || Math.abs(vel) < 20 ? kick - TeleopLite.T_FRIC : 0;      // extra push to break loose
        double p = (want + 0.5 * change) / full + (fric + loose) * clamp(want / 25, -1, 1);
        holds = Math.abs(vel) < 60 && Math.abs(rate) < 12 && Math.abs(target - deg) < TeleopLite.HOLD_DEG * (holds ? 1.5 : 1);
        p = holds ? 0 : clamp(p * 12 / battery, -1, 1);          // same push on a full or a tired battery
        guard(now, dt);
        if (deg >= max && p > 0 || deg <= min && p < 0) p = 0;   // end stops
        if (freeze || bad >= 3 || now < restUntil || Double.isNaN(p)) p = 0;
        n = (n + 1) % sent.length;
        sentAt[n] = now;
        sent[n] = p * battery / 12;
        motor.setPower(-p);                                      // motor + = pot volts up = right
        return p;
    }

    /** The turret must go where the push goes. If not: jammed, motor wires swapped or a wrong pot. */
    private void guard(double now, double dt) {
        double push = push(now);
        if (Math.abs(push) > 0.25) { must += Math.abs(push) * TeleopLite.T_DEG_S * dt; did += (deg - before) * Math.signum(push); }
        if (bad == 0 && Math.abs(last - mark) > 3) { went += Math.abs(last - mark); mark = last; }      // what the pot really saw, no noise
        went *= 1 - dt;
        before = deg;
        must *= 1 - dt;                                          // deg it had to move and did move in about the last second
        did *= 1 - dt;
        rest = Math.max(500, rest * (1 - dt / 20));
        if (bad > 0 || must < 50 || did > 0.1 * must) return;
        if (did > -0.3 * must && went > 0.3 * must) return;       // it moves to and fro: not jammed
        restUntil = did < -0.3 * must ? 1e12 : now + rest;
        rest *= 4;
        must = did = 0;
    }

    /** The motor model from t0 to t1. Changes deg and vel. */
    private void run(double t0, double t1) {
        for (double t = Math.max(t0, t1 - 200); t < t1 - 0.01; t += 4) {
            double s = Math.min(4, t1 - t) / 1000;
            vel += (push(t) * TeleopLite.T_DEG_S * gain - vel) * s / (s + TeleopLite.T_TAU);
            deg += vel * s;
        }
    }

    /** The power that works at time t: sent T_DELAY before, minus friction. */
    private double push(double t) {
        int k = n;
        for (int i = 1; i < sent.length && sentAt[k] > t - TeleopLite.T_DELAY * 1000; i++) k = (n - i + sent.length) % sent.length;
        return TeleopLite.dry(sent[k], TeleopLite.T_FRIC);
    }

    static double clamp(double v, double lo, double hi) { return Math.max(lo, Math.min(hi, v)); }
}
