package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * Flywheel (turelaD + turelaS) with BATTERY-COMPENSATED speed control. Same class in calibration, teleop and auto.
 *
 *   power = (KS + KV * target + KP * (target - speed) + KI * sum(error)) * 12 / batteryVolts
 *
 * "At speed" is judged on a SMOOTHED speed (the encoder speed jumps +/-10 tps loop to loop, more than the
 * +/-1 % band, so the raw speed was almost never "in the band" for the whole hold time).
 * KI removes the last few tps of error (KV is never exact). It only adds up near the target: no spin-up overshoot.
 *
 * KS, KV, KP and SHOT_SPEED live in Calib (ROBOT CALIBRATION measures them).
 *
 * Usage:
 *   Calib.load();                            // once, in init
 *   Flywheel fw = new Flywheel(hardwareMap);
 *   fw.setTarget(Calib.SHOT_SPEED);
 *   fw.update(volts);                        // every loop (or update() to read the battery itself)
 *   if (fw.isAtSpeed()) ... feed ...
 */
@Config
public class Flywheel {
    // ---- feed gating ----
    public static double READY_BAND = 0.015; // "at speed" = smoothed speed within +/-1.5 %
    public static double SHOT_DIP = 0.015;   // below 98.5 % = ball left / not ready
    public static double OVER_BAND = 0.02;   // above 102 % = too fast
    public static double GATE_ALPHA = 0.3;   // speed smoothing for the gate only (control uses the raw speed)
    public static double KI = 0.004;         // power per (tps * s). 0 = off
    public static double I_BAND = 0.05;      // KI adds up only within +/-5 % of the target
    public static double I_MAX = 0.1;        // KI never adds more than this much power
    // After a spin-up (from under SPUN_DOWN of the target) the speed must hold READY_BAND this long before the
    // first ball: the encoders are on the motors, the wheel itself lags behind. Ball-to-ball recovery is not slowed.
    public static double SPINUP_HOLD_MS = 500;
    public static double SPUN_DOWN = 0.95;   // under 95 % (target -5 %) = the wheel must settle again (includes ball dips)





    // Never give the flywheel more than this many volts (power x battery). A full battery then pushes exactly
    // like a half-full one: same spin-up, same speed loss while a ball goes through. 0 = no cap.
    public static double V_CAP = 11.0;
    // Anti-overshoot (tune live on the Dashboard with FLYWHEEL TUNE):
    public static double RAMP_TPS_PER_S = 0;   // > 0: the target rises this fast (ticks/s per s) instead of jumping
    public static double MIN_POWER = 0;        // < 0 (e.g. -0.2): the motors may BRAKE when the wheel is too fast

    public static final double NOMINAL_V = 12.0;

    private final DcMotorEx d, s;
    private final VoltageSensor battery;
    private double target = 0, vel = 0, velF = 0, iSum = 0, velD = 0, velS = 0, volts = NOMINAL_V, power = 0, cmd = 0;   // cmd = ramped target
    private final ElapsedTime rampTimer = new ElapsedTime();
    private long lastVoltNs = 0;                 // own battery read: every 100 ms (slow read)
    private boolean on = false, atSpeed = false, spunUp = false;
    private boolean inBandBefore = false;
    private final ElapsedTime inBandTimer = new ElapsedTime();

    public Flywheel(HardwareMap hw) {
        d = hw.get(DcMotorEx.class, "turelaD");
        s = hw.get(DcMotorEx.class, "turelaS");
        d.setDirection(DcMotorSimple.Direction.FORWARD);
        s.setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotorEx m : new DcMotorEx[]{d, s}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // we do the control, not the hub
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            m.setPower(0);
        }
        battery = hw.voltageSensor.iterator().next();
        volts = battery.getVoltage();
    }

    // ---------------- control ----------------

    public void setTarget(double tps) { target = Math.max(0, tps); }
    public double getTarget() { return target; }
    public void setOn(boolean on) { this.on = on; }
    public boolean isOn() { return on; }

    /** Call once per loop. Reads the battery itself (every 100 ms). */
    public void update() {
        long now = System.nanoTime();
        if (now - lastVoltNs >= 100_000_000L) {
            lastVoltNs = now;
            double v = battery.getVoltage();
            if (v > 5) volts += 0.5 * (v - volts);   // smooth the noise, ignore bad reads
        }
        control();
    }

    /** Call once per loop with the battery volts already read this loop (Power.read()). */
    public void update(double batteryVolts) {
        if (batteryVolts > 5) volts = batteryVolts;
        control();
    }

    private void control() {
        double dt = Math.min(0.1, rampTimer.seconds());               // for the ramp
        rampTimer.reset();
        velD = d.getVelocity(); velS = s.getVelocity(); vel = (velD + velS) / 2.0;
        velF += GATE_ALPHA * (vel - velF);
        if (!on || target <= 0) {
            cmd = vel;                                                    // ramp starts from the real speed
            iSum = 0;
            power = 0;
            atSpeed = false;
            spunUp = false;
        } else {
            if (RAMP_TPS_PER_S > 0) cmd += Math.max(-RAMP_TPS_PER_S * dt, Math.min(RAMP_TPS_PER_S * dt, target - cmd));
            else cmd = target;
            double err = cmd - vel;
            if (Math.abs(err) < cmd * I_BAND && KI > 0)
                iSum = Math.max(-I_MAX / KI, Math.min(I_MAX / KI, iSum + err * dt));
            power = (Calib.KS + Calib.KV * cmd + Calib.KP * err + KI * iSum) * NOMINAL_V / volts;   // KP compensated too
            power = Math.max(Math.min(0, MIN_POWER), Math.min(1, power));
            if (V_CAP > 0) power = Math.min(power, V_CAP / volts);   // same push on every battery
            double lo = target * (1 - SHOT_DIP), hi = target * (1 + OVER_BAND);
            boolean inBand = Math.abs(velF - target) <= target * READY_BAND;
            if (inBand && !inBandBefore) inBandTimer.reset();
            inBandBefore = inBand;
            if (velF < target * SPUN_DOWN) spunUp = false;                // (re)starting: wait for the wheel
            if (inBand && !spunUp && inBandTimer.milliseconds() >= SPINUP_HOLD_MS) spunUp = true;
            if (velF < lo || velF > hi || !spunUp) atSpeed = false;
            else if (inBand) atSpeed = true;
        }
        d.setPower(power);
        s.setPower(power);
    }

    /** Raw power, no control (calibration only). */
    public void setRawPower(double p) {
        velD = d.getVelocity(); velS = s.getVelocity(); vel = (velD + velS) / 2.0;
        velF += GATE_ALPHA * (vel - velF);
        iSum = 0;
        power = p;
        atSpeed = false;
        d.setPower(p);
        s.setPower(p);
    }

    /** true = BRAKE at zero power (calibration fake ball), false = FLOAT (normal). */
    public void setBrake(boolean brake) {
        DcMotor.ZeroPowerBehavior z = brake ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT;
        d.setZeroPowerBehavior(z);
        s.setZeroPowerBehavior(z);
    }

    public void stop() {
        on = false;
        power = 0;
        d.setPower(0);
        s.setPower(0);
    }

    public double getVelocity() { return vel; }
    public double getSmoothVelocity() { return velF; }   // the speed the "at speed" gate uses
    public double getVelD() { return velD; }   // as read in the last update (no extra hub read)
    public double getVelS() { return velS; }
    public double getVolts() { return volts; }
    public double getPower() { return power; }
    public double getRampedTarget() { return cmd; }
    public boolean isAtSpeed() { return atSpeed; }
    public DcMotorEx motorD() { return d; }
    public DcMotorEx motorS() { return s; }

    /** Highest speed the battery can hold right now (keeps 10 % for KP). */
    public double maxSpeedNow() {
        double v = V_CAP > 0 ? Math.min(volts, V_CAP) : volts;      // the cap is the real limit on a full battery
        return (0.9 * v / NOMINAL_V - Calib.KS) / Calib.KV;
    }

    // ---- old API, kept so older OpModes (teleopPerefectRed/Blue) still compile. Speed is fixed now. ----
    public static double MIN_SHOT_CM = 0, MAX_SHOT_CM = 1e9;
    public static boolean load() { return Calib.load(); }
    public static double speedForDistance(double cm) { return Calib.SHOT_SPEED; }
    public static boolean inRange(double cm) { return true; }
}