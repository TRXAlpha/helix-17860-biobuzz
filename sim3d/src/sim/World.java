package sim;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.*;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.*;
import java.util.*;

/**
 * What the FTC stand-ins in ../sim/src talk to. In the 2D tests this class is the whole simulator. Here it only passes everything on
 * to the 3D simulator (sim3d.Sim). Units on this side: mm, s, rad, as on the robot.
 */
public class World {
    public static double t = 0;                                    // s, the clock of ElapsedTime
    public static Gamepad pad = new Gamepad(), pad2 = new Gamepad();
    public static Tele tele = new Tele();
    public static long SEED = Long.getLong("seed", 1);
    public static Random rnd = new Random(SEED);
    public static double omega = 0;                                // turn rate the Pinpoint reports, rad/s
    public static boolean ODO_FAULT = false, ODO_BAD_READ = false, LL_POLL = true;
    public static double pollT = 0;
    public static LLResult llLatest = null;
    public static double vbat = 12.8, potV = 1.1, fly = 0;

    public static class Motor implements DcMotorEx {
        public final String name; public double power, amps, delayed; public Direction dir = Direction.FORWARD; public ZeroPowerBehavior zpb = ZeroPowerBehavior.BRAKE;
        Motor(String n) { name = n; }
        public void setDirection(Direction d) { dir = d; }
        public void setPower(double p) { power = Double.isNaN(p) ? 0 : Math.max(-1, Math.min(1, p)); }
        public double getPower() { return power; }
        public void setMode(RunMode m) { }
        public void setZeroPowerBehavior(ZeroPowerBehavior z) { zpb = z; }
        public double getVelocity() { return name.startsWith("turela") ? hubSpeed(name.endsWith("S") ? 0.37 : 0) + rnd.nextGaussian() * sim3d.P.FLY_NOISE : 0; }
        public double getCurrent(CurrentUnit u) { return Math.max(0, amps + rnd.nextGaussian() * 0.1); }
    }
    // ---- the flywheel encoder as the REV hub reports it: whole ticks of the last 50 ms, new every 10 ms = steps of 20 ticks/s, about 30 ms late ----
    private static double flyPos; private static final double[] flyTicks = new double[8]; private static int flyK; private static double flyNext;
    /** Called every physics step. */
    public static void flyMove(double dt) { flyPos += fly * dt; if (t >= flyNext - 1e-6 || flyNext > t + 1) { flyNext = Math.abs(flyNext - t) < 0.005 ? flyNext + 0.01 : t + 0.01; flyTicks[++flyK & 7] = flyPos; } }
    static double hubSpeed(double phase) { return (Math.floor(flyTicks[flyK & 7] + phase) - Math.floor(flyTicks[flyK - 5 & 7] + phase)) / 0.05; }
    static final Map<String, Object> dev = new HashMap<>();
    public static final VoltageSensor battery = () -> volts() + rnd.nextGaussian() * 0.02;
    public static final Set<String> missing = new TreeSet<>();     // names the code asked for that this robot does not have
    static {
        for (String n : new String[]{"stanga", "dreapta", "intake", "stagiu", "turret", "turelaD", "turelaS"}) dev.put(n, new Motor(n));
        dev.put("potTurela", new AnalogInput()); dev.put("limelight", new Limelight3A()); dev.put("imu", new com.qualcomm.robotcore.hardware.IMU()); dev.put("pinpoint", new GoBildaPinpointDriver());
    }
    public static Object device(String n) {
        Object o = dev.get(n);
        if (o == null) { missing.add(n); throw new RuntimeException("Unable to find a hardware device with name \"" + n + "\" (the sim robot has: " + new TreeSet<>(dev.keySet()) + ")"); }
        return o; }
    public static Motor m(String n) { return (Motor) dev.get(n); }

    // ---- the troubles that the 21 Dec match logs show (REAL_FAULTS = 1). Their own dice: the rest of the sim stays the same with and without ----
    public static double dirtyV = -1, freezeAt = -1;               // a worn spot on the pot (tests only); the Pinpoint stops answering: until the OpMode starts again
    public static Random trouble = new Random(SEED + 99); private static int spikeN; private static double spikeV, tPot, tOdo; public static int spikes, badPoses;
    private static boolean soon(double dt, double every) { return sim3d.P.REAL_FAULTS > 0 && every > 0 && trouble.nextDouble() < Math.min(0.1, dt) / every; }
    /** The pot: noise, more of it while the turret motor works, and bad contacts: 0.02 to 1.5 V off for 1 loop, sometimes for 2 or 3. */
    public static double potVolts() {
        double dt = t - tPot, p = Math.abs(m("turret").power), v = potV + rnd.nextGaussian() * sim3d.P.POT_NOISE; tPot = t; if (sim3d.P.REAL_FAULTS > 0) v += trouble.nextGaussian() * sim3d.P.POT_MOTOR_NOISE * Math.min(1, p);
        if (spikeN == 0 && soon(dt, sim3d.P.POT_SPIKE_S)) { double q = trouble.nextDouble(); spikeN = q < 0.7 ? 1 : q < 0.85 ? 2 : 3; spikeV = (trouble.nextBoolean() ? 1 : -1) * 0.02 * Math.pow(75, trouble.nextDouble()); spikes++; }
        if (dirtyV > 0 && Math.abs(potV - dirtyV) < 0.012 && trouble.nextDouble() < 0.6) v += trouble.nextGaussian() * 0.25;      // a worn spot: bad contact every time the wiper is there
        if (spikeN > 0) { spikeN--; v += spikeV * (0.7 + 0.6 * trouble.nextDouble()); }
        return Math.max(0, Math.min(3.3, v)); }

    // ---- Pinpoint: pose since the last reset / setPosition, with a very small drift ----
    private static double x, y, h, rx, ry, rh, fx, fy;                     // x y h = what it says now, r* = what the code read last
    private static double lx, ly, lh; private static boolean first = true;
    /** Called every physics step with the true pose (mm, rad). */
    public static void odoMove(double X, double Y, double H) {
        if (first) { lx = X; ly = Y; lh = H; first = false; }
        double dx = X - lx, dy = Y - ly, dh = wrap(H - lh), c = Math.cos(h - lh), s = Math.sin(h - lh);
        x += dx * c - dy * s; y += dx * s + dy * c; h = wrap(h + dh); lx = X; ly = Y; lh = H; }
    /** The robot was put somewhere else by hand: the pods did not turn. */
    public static void odoLift() { first = true; }
    public static void odoReset() { x = y = h = rx = ry = rh = 0; }
    public static void odoSet(double X, double Y, double H) { x = rx = X; y = ry = Y; h = rh = H; }
    public static double hubYaw() { return lh + rnd.nextGaussian() * 0.0005; }
    private static double dh0 = Double.NaN, dx0, dy0, px0, py0;
    public static boolean frozen() { return freezeAt > 0 && t > freezeAt; }
    /** The real SDK copies the controller into the OpMode's gamepad1 again and again, also in the middle of loop(). An OpMode that puts its own Gamepad there loses it. */
    public static com.qualcomm.robotcore.eventloop.opmode.OpMode running;
    public static void sdkPads() { if (running == null || running.gamepad1 == pad || running.gamepad1 == null) return;
        try { for (java.lang.reflect.Field f : Gamepad.class.getFields()) f.set(running.gamepad1, f.get(pad)); } catch (IllegalAccessException e) { throw new RuntimeException(e); } }
    public static double volts() { if (Math.random() < 0.5) sdkPads(); return vbat; }
    static final double STEPS = 19.894;                            // steps per mm of the goBILDA 4-bar pod (its driver)
    public static void odoRead() { sdkPads(); if (freezeAt < 0 && sim3d.P.ODO_FREEZE_MIN > 0 && soon(t - tOdo, sim3d.P.ODO_FREEZE_MIN * 60)) freezeAt = t; if (freezeAt > 0 && freezeKind < 0) freezeKind = new int[]{3, 3, 3, 4, 4, 0, 1, 2}[trouble.nextInt(8)];     // 29 Dec: mostly the heading was dead, or no data at all
        if (frozen() && freezeKind == 4) { rx = -68345; ry = 60697; rh = 0.05; tOdo = t; ODO_BAD_READ = true; return; }     // 29 Dec: the same garbage + FAULT in every read
        if (frozen() && freezeKind == 3) {      // 29 Dec: the heading stays where it was, X and Y are counted along it. READY
            if (Double.isNaN(dh0)) { dh0 = h; dx0 = px0 = x; dy0 = py0 = y; }
            double ax = x - px0, ay = y - py0, c0 = Math.cos(dh0 - h), s0 = Math.sin(dh0 - h); dx0 += ax * c0 - ay * s0; dy0 += ax * s0 + ay * c0; px0 = x; py0 = y;
            rx = Math.round(dx0 * STEPS) / STEPS; ry = Math.round(dy0 * STEPS) / STEPS; rh = dh0 + rnd.nextGaussian() * 0.0003; tOdo = t; ODO_BAD_READ = false; return; }
        if (!frozen()) dh0 = Double.NaN;
        if (frozen() && freezeKind == 0) { tOdo = t; ODO_BAD_READ = false; return; }      // nothing changes any more
        if (!frozen() || freezeKind > 1 && rx != -8743) rx = Math.round(x * STEPS) / STEPS;     // the pods count steps: no noise while the robot stands
        if (!frozen()) ry = Math.round(y * STEPS) / STEPS; else if (freezeKind > 1) ry = -8743;       // 21 Dec: Y stuck at -8743 mm for 20 minutes, later X too. The heading still worked
        rh = h + rnd.nextGaussian() * sim3d.P.HEAD_NOISE;
        double dt = t - tOdo; tOdo = t; ODO_BAD_READ = false;      // a bad read: X, Y or the heading is 0 or garbage for one loop. The driver flags about half of them
        if (soon(dt, sim3d.P.ODO_BAD_S)) { badPoses++; ODO_BAD_READ = trouble.nextBoolean(); int k = trouble.nextInt(3); double g = trouble.nextBoolean() ? 0 : trouble.nextGaussian(); if (k == 0) rx = g * 4000; else if (k == 1) ry = g * 4000; else rh = g * 2; } }
    public static Pose2D odoPose() { return new Pose2D(rx, ry, wrap(rh)); }

    public static double wrap(double a) { return Math.atan2(Math.sin(a), Math.cos(a)); }

    /** All motors off, like the hub does when an OpMode ends. */
    public static void motorsOff() { for (Object o : dev.values()) if (o instanceof Motor) { Motor m = (Motor) o; m.power = 0; } }
    public static int freezeKind = -1;                             // 0 = all, 1 = X and Y, 2 = Y at -8743, 3 = unplugged (rare)
    public static void newOpMode() { freezeAt = -1; freezeKind = -1; for (Object o : dev.values()) if (o instanceof Motor) { Motor m = (Motor) o; m.power = 0; m.dir = DcMotorSimple.Direction.FORWARD; m.zpb = DcMotor.ZeroPowerBehavior.BRAKE; } missing.clear(); tele = new Tele(); }

    public static class Tele implements Telemetry {
        public List<String> shown = new ArrayList<>(); private List<String> cur = new ArrayList<>();
        public Object addData(String c, Object v) { cur.add(c + " : " + v); return null; }
        public Object addData(String c, String f, Object... a) { cur.add(c + " : " + String.format(f, a)); return null; }
        public Object addLine(String s) { cur.add(s); return null; }
        public boolean update() { shown = cur; cur = new ArrayList<>(); return true; }
        /** The hub also sends what was added without update(), once per loop. */
        public void flush() { if (!cur.isEmpty()) update(); }
    }
}
