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
        public double getVelocity() { return name.startsWith("turela") ? fly + rnd.nextGaussian() * sim3d.P.FLY_NOISE : 0; }
        public double getCurrent(CurrentUnit u) { return Math.max(0, amps + rnd.nextGaussian() * 0.1); }
    }
    static final Map<String, Object> dev = new HashMap<>();
    public static final VoltageSensor battery = () -> vbat + rnd.nextGaussian() * 0.02;
    public static final Set<String> missing = new TreeSet<>();     // names the code asked for that this robot does not have
    static {
        for (String n : new String[]{"stanga", "dreapta", "intake", "stagiu", "turret", "turelaD", "turelaS"}) dev.put(n, new Motor(n));
        dev.put("potTurela", new AnalogInput()); dev.put("limelight", new Limelight3A()); dev.put("pinpoint", new GoBildaPinpointDriver());
    }
    public static Object device(String n) {
        Object o = dev.get(n);
        if (o == null) { missing.add(n); throw new RuntimeException("Unable to find a hardware device with name \"" + n + "\" (the sim robot has: " + new TreeSet<>(dev.keySet()) + ")"); }
        return o; }
    public static Motor m(String n) { return (Motor) dev.get(n); }

    public static double potVolts() { return potV + rnd.nextGaussian() * sim3d.P.POT_NOISE; }

    // ---- Pinpoint: pose since the last reset / setPosition, with a very small drift ----
    private static double x, y, h, rx, ry, rh;                     // x y h = what it says now, r* = what the code read last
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
    public static void odoRead() { rx = x + rnd.nextGaussian() * 0.1; ry = y + rnd.nextGaussian() * 0.1; rh = h + rnd.nextGaussian() * 0.0002; }
    public static Pose2D odoPose() { return new Pose2D(rx, ry, wrap(rh)); }

    public static double wrap(double a) { return Math.atan2(Math.sin(a), Math.cos(a)); }

    /** All motors off, like the hub does when an OpMode ends. */
    public static void motorsOff() { for (Object o : dev.values()) if (o instanceof Motor) { Motor m = (Motor) o; m.power = 0; } }
    public static void newOpMode() { for (Object o : dev.values()) if (o instanceof Motor) { Motor m = (Motor) o; m.power = 0; m.dir = DcMotorSimple.Direction.FORWARD; m.zpb = DcMotor.ZeroPowerBehavior.BRAKE; } missing.clear(); tele = new Tele(); }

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
