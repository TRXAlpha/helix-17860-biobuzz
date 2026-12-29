package sim3d;

import java.util.*;
import org.firstinspires.ftc.teamcode.teleop.lite.*;
import sim.World;

/** How well does TELEOP LITE keep the turret on the CELL while a driver drives? Measured from outside: where the barrel really points.
 *  ./check.sh turret [runs]    -Dreal=0: perfect sensors    -Doff=slip,spikes,odo,frames: without these troubles    -Dv=true: print the jumps */
public class Turret {
    static final Set<String> OFF = new HashSet<>(Arrays.asList(System.getProperty("off", "").split(",")));
    /** -Dset=KEY=1,KEY2=2: other numbers of robot.properties   -Dtl=kPos=16: other TeleopLite values   -Ddirty=0.95: a worn spot on the pot there   -Dfreeze=true: the Pinpoint stops after 20 s */
    static double deg(double a) { return Math.toDegrees(World.wrap(a)); }
    /** The turret can not reach this direction (robot frame, deg from the front, + = left), or only near its end. */
    static boolean dead(double a, double lo, double hi) { for (int k = -1; k <= 1; k++) if (a + 360 * k > lo + 12 && a + 360 * k < hi - 12) return false; return true; }

    public static void main(String[] a) {
        int runs = a.length > 0 ? Integer.parseInt(a[0]) : 12; boolean v = Boolean.getBoolean("v"); double mv = 0, mvOk = 0, st = 0, stOk = 0, e2 = 0, settleSum = 0; int jumps = 0, settleN = 0, never = 0, flips = 0; double min = 0; List<Double> errs = new ArrayList<>(), still = new ArrayList<>();
        for (int g = Integer.getInteger("first", 0), end = g + runs; g < end; g++) {
            World.rnd = new Random(10 + g); World.trouble = new Random(500 + g); Sim.rnd = new Random(30 + g); Sim.slipR.setSeed(70 + g); Random q = new Random(g);
            P.load(new java.io.File(Sim.HOME, "robot.properties")); new java.io.File(Sim.HOME, "settings/turret_trim.txt").delete(); Sim.blue = false; Sim.init();
            if (System.getProperty("real") != null) P.REAL_FAULTS = Double.parseDouble(System.getProperty("real")); if (OFF.contains("slip")) P.TURRET_SLIP = P.SLIP_MIN = 0; else P.TURRET_SLIP = (q.nextBoolean() ? 1 : -1) * (14 + 24 * q.nextDouble());
            if (OFF.contains("spikes")) P.POT_SPIKE_S = P.POT_MOTOR_NOISE = 0; if (OFF.contains("odo")) P.ODO_BAD_S = 0; if (OFF.contains("frames")) P.BAD_FRAME_S = 1e9; for (String k : System.getProperty("set", "").split(",")) if (k.contains("=")) try { P.class.getField(k.split("=")[0]).setDouble(null, Double.parseDouble(k.split("=")[1])); } catch (Exception x) { throw new RuntimeException(x); }
            for (String k : System.getProperty("tl", "").split(",")) if (k.contains("=")) try { TeleopLite.class.getField(k.split("=")[0]).setDouble(null, Double.parseDouble(k.split("=")[1])); } catch (Exception x) { throw new RuntimeException(x); }
            World.dirtyV = Double.parseDouble(System.getProperty("dirty", "-1")); World.freezeAt = -1; World.freezeKind = Integer.getInteger("kind", -1); int kind = World.freezeKind; Sim.ph.setup(); Sim.slipStart();
            Sim.play("free", TeleopLiteRed.class, "", null, ""); for (Phys.Ball b : Sim.ph.balls) b.state = Phys.WAITING; Sim.mag.clear(); Sim.ph.placeRobot(-0.9, -1.3, 0.6); World.odoLift();
            double lo = Math.min(Sim.turretDeg(Sim.STOP_LO), Sim.turretDeg(Sim.STOP_HI)), hi = Math.max(Sim.turretDeg(Sim.STOP_LO), Sim.turretDeg(Sim.STOP_HI)); if (g == 0) System.out.printf(Locale.US, "turret range %.0f to %.0f deg%n", lo, hi);
            double[] s = new double[8]; double t0 = World.t; if (Boolean.getBoolean("freeze")) { World.freezeAt = t0 + (kind == 4 ? 0.01 : 6); World.freezeKind = kind; } else P.ODO_FREEZE_MIN = 0; double next = 0, f = 0, r = 0, okSince = 0, good = 0, bad = 0, stopT = 0; boolean counted = false; double[] pts = {0, 0}; int mode = 0; double ex = 0, gone = 0;
            while (World.t - t0 < 64) {
                double t = World.t - t0; Phys p = Sim.ph;
                if (t > 4 && World.t >= next) { mode = q.nextInt(4); next = World.t + (mode == 0 ? 1.6 : 1.5 + q.nextDouble() * 1.5); pts = new double[]{-1.35 + 1.9 * q.nextDouble(), -1.4 + 0.5 * q.nextDouble()}; r = (q.nextBoolean() ? 1 : -1) * (0.35 + 0.5 * q.nextDouble()); if (mode == 0) { stopT = okSince = World.t; counted = false; } }
                f = 0; double turn = 0;
                if (t > 4) { if (mode == 1) turn = r; else if (mode > 1) { double dx = pts[0] - p.rx, dy = pts[1] - p.ry, d = Math.hypot(dx, dy), h = World.wrap(Math.atan2(dy, dx) - p.rh); boolean back = Math.abs(h) > Math.PI / 2; if (back) h = World.wrap(h + Math.PI); if (d > 0.12) { turn = -Math.max(-0.7, Math.min(0.7, 1.6 * h + 0.28 * Math.signum(h))); f = (back ? 1 : -1) * Math.max(0.35, Math.min(1, 2 * d)) * Math.max(0, Math.cos(h)); } } }
                Arrays.fill(s, 0); s[1] = f; s[2] = turn; Sim.pad(s); for (int i = 0; i < 20; i++) Sim.tick();
                // where should the barrel point? The ball keeps the robot's speed
                double tx = -Phys.HIVE_X, ty = -Phys.tagRowY(), X = Sim.pivotX(), Y = Sim.pivotY(), c = Math.cos(p.rh), sn = Math.sin(p.rh), vx = p.vxAxle() - p.rw * P.PIVOT_FWD * sn, vy = p.vyAxle() + p.rw * P.PIVOT_FWD * c, ax = tx, ay = ty;
                for (int i = 0; i < 3; i++) { double tof = TeleopLite.TOF_S + TeleopLite.TOF_S_PER_M * Math.hypot(ax - X, ay - Y); ax = tx - vx * tof; ay = ty - vy * tof; }
                double want = Math.atan2(ay - Y, ax - X), e = deg(Sim.turretField() - want); boolean unreachable = dead(deg(want - p.rh) - Sim.slip, lo, hi), moving = Math.hypot(vx, vy) > 0.25 || Math.abs(p.rw) > 0.5;
                if (unreachable) gone = World.t; if (t < 8 || World.t - gone < 1.2) { good = World.t; ex = e; continue; }       // 1.2 s to come round the dead zone
                if (moving) { mv += 0.02; errs.add(Math.abs(e)); if (Math.abs(e) < 3) mvOk += 0.02; } else { st += 0.02; still.add(Math.abs(e)); if (Math.abs(e) < 3) stOk += 0.02; }
                min += 0.02 / 60; if (Math.abs(e) < 8) good = World.t; if (Math.abs(e) > 20 && World.t - good < 0.4 && World.t - bad > 1.5) { jumps++; bad = World.t; if (v) System.out.printf(Locale.US, "  run %d %.2f s jump: error %.0f deg, robot %.2f m/s %.0f deg/s, target %.0f deg | %s%n", g, t, e, Math.hypot(vx, vy), Math.toDegrees(p.rw), deg(want - p.rh), World.tele.shown.size() > 7 ? String.join(" | ", World.tele.shown.subList(0, 3)) + " | " + World.tele.shown.get(7) : ""); }
                if (mode == 0 && !counted) { if (Math.abs(e) > 3 || moving) okSince = World.t; if (World.t - okSince > 0.3) { counted = true; settleSum += okSince - stopT; settleN++; } else if (World.t > next - 0.03) { counted = true; never++; } }
            }
            Sim.stopAll();
        }
        Collections.sort(errs); Collections.sort(still);
        System.out.printf(Locale.US, "MOVING  aim error: half under %.1f deg, 90 %% under %.1f deg, within 3 deg %.0f %% of the time | STANDING half under %.1f, 90 %% under %.1f, within 3 deg %.0f %% | jumps per minute %.1f | after a stop: settled in %.2f s, not settled %d of %d%n",
                errs.get(errs.size() / 2), errs.get(errs.size() * 9 / 10), 100 * mvOk / mv, still.get(still.size() / 2), still.get(still.size() * 9 / 10), 100 * stOk / st, jumps / min, settleSum / Math.max(1, settleN), never, never + settleN);
    }
}
