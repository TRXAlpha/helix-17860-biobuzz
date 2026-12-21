package sim;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.teamcode.teleop.lite.TeleopLiteBlue;
import org.firstinspires.ftc.teamcode.teleop.lite.TeleopLiteRed;

import java.io.*;

import java.util.*;
import java.util.function.ToDoubleFunction;

/*
 * MATCH LOG -> SIM.   java sim.Fit <log.csv> [--no-save]
 *   1. FIT:    for turret, flywheel, drive: find the World values that best predict the logged sensors from the
 *              logged motor powers. Judged on 0.5 s pieces, each started from the real state (no drift).
 *   2. SAVE:   fit.properties. World loads it on every reset, so every sim test now runs on YOUR robot.
 *   3. REPLAY: the real teleop code in the fitted sim, driven by the logged sticks. Sim vs robot, side by side.
 * The "0.5 s error" lines are the honest accuracy number: how far the sim drifts from the robot in 0.5 s.
 * Replay limit: only the first CELL seen is placed. If the robot later aims at the OTHER alliance CELL,
 * turret sim vs robot splits there (not a code bug). Also no camera noise / lighting from the real match.
 */
public class Fit {
    static final int PIECE = 25;                                    // rows per piece (~0.5 s)
    static Map<String, double[]> c = new HashMap<>();
    static int n;
    static String name = "", note = "";

    public static void main(String[] a) throws Exception {
        load(a[0]);
        boolean save = !Arrays.asList(a).contains("--no-save");
        System.out.printf("=== FIT %s: %d rows, %.1f s, loop %.1f ms ===%n", name, n, (col("t")[n - 1] - col("t")[0]) / 1000, avg(col("dt")) * 1000);
        Properties p = new Properties();
        String use = System.getProperty("usefit");                       // -Dusefit=file: skip the fit (quick gain tests)
        if (use != null) try (FileReader r = new FileReader(use)) { p.load(r); } else p = fitAll();
        String to = System.getProperty("savefit");
        if (to != null) try (FileWriter w = new FileWriter(to)) { p.store(w, a[0]); }
        if (save) {
            try (FileWriter w = new FileWriter("fit.properties")) { p.store(w, "fitted from " + a[0]); }
            System.out.println("   saved fit.properties (every sim test now uses it; delete it for the defaults)");
        }
        World.FIT = p;
        double[] sl = turretSlip(); slip = sl[0];
        System.out.printf("   TURRET ZERO: the turret really points %.0f deg from its pot angle (%.0f sightings, half of them %.0f..%.0f)%s%n", sl[0], sl[1], sl[2], sl[3],
                Math.abs(sl[0]) > 6 ? "  -> POT GEAR SLIPPED or bad FRONT: redo the turret step of ROBOT CALIBRATION" : "");
        replay();
    }

    // ===================== log =====================

    static void load(String file) throws IOException {
        tag = new File(file).getName().replace(".csv", "");
        List<String> lines = java.nio.file.Files.readAllLines(java.nio.file.Paths.get(file));
        String first = lines.get(0).replace("#", "").trim();      // "lite_blue build 18 kP=0.015 ..." (MatchLog.NOTE)
        name = first.split("\\s+")[0];
        note = first.substring(name.length()).trim();
        String[] head = lines.get(1).split(",");
        List<double[]> rows = new ArrayList<>();
        for (int i = 2; i < lines.size(); i++) {
            String[] s = lines.get(i).split(",");
            if (s.length != head.length) continue;                 // half-written last line
            double[] r = new double[s.length];
            for (int j = 0; j < s.length; j++) r[j] = Double.parseDouble(s[j]);
            rows.add(r);
        }
        n = rows.size();
        c.clear();
        for (int j = 0; j < head.length; j++) {
            double[] v = new double[n];
            for (int i = 0; i < n; i++) v[i] = rows.get(i)[j];
            c.put(head[j], v);
        }
    }

    static double[] col(String k) { return c.get(k); }
    static double avg(double[] v) { double s = 0; for (double x : v) s += x; return s / v.length; }
    static double dtTo(int i) { return (col("t")[i + 1] - col("t")[i]) / 1000; }   // time from row i to i+1

    // ===================== fit =====================

    static Properties fitAll() {
        Properties out = new Properties();
        double[] pot = col("potRaw"), tp = col("turretP"), v = col("volts");
        double[] fly = new double[n], fp = col("flyP"), st = col("stagiuP");
        for (int i = 0; i < n; i++) fly[i] = (col("flyVelD")[i] + col("flyVelS")[i]) / 2;

        // --- turret: pot volts from turret power (World: friction dead zone, first order lag, dead time) ---
        double[] tms = col("t");
        ToDoubleFunction<double[]> turret = q -> pieces((i0, k) -> {
            double P = pot[i0], W = i0 > 0 ? (pot[i0 + 1] - pot[i0 - 1]) / (dtTo(i0 - 1) + dtTo(i0)) : 0, e = 0;
            for (int i = i0; i < i0 + k; i++) {
                if (Math.abs(pot[i + 1] - pot[i]) > 0.3) return Double.NaN;          // pot glitch: skip piece
                double h = dtTo(i) / 4;
                for (int s = 0; s < 4; s++) {                                       // 4 steps per loop (dead time)
                    int j = i;                                                      // the power sent DELAY earlier
                    while (j > 0 && tms[j] > tms[i] + (s + 0.5) * h * 1000 - q[3] * 1000) j--;
                    double p = tp[j], pe = Math.abs(p) < q[1] ? 0 : p - Math.copySign(q[1], p);
                    double ss = pe * q[0] * v[j] / 12, Wn = ss + (W - ss) * Math.exp(-h / q[2]);
                    P += (W + Wn) / 2 * h; W = Wn;
                    if (P < World.STOP_LO) { P = World.STOP_LO; W = 0; } if (P > World.STOP_HI) { P = World.STOP_HI; W = 0; }
                }
                e += sq(P - pot[i + 1]);
            }
            return e;
        });
        report(out, "TURRET  (pot V)", turret, new String[]{"TURRET_GAIN", "TURRET_FRIC", "TURRET_TAU", "TURRET_DELAY"},
                new double[]{World.TURRET_GAIN, World.TURRET_FRIC, World.TURRET_TAU, World.TURRET_DELAY},
                new double[]{0.2, 0, 0.005, 0}, new double[]{10, 0.6, 0.3, 0.1});

        // --- flywheel: speed from power (World: coast when power 0, else first order with friction volts) ---
        ToDoubleFunction<double[]> flyw = q -> pieces((i0, k) -> {
            double F = fly[i0], e = 0;
            for (int i = i0; i < i0 + k; i++) {
                if (st[i] > 0.5) return Double.NaN;                                 // a ball went through: skip
                double dt = dtTo(i);
                if (fp[i] == 0) F -= Math.signum(F) * q[1] * q[0] / q[2] * dt;
                else { double ss = (fp[i] * v[i] - q[1] * Math.signum(F)) * q[0]; F = ss + (F - ss) * Math.exp(-dt / q[2]); }
                if (F < 0 && fp[i] <= 0) F = 0;
                e += sq(F - fly[i + 1]);
            }
            return e;
        });
        report(out, "FLYWHEEL (ticks/s)", flyw, new String[]{"FLY_VPV", "FLY_FRIC_V", "FLY_TAU"},
                new double[]{World.FLY_VPV, World.FLY_FRIC_V, World.FLY_TAU}, new double[]{50, 0, 0.05}, new double[]{400, 2, 3});

        // --- drive: forward speed + turn rate from odometry (World: skid-steer friction, first order) ---
        double[] x = col("x"), y = col("y"), h = col("head"), dl = col("driveL"), dr = col("driveR");
        double[] vm = new double[n], wm = new double[n];
        for (int i = 0; i + 1 < n; i++) {
            double dt = dtTo(i);
            vm[i + 1] = ((x[i + 1] - x[i]) * Math.cos(h[i]) + (y[i + 1] - y[i]) * Math.sin(h[i])) / dt;
            wm[i + 1] = World.wrap(h[i + 1] - h[i]) / dt;
        }
        // q = {DRIVE_MAX, DRIVE_FRIC, DRIVE_TAU_S, TRACK, TURN_FRIC}; World: left motor -1 and right +1 = forward
        final double[] drv = {World.DRIVE_MAX, World.DRIVE_FRIC, World.DRIVE_TAU_S, World.TRACK, World.TURN_FRIC};
        java.util.function.BiFunction<double[], Boolean, Double> drive = (q, turn) -> pieces((i0, k) -> {
            double L = vm[i0] - wm[i0] * q[3] / 2, R = vm[i0] + wm[i0] * q[3] / 2, e = 0;
            for (int i = i0; i < i0 + k; i++) {
                double vL = -dl[i], vR = -dr[i];                                   // dreapta is REVERSE in teleop
                double cm = (vL + vR) / 2, df = (vR - vL) / 2;
                cm = Math.signum(cm) * Math.max(0, Math.abs(cm) - q[1]);
                df = Math.signum(df) * Math.max(0, Math.abs(df) - q[4]);
                double sp = q[0] / 12 * v[i], a = 1 - Math.exp(-dtTo(i) / q[2]);
                L += ((cm - df) * sp - L) * a; R += ((cm + df) * sp - R) * a;
                e += turn ? sq(((R - L) / q[3] - wm[i + 1]) * 300) : sq((L + R) / 2 - vm[i + 1]);
            }
            return e;
        });
        report(out, "DRIVE fwd (mm/s)", q -> drive.apply(new double[]{q[0], q[1], q[2], drv[3], drv[4]}, false),
                new String[]{"DRIVE_MAX", "DRIVE_FRIC", "DRIVE_TAU_S"}, new double[]{drv[0], drv[1], drv[2]}, new double[]{300, 0, 0.02}, new double[]{4000, 0.4, 0.6});
        for (int i = 0; i < 3; i++) drv[i] = Double.parseDouble(out.getProperty(new String[]{"DRIVE_MAX", "DRIVE_FRIC", "DRIVE_TAU_S"}[i]));
        report(out, "DRIVE turn (x300 rad/s)", q -> drive.apply(new double[]{drv[0], drv[1], drv[2], q[0], q[1]}, true),
                new String[]{"TRACK", "TURN_FRIC"}, new double[]{drv[3], drv[4]}, new double[]{150, 0}, new double[]{1200, 0.7});

        // --- battery: highest volts seen (no current sensor in the log, so no resistance fit) ---
        double vmax = 0; for (double vv : v) vmax = Math.max(vmax, vv);
        out.setProperty("VOC", String.format(Locale.US, "%.2f", vmax));
        return out;
    }

    interface Piece { double err(int i0, int k); }

    /** Sum of piece errors / points (RMS later). Pieces that return NaN are skipped. Needs 3+ pieces. */
    static double pieces(Piece p) {
        double e = 0; int pts = 0;
        for (int i0 = 1; i0 + PIECE + 1 < n; i0 += PIECE) {
            double pe = p.err(i0, PIECE);
            if (Double.isNaN(pe)) continue;
            e += pe; pts += PIECE;
        }
        return pts < 3 * PIECE ? Double.NaN : e / pts;
    }

    /** Shrinking grid search: 5 points a value, around the best so far, 12 rounds. Light and good enough. */
    static double[] search(ToDoubleFunction<double[]> f, double[] start, double[] lo, double[] hi) {
        int d = start.length;
        double[] best = start.clone(), span = new double[d];
        for (int j = 0; j < d; j++) span[j] = (hi[j] - lo[j]) / 2;
        double bestE = f.applyAsDouble(best);
        for (int round = 0; round < 12; round++) {
            int[] idx = new int[d];
            double[] center = best.clone();
            while (true) {
                double[] q = new double[d];
                for (int j = 0; j < d; j++) q[j] = Math.max(lo[j], Math.min(hi[j], center[j] + (idx[j] - 2) / 2.0 * span[j]));
                double e = f.applyAsDouble(q);
                if (!Double.isNaN(e) && (Double.isNaN(bestE) || e < bestE)) { bestE = e; best = q; }
                int j = 0;
                while (j < d && ++idx[j] == 5) idx[j++] = 0;
                if (j == d) break;
            }
            for (int j = 0; j < d; j++) span[j] /= 1.7;   // slow: TAU and DELAY trade against each other
        }
        return best;
    }

    static void report(Properties out, String what, ToDoubleFunction<double[]> f, String[] keys, double[] now, double[] lo, double[] hi) {
        double before = f.applyAsDouble(now);
        if (Double.isNaN(before)) {
            System.out.printf("   %-24s not enough data (it must move in the log)%n", what);
            for (int j = 0; j < keys.length; j++) out.setProperty(keys[j], String.valueOf(now[j]));
            return;
        }
        double[] q = search(f, now, lo, hi);
        StringBuilder sb = new StringBuilder();
        for (int j = 0; j < keys.length; j++) {
            out.setProperty(keys[j], String.format(Locale.US, "%.4f", q[j]));
            sb.append(String.format(Locale.US, "%s %.4g->%.4g  ", keys[j], now[j], q[j]));
        }
        System.out.printf("   %-24s 0.5 s error %.4g -> %.4g   %s%n", what, Math.sqrt(before), Math.sqrt(f.applyAsDouble(q)), sb);
    }

    static double sq(double v) { return v * v; }

    // ===================== replay =====================

    /** Real teleop code on the fitted turret, RIDING THE LOG: the sim robot is moved along the logged pose (a simulated
     *  drive drifts away in seconds, then nothing can be compared). The Pinpoint readings are the logged ones, bad reads
     *  included. The CELL is where the camera + pose put it. Both turrets are then judged on the same true target. */
    static double[] replay() throws IOException {
        org.firstinspires.ftc.teamcode.MatchLog.ON = false;              // do not log the replay itself
        org.firstinspires.ftc.teamcode.teleop.lite.TeleopLite.SWAP_INTAKE_STAGIU = false;   // sim robot config is not swapped
        boolean red = name.contains("red");
        for (String kv : note.split("\\s+")) {                      // the values the robot ran (build note on line 1)
            String[] p = kv.split("=");
            if (p.length != 2 || USE_CODE_GAINS) continue;
            try {
                double d = p[1].equals("true") ? 1 : p[1].equals("false") ? 0 : Double.parseDouble(p[1]);
                if (p[0].equals("FRONT")) org.firstinspires.ftc.teamcode.Calib.V_FRONT = World.V_FRONT = d;
                else if (p[0].equals("RIGHT")) org.firstinspires.ftc.teamcode.Calib.V_RIGHT = World.V_CENTER = d;
                else if (p[0].equals("BACK")) org.firstinspires.ftc.teamcode.Calib.V_BACK = World.V_BACK = d;
                else {
                    java.lang.reflect.Field f = org.firstinspires.ftc.teamcode.teleop.lite.TeleopLite.class.getField(p[0]);
                    if (f.getType() == boolean.class) f.setBoolean(null, d != 0); else f.setDouble(null, d);
                }
            } catch (Exception ignored) { }                               // not in this build: keep the code value
        }
        for (String k : System.getProperties().stringPropertyNames()) if (k.startsWith("set.")) try {   // -Dset.kP=0.02: try another value
            org.firstinspires.ftc.teamcode.teleop.lite.TeleopLite.class.getField(k.substring(4)).setDouble(null, Double.parseDouble(System.getProperty(k)));
        } catch (Exception e) { throw new RuntimeException(k, e); }
        World.reset();
        World.PIVOT_FWD = PIVOT; World.TURRET_SLIP = slip;
        World.FIRST_TAG = red ? 34 : 38;
        World.SECOND_TAG = red ? 30 : 42; World.OTHER_TAGS = new int[]{World.SECOND_TAG};
        double[] t = col("t"), X = despike(col("x"), 40), Y = despike(col("y"), 40), Hd = despike(unwrap(col("head")), 0.12);
        double[] cl = col("cell");
        double[][] cell = trueCell(t, X, Y, Hd, cl == null ? -1 : World.FIRST_TAG), other = trueCell(t, X, Y, Hd, World.SECOND_TAG);
        java.lang.reflect.Field own;
        try { own = org.firstinspires.ftc.teamcode.teleop.lite.TeleopLite.class.getDeclaredField("cellBase"); own.setAccessible(true); } catch (Exception e) { throw new RuntimeException(e); }
        World.potV = col("potRaw")[0];
        World.HX = World.HY = World.HX2 = World.HY2 = 1e6;
        OpMode op = red ? new TeleopLiteRed() : new TeleopLiteBlue();
        op.init();
        World.rideOdo(col("x")[0], col("y")[0], col("head")[0], false);
        for (int i = 0; i < 25; i++) { op.init_loop(); World.deliver(); }
        op.start();
        double t0 = World.t;
        double[] eDeg = new double[3], eFly = new double[3];
        List<Double> robot = new ArrayList<>(), sim = new ArrayList<>(), robotMv = new ArrayList<>(), simMv = new ArrayList<>();
        int kicks = 0, kicksR = 0; double lastP = 0, seenSince = -1;
        StringBuilder csv = new StringBuilder("t,robotDeg,simDeg,robotErr,simErr,omega,robotFly,simFly,simTurret\n");
        for (int i = 1; i + 1 < n; i++) {
            pad(i);
            double w = (Hd[i] - Hd[i - 1]) / Math.max(0.005, (t[i] - t[i - 1]) / 1000);
            while ((World.t - t0) * 1000 < t[i] - 0.5) {                      // 1 ms steps, pose between the two log rows
                double u = Math.max(0, Math.min(1, ((World.t - t0) * 1000 - t[i - 1]) / Math.max(1, t[i] - t[i - 1])));
                World.ride(X[i - 1] + u * (X[i] - X[i - 1]), Y[i - 1] + u * (Y[i] - Y[i - 1]), Hd[i - 1] + u * (Hd[i] - Hd[i - 1]), 0, w, col("volts")[i]);
                World.HX = cell[0][i]; World.HY = cell[1][i]; World.HX2 = other[0][i]; World.HY2 = other[1][i];
                World.step(0.001); World.deliver();
            }
            World.ride(X[i], Y[i], Hd[i], 0, w, col("volts")[i]);
            World.rideOdo(col("x")[i], col("y")[i], col("head")[i], ((int) col("flags")[i] >> 11 & 1) != 0);
            op.loop();
            double sd = World.turretDeg(World.potV), rd = col("deg")[i], p = World.m("turret").power;
            if (Math.abs(p - lastP) > 0.8) kicks++;
            if (Math.abs(col("turretP")[i] - col("turretP")[i - 1]) > 0.8) kicksR++;
            lastP = p;
            add(eFly, Math.abs(World.fly - (col("flyVelD")[i] + col("flyVelS")[i]) / 2));
            int fl = (int) col("flags")[i], mine;
            try { mine = own.getInt(op); } catch (Exception e) { throw new RuntimeException(e); }
            if (cl != null && mine != cl[i]) { seenSince = t[i]; continue; }      // each aims at another CELL
            boolean second = cl != null && cl[i] == World.SECOND_TAG;
            double tx = second ? World.HX2 : World.HX, ty = second ? World.HY2 : World.HY;
            boolean both = (fl & 8) != 0 && (fl & (2 | 4 | 64)) == 0 && tx < 1e5
                    && "AIM".equals(World.tele.last.get("TURRET"));
            if (!both) { seenSince = t[i]; continue; }                        // judged: both aim, same CELL for 1 s, not in the dead zone
            double[] v = vel(t, X, Y, Hd, i);
            double want = want(X[i], Y[i], Hd[i], v, tx, ty), er = norm(want - rd - slip), es = norm(want - sd - slip);
            double reach = norm(want - slip); if (reach > 45 && reach < 170) { seenSince = t[i]; continue; }
            csv.append(String.format(Locale.US, "%.0f,%.2f,%.2f,%.2f,%.2f,%.0f,%.0f,%.0f,%s%n", t[i], rd, sd, er, es, Math.toDegrees(w),
                    (col("flyVelD")[i] + col("flyVelS")[i]) / 2, World.fly, World.tele.last.get("TURRET")));
            if (t[i] - seenSince < 1000) continue;
            add(eDeg, Math.abs(sd - rd));
            robot.add(Math.abs(er)); sim.add(Math.abs(es));
            if (Math.abs(Math.toDegrees(w)) > 20 || Math.hypot(v[0], v[1]) > 300) { robotMv.add(Math.abs(er)); simMv.add(Math.abs(es)); }
        }
        op.stop();
        org.firstinspires.ftc.teamcode.MatchLog.ON = true;
        System.out.printf("=== REPLAY %s (real teleop code riding the logged robot motion) ===%n", name);
        if (!note.isEmpty()) System.out.println("   robot ran: " + note);
        System.out.printf("   turret aim error, deg        robot: median %5.2f  p90 %5.2f    sim: median %5.2f  p90 %5.2f   (%d loops)%n", pct(robot, 50), pct(robot, 90), pct(sim, 50), pct(sim, 90), sim.size());
        System.out.printf("   only while the robot moves   robot: median %5.2f  p90 %5.2f    sim: median %5.2f  p90 %5.2f   (%d loops)%n", pct(robotMv, 50), pct(robotMv, 90), pct(simMv, 50), pct(simMv, 90), simMv.size());
        System.out.printf("   sim turret vs robot turret: mean %.2f deg    full-power kicks: robot %d, sim %d%n", eDeg[0] / Math.max(1, eDeg[2]), kicksR, kicks);
        System.out.println("   turret trim learned by the code: " + World.tele.last.get("Turret trim"));
        System.out.printf("   flywheel  mean %.0f ticks/s   max %.0f%n", eFly[0] / eFly[2], eFly[1]);
        new File("out-logs").mkdirs();
        try (FileWriter w = new FileWriter("out-logs/replay_" + tag + ".csv")) { w.write(csv.toString()); }
        System.out.println("   side by side: out-logs/replay_" + tag + ".csv (open in a spreadsheet, plot robot vs sim)");
        return new double[]{eDeg[0] / Math.max(1, eDeg[2]), pct(robot, 50), pct(sim, 50), pct(robotMv, 50), pct(simMv, 50), kicksR, kicks};
    }

    static String tag = "";                                              // file name of the log
    static double PIVOT = 70, slip = 0;                                  // turret pivot ahead of the odometry point (fitted, mm)
    static boolean USE_CODE_GAINS = Boolean.getBoolean("codegains");      // -Dcodegains=true: ignore the logged dashboard values

    /** How far the turret really points from its pot angle (deg). The CELL stands still: when the robot moves, the CELL
     *  as seen by the camera must move the opposite way. The angle between the two = the pot error. */
    static double[] turretSlip() {
        double[] t = col("t"), X = despike(col("x"), 40), Y = despike(col("y"), 40), Hd = despike(unwrap(col("head")), 0.12), deg = col("deg"), fr = col("frame"), cl = col("cell");
        List<Double> out = new ArrayList<>();
        ArrayDeque<double[]> seen = new ArrayDeque<>();                   // t, px, py, qx, qy, cell
        for (int i = 2; i < n; i++) {
            if (fr[i] < 1) continue;
            double tp = t[i] - col("camStale")[i], h = at(t, Hd, i, tp), a = h + Math.toRadians(at(t, deg, i, tp));
            double fast = Math.abs(at(t, deg, i, tp + 10) - at(t, deg, i, tp - 10)) / 0.02 + Math.toDegrees(Math.abs(at(t, Hd, i, tp + 10) - at(t, Hd, i, tp - 10))) / 0.02;
            if (fast > 90) continue;
            double px = at(t, X, i, tp) + PIVOT * Math.cos(h), py = at(t, Y, i, tp) + PIVOT * Math.sin(h), f = col("camF")[i], l = col("camL")[i];
            double[] now = {tp, px, py, f * Math.cos(a) - l * Math.sin(a), f * Math.sin(a) + l * Math.cos(a), cl == null ? 0 : cl[i]};
            while (!seen.isEmpty() && (tp - seen.peek()[0] > 4000 || seen.peek()[5] != now[5])) seen.poll();
            for (double[] o : seen) {
                double mx = o[1] - px, my = o[2] - py, qx = now[3] - o[3], qy = now[4] - o[4], m = Math.hypot(mx, my), q = Math.hypot(qx, qy);
                if (m < 400) continue;
                double d = norm(Math.toDegrees(Math.atan2(my, mx) - Math.atan2(qy, qx)));
                if (q > 0.75 * m && q < 1.33 * m && Math.abs(d) < 45) out.add(d);
                break;
            }
            seen.add(now);
        }
        return new double[]{out.size() < 40 ? 0 : pct(out, 50), out.size(), pct(out, 25), pct(out, 75)};
    }
    static double at(double[] t, double[] v, int i, double tp) {         // v at time tp, looking back from row i
        while (i > 0 && t[i] > tp) i--;
        if (i + 1 >= n) return v[i];
        return v[i] + Math.max(0, Math.min(1, (tp - t[i]) / Math.max(1, t[i + 1] - t[i]))) * (v[i + 1] - v[i]);
    }

    /** Where the CELL really was, every row: median of the corrected camera points within 0.6 s (last one if not seen). */
    static double[][] trueCell(double[] t, double[] X, double[] Y, double[] Hd, int base) {
        List<double[]> pts = new ArrayList<>();
        double[] cl = col("cell");
        for (int i = 2; i < n; i++) {
            if (col("frame")[i] < 1 || (cl == null ? base >= 0 : cl[i] != base)) continue;
            double tp = t[i] - col("camStale")[i], h = at(t, Hd, i, tp), a = h + Math.toRadians(at(t, col("deg"), i, tp) + slip), f = col("camF")[i], l = col("camL")[i];
            pts.add(new double[]{tp, at(t, X, i, tp) + PIVOT * Math.cos(h) + f * Math.cos(a) - l * Math.sin(a), at(t, Y, i, tp) + PIVOT * Math.sin(h) + f * Math.sin(a) + l * Math.cos(a), cl == null ? 0 : cl[i]});
        }
        double[][] out = new double[2][n];
        Arrays.fill(out[0], 1e6); Arrays.fill(out[1], 1e6);
        int lo = 0;
        for (int i = 0; i < n; i++) {
            while (lo < pts.size() && pts.get(lo)[0] < t[i] - 600) lo++;
            List<Double> a = new ArrayList<>(), b = new ArrayList<>();
            for (int j = lo; j < pts.size() && pts.get(j)[0] < t[i] + 600; j++) { a.add(pts.get(j)[1]); b.add(pts.get(j)[2]); }
            if (a.size() >= 3) { out[0][i] = pct(a, 50); out[1][i] = pct(b, 50); }
            else if (i > 0) { out[0][i] = out[0][i - 1]; out[1][i] = out[1][i - 1]; }
        }
        return out;
    }

    /** Pivot velocity (mm/s) from the log, +/- 3 rows. */
    static double[] vel(double[] t, double[] X, double[] Y, double[] Hd, int i) {
        int a = Math.max(0, i - 3), b = Math.min(n - 1, i + 3); double dt = Math.max(1, t[b] - t[a]) / 1000;
        return new double[]{(X[b] - X[a] + PIVOT * (Math.cos(Hd[b]) - Math.cos(Hd[a]))) / dt, (Y[b] - Y[a] + PIVOT * (Math.sin(Hd[b]) - Math.sin(Hd[a]))) / dt};
    }
    /** Where the turret should point (deg, robot frame), with the lead for shooting while moving. */
    static double want(double x, double y, double h, double[] v, double tx, double ty) {
        double px = x + PIVOT * Math.cos(h), py = y + PIVOT * Math.sin(h), ax = tx, ay = ty;
        if (org.firstinspires.ftc.teamcode.teleop.lite.TeleopLite.SOTM) for (int k = 0; k < 3; k++) {
            double tof = org.firstinspires.ftc.teamcode.teleop.lite.TeleopLite.TOF_S + org.firstinspires.ftc.teamcode.teleop.lite.TeleopLite.TOF_S_PER_M * Math.hypot(ax - px, ay - py) / 1000;
            ax = tx - v[0] * tof; ay = ty - v[1] * tof;
        }
        return Math.toDegrees(Math.atan2(ay - py, ax - px) - h);
    }
    static double norm(double d) { return Math.toDegrees(World.wrap(Math.toRadians(d))); }
    static double pct(List<Double> v, double p) { if (v.isEmpty()) return 0; List<Double> s = new ArrayList<>(v); Collections.sort(s); return s.get((int) Math.min(s.size() - 1, p / 100 * s.size())); }
    static double[] unwrap(double[] h) { double[] o = h.clone(); for (int i = 1; i < o.length; i++) o[i] = o[i - 1] + World.wrap(h[i] - h[i - 1]); return o; }
    /** Bad Pinpoint reads (one loop, then back) out: median of 3. */
    static double[] despike(double[] v, double lim) {
        double[] o = v.clone();
        for (int i = 1; i + 1 < v.length; i++) { double m = Math.max(Math.min(v[i - 1], v[i]), Math.min(Math.max(v[i - 1], v[i]), v[i + 1])); if (Math.abs(v[i] - m) > lim) o[i] = m; }
        return o;
    }

    static void add(double[] e, double v) { e[0] += v; e[1] = Math.max(e[1], v); e[2]++; }
    static void step(double dt) { for (int i = 0; i < Math.round(dt / 0.001); i++) { World.step(0.001); World.deliver(); } }

    static void pad(int i) {
        Gamepad g = World.pad;
        g.left_stick_y = (float) col("lsy")[i]; g.right_stick_x = (float) col("rsx")[i];
        g.left_trigger = (float) col("lt")[i]; g.right_trigger = (float) col("rt")[i];
        int b = (int) col("btn")[i];
        g.touchpad = (b & 1) != 0; g.dpad_up = (b & 2) != 0; g.dpad_down = (b & 4) != 0; g.dpad_left = (b & 8) != 0;
        g.dpad_right = (b & 16) != 0; g.square = (b & 32) != 0; g.triangle = (b & 64) != 0; g.right_bumper = (b & 128) != 0;
        g.share = (b & 256) != 0; g.circle = (b & 512) != 0; g.left_bumper = (b & 1024) != 0; g.cross = (b & 2048) != 0;
    }
}
