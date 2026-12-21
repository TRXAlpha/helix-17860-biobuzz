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
        Properties p = fitAll();
        if (save) {
            try (FileWriter w = new FileWriter("fit.properties")) { p.store(w, "fitted from " + a[0]); }
            System.out.println("   saved fit.properties (every sim test now uses it; delete it for the defaults)");
        }
        World.FIT = p;
        replay();
    }

    // ===================== log =====================

    static void load(String file) throws IOException {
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

    /** Shrinking grid search: 7 points a value, around the best so far, 6 rounds. Light and good enough. */
    static double[] search(ToDoubleFunction<double[]> f, double[] start, double[] lo, double[] hi) {
        int d = start.length;
        double[] best = start.clone(), span = new double[d];
        for (int j = 0; j < d; j++) span[j] = (hi[j] - lo[j]) / 2;
        double bestE = f.applyAsDouble(best);
        for (int round = 0; round < 6; round++) {
            int[] idx = new int[d];
            double[] center = best.clone();
            while (true) {
                double[] q = new double[d];
                for (int j = 0; j < d; j++) q[j] = Math.max(lo[j], Math.min(hi[j], center[j] + (idx[j] - 3) / 3.0 * span[j]));
                double e = f.applyAsDouble(q);
                if (!Double.isNaN(e) && (Double.isNaN(bestE) || e < bestE)) { bestE = e; best = q; }
                int j = 0;
                while (j < d && ++idx[j] == 7) idx[j++] = 0;
                if (j == d) break;
            }
            for (int j = 0; j < d; j++) span[j] /= 2.5;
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

    /** Real teleop code, fitted sim, logged sticks + buttons. Prints sim vs robot; writes replay_<name>.csv. */
    static void replay() throws IOException {
        org.firstinspires.ftc.teamcode.MatchLog.ON = false;              // do not log the replay itself
        org.firstinspires.ftc.teamcode.teleop.lite.TeleopLite.SWAP_INTAKE_STAGIU = false;   // sim robot config is not swapped
        boolean red = name.contains("red");
        World.reset();
        World.FIRST_TAG = red ? 34 : 38;
        World.OTHER_TAGS = red ? new int[]{30, 38, 42} : new int[]{30, 34, 42};
        World.x = World.y = World.h = 0;                                  // odometry was reset at INIT: same frame
        World.potV = col("potRaw")[0];
        int seen = -1;
        for (int i = 0; i < n && seen < 0; i++) if (((int) col("flags")[i] & 8) != 0) seen = i;
        if (seen >= 0) { World.HX = col("fx")[seen]; World.HY = col("fy")[seen]; }
        else { World.HX = 1e6; World.HY = 1e6; }                          // never saw the CELL
        for (String kv : note.split("\\s+")) {                      // the values the robot ran (build note on line 1)
            String[] p = kv.split("=");
            if (p.length != 2) continue;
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
        OpMode op = red ? new TeleopLiteRed() : new TeleopLiteBlue();
        op.init();
        for (int i = 0; i < 25; i++) { op.init_loop(); step(0.02); }
        op.start();
        double t0 = World.t;
        double[] eDeg = new double[3], eFly = new double[3], ePos = new double[3];
        int shots = 0;
        StringBuilder csv = new StringBuilder("t,robotDeg,simDeg,robotFly,simFly,robotX,simX,robotY,simY,simTurret,simTags\n");
        for (int i = 0; i + 1 < n; i++) {
            pad(i);
            while ((World.t - t0) * 1000 < col("t")[i] - 0.5) step(0.001);   // same loop timing as the robot
            op.loop();
            double sd = World.turretDeg(World.potV), rd = col("deg")[i];
            double rf = (col("flyVelD")[i] + col("flyVelS")[i]) / 2;
            double dp = Math.hypot(World.x - col("x")[i], World.y - col("y")[i]);
            add(eDeg, Math.abs(sd - rd)); add(eFly, Math.abs(World.fly - rf)); add(ePos, dp);
            csv.append(String.format(Locale.US, "%.0f,%.2f,%.2f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%s,%s%n",
                    col("t")[i], rd, sd, rf, World.fly, col("x")[i], World.x, col("y")[i], World.y,
                    World.tele.last.get("TURRET"), String.valueOf(World.tele.last.get("Tags / dist")).replace(",", "")));
        }
        op.stop();
        org.firstinspires.ftc.teamcode.MatchLog.ON = true;
        int robotShots = 0;
        for (int i = 1; i < n; i++) if (col("stagiuP")[i] > 0.5 && col("stagiuP")[i - 1] <= 0.5) robotShots++;
        System.out.printf("=== REPLAY %s (real teleop code, logged sticks, fitted sim) ===%n", name);
        if (!note.isEmpty()) System.out.println("   robot ran: " + note);
        System.out.printf("   turret    mean %.2f deg      max %.1f deg%n", eDeg[0] / eDeg[2], eDeg[1]);
        System.out.printf("   flywheel  mean %.0f ticks/s   max %.0f%n", eFly[0] / eFly[2], eFly[1]);
        System.out.printf("   position  mean %.0f mm         max %.0f mm (drifts: no camera on the drive)%n", ePos[0] / ePos[2], ePos[1]);
        System.out.printf("   feed bursts: robot %d, sim %d%n", robotShots, World.shots);
        new File("out-logs").mkdirs();
        try (FileWriter w = new FileWriter("out-logs/replay_" + name + ".csv")) { w.write(csv.toString()); }
        System.out.println("   side by side: out-logs/replay_" + name + ".csv (open in a spreadsheet, plot robot vs sim)");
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
