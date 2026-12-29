package sim3d;

import java.io.*;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.*;
import java.util.stream.IntStream;

/**
 * Makes the sim drive like the real robot. Put TeleopLite match logs (/sdcard/FIRST/lite_logs/*.csv) into sim3d/settings and start the sim:
 * it cuts the logs into 0.6 s pieces, drives each piece again with the logged motor powers and volts, and searches the friction, drag, torque and
 * turn resistance that end nearest to where the Pinpoint says the robot went. Then it writes DRIVE_FRIC, DRIVE_EFF, DRIVE_T, TURN_T and TURN_SCRUB into robot.properties.
 */
public class DriveFit {
    static final double LEN = 0.6; static double cap = 0.12;        // s, m: a miss much bigger than this is a push or a wall, it hardly counts
    static class Log { double[] t, x, y, h, l, r, v; }
    static class Piece { Log g; int i, n; double vx, vy, w; }
    public static double before, after; public static int pieces;

    /** Runs only when the logs in the folder are new. Returns a line for the screen ("" = nothing to do). */
    static String auto(File home) {
        File dir = new File(home, "settings"), mark = new File(dir, "drive_fit.txt"); File[] f = dir.listFiles((d, n) -> n.toLowerCase().endsWith(".csv")); if (f == null) return "";
        Arrays.sort(f); List<File> logs = new ArrayList<>(); StringBuilder id = new StringBuilder();
        for (File q : f) if (isLog(q)) { logs.add(q); id.append(q.getName()).append(' ').append(q.length()).append('\n'); }
        if (logs.isEmpty()) return "";
        try { if (mark.exists() && new String(Files.readAllBytes(mark.toPath()), StandardCharsets.UTF_8).startsWith(id + "=")) return ""; } catch (IOException ignored) { }
        System.out.println("New match log in settings: the sim learns how your robot drives and aims (up to a minute) ...");
        String s = fit(logs), tu = TurretFit.fit(logs);
        if (!tu.isEmpty()) try { for (String k : TurretFit.KEYS) Main.set(k, P.class.getField(k).getDouble(null)); } catch (Exception e) { tu = "could not write robot.properties: " + e; }
        if (s.startsWith("OK")) try { File p = new File(home, "robot.properties"); Main.set("DRIVE_FRIC", P.DRIVE_FRIC); Main.set("DRIVE_EFF", P.DRIVE_EFF); Main.set("DRIVE_T", P.DRIVE_T); Main.set("TURN_T", P.TURN_T); Main.set("TURN_SCRUB", P.TURN_SCRUB); P.load(p); } catch (Exception e) { s = "could not write robot.properties: " + e; }
        try { Files.write(mark.toPath(), (id + "=" + (s.startsWith("OK") ? P.DRIVE_T + " " + P.TURN_T : "failed") + "\n" + s + "\n" + tu + "\n").getBytes(StandardCharsets.UTF_8)); } catch (IOException ignored) { }
        s = tu.isEmpty() ? s : s + "\n" + tu; System.out.println("  " + s.replace("\n", "\n  ")); return s;
    }
    /** Do the numbers in use come from a log? */
    static boolean used(File home) { try { return new String(Files.readAllBytes(new File(home, "settings/drive_fit.txt").toPath()), StandardCharsets.UTF_8).contains("=" + P.DRIVE_T + " " + P.TURN_T + "\n"); } catch (IOException e) { return false; } }
    static boolean isLog(File f) { try (BufferedReader r = new BufferedReader(new FileReader(f))) { for (int i = 0; i < 2; i++) { String l = r.readLine(); if (l != null && l.contains("driveL") && l.contains("head")) return true; } } catch (IOException ignored) { } return false; }

    static Log read(File f) throws IOException {
        List<double[]> o = new ArrayList<>(); int[] c = null; String[] want = {"t", "x", "y", "head", "driveL", "driveR", "volts"};
        for (String s : Files.readAllLines(f.toPath(), StandardCharsets.UTF_8)) {
            if (s.startsWith("#")) continue; String[] q = s.split(",");
            if (c == null) { List<String> h = Arrays.asList(q); c = new int[7]; for (int i = 0; i < 7; i++) if ((c[i] = h.indexOf(want[i])) < 0) throw new IOException("no column " + want[i]); continue; }
            try { double[] d = new double[7]; for (int i = 0; i < 7; i++) d[i] = Double.parseDouble(q[c[i]]); if (o.isEmpty() || d[0] > o.get(o.size() - 1)[0]) o.add(d); } catch (RuntimeException ignored) { }   // half-written last line
        }
        Log g = new Log(); int n = o.size(); double[][] a = new double[7][n]; for (int i = 0; i < n; i++) for (int k = 0; k < 7; k++) a[k][i] = o.get(i)[k];
        for (int i = 0; i < n; i++) { a[0][i] /= 1000; a[1][i] /= 1000; a[2][i] /= 1000; a[4][i] *= -1; a[5][i] *= -1; }      // ms, mm; stick up = negative power = forward
        for (int i = 1; i < n; i++) a[3][i] = a[3][i - 1] + Math.IEEEremainder(a[3][i] - a[3][i - 1], 2 * Math.PI);          // heading without jumps
        double cf = 0, ct = 0; for (int i = 2; i < n - 8; i++) { double u = Math.cos(a[3][i]), z = Math.sin(a[3][i]); cf += (a[4][i] + a[5][i]) * ((a[1][i + 6] - a[1][i]) * u + (a[2][i + 6] - a[2][i]) * z); ct += (a[5][i] - a[4][i]) * (a[3][i + 6] - a[3][i]); }
        if (cf < 0) for (int i = 0; i < n; i++) { double u = a[4][i]; a[4][i] = -a[5][i]; a[5][i] = -u; }                      // this log counts forward the other way round
        if (ct < 0) for (int i = 0; i < n; i++) { double u = a[4][i]; a[4][i] = a[5][i]; a[5][i] = u; }
        g.t = a[0]; g.x = a[1]; g.y = a[2]; g.h = a[3]; g.l = a[4]; g.r = a[5]; g.v = a[6]; return g;
    }
    static double slope(double[] t, double[] a, int i) { double mt = 0, ma = 0, p = 0, q = 0; for (int k = i - 2; k <= i + 2; k++) { mt += t[k] / 5; ma += a[k] / 5; } for (int k = i - 2; k <= i + 2; k++) { p += (t[k] - mt) * (a[k] - ma); q += (t[k] - mt) * (t[k] - mt); } return p / q; }

    /** Rows where X or Y is stuck although the motors pushed the robot along that axis (21 Dec: Y stuck at -8743 mm for 20 minutes, the heading worked). A short push at a wall does not count. */
    static boolean[] stuck(double[] t, double[] x, double[] y, double[] h, double[] l, double[] r) {
        int n = t.length; boolean[] o = new boolean[n];
        for (int k = 0; k < 2; k++) { double[] a = k == 0 ? x : y; for (int i = 0; i < n; ) { double push = 0; int j = i; for (; j + 1 < n && a[j + 1] == a[i]; j++) push += Math.abs(l[j] + r[j]) / 2 * Math.abs(k == 0 ? Math.cos(h[j]) : Math.sin(h[j])) * Math.min(0.1, t[j + 1] - t[j]); if (push > 3) for (int m = i; m <= j; m++) o[m] = true; i = j + 1; } }
        return o; }
    static List<Piece> cut(Log g) {
        List<Piece> o = new ArrayList<>(); int n = g.t.length; boolean[] no = stuck(g.t, g.x, g.y, g.h, g.l, g.r);
        for (int i = 2; i < n - 3; ) {
            int k = i; double pow = 0, dist = 0; boolean ok = g.v[i] > 7;
            while (k < n - 3 && g.t[k] - g.t[i] < LEN && ok) { double dt = g.t[k + 1] - g.t[k], d = Math.hypot(g.x[k + 1] - g.x[k], g.y[k + 1] - g.y[k]);
                if (dt > 0.1 || d / dt > 3.5 || Math.abs(g.h[k + 1] - g.h[k]) / dt > 14) ok = false; pow = Math.max(pow, Math.max(Math.abs(g.l[k]), Math.abs(g.r[k]))); dist += d + 0.2 * Math.abs(g.h[k + 1] - g.h[k]); k++; }
            double all = 0; for (int j = i; j < k; j++) all += (Math.abs(g.l[j]) + Math.abs(g.r[j])) / 2 / (k - i); if (all > 0.45 && dist < 0.10 || dist == 0 || no[i] || no[k]) ok = false;      // strong power, no motion: it pushes against something. No change at all: a frozen Pinpoint
            if (ok && k < n - 3 && (pow > 0.1 || dist > 0.05)) { Piece p = new Piece(); p.g = g; p.i = i; p.n = k - i; p.vx = slope(g.t, g.x, i); p.vy = slope(g.t, g.y, i); p.w = slope(g.t, g.h, i); if (Math.hypot(p.vx, p.vy) < 3.5) o.add(p); }
            double t0 = g.t[i]; while (i < n - 3 && g.t[i] - t0 < LEN / 2) i++;
        }
        return o;
    }

    /** Typical miss in m (0.25 m per rad of heading). q = dry friction, torque that arrives, drag, turn resistance: dry, growing with the turn rate. */
    static double err(List<Piece> ps, double[] q) {
        double[] m = misses(ps, q); double e = 0; for (double d : m) e += d * d / (1 + d * d / (cap * cap)); return Math.sqrt(e / Math.max(1, m.length)); }
    static double[] misses(List<Piece> ps, double[] q) {
        return IntStream.range(0, ps.size()).parallel().mapToDouble(j -> {
            Piece p = ps.get(j); Log g = p.g; Phys f = bare(q); f.rx = g.x[p.i]; f.ry = g.y[p.i]; f.rh = g.h[p.i]; double c = Math.cos(f.rh), s = Math.sin(f.rh), v = p.vx * c + p.vy * s, r = P.WHEEL_D / 2;
            f.rw = p.w; f.rvx = v * c - p.w * P.CG_X * s; f.rvy = v * s + p.w * P.CG_X * c; f.wL = (v - p.w * P.TRACK / 2) / r; f.wR = (v + p.w * P.TRACK / 2) / r; f.brakeL = f.brakeR = true;
            double e = 0, owe = 0; int m = 0, h0 = p.i;
            for (int i = p.i; i < p.i + p.n; i++) { f.pwrL = g.l[i]; f.pwrR = g.r[i]; f.vbat = g.v[i]; owe += g.t[i + 1] - g.t[i]; int k = (int) Math.round(owe / Phys.DT); owe -= k * Phys.DT; while (k-- > 0) f.alone();
                if (i + 1 - h0 >= p.n / 3 || i + 1 == p.i + p.n) { h0 = i + 1; double d = Math.hypot(Math.hypot(f.rx - g.x[i + 1], f.ry - g.y[i + 1]), 0.25 * Math.IEEEremainder(f.rh - g.h[i + 1], 2 * Math.PI)); e += d * d; m++; } }
            return Math.sqrt(e / Math.max(1, m)); }).toArray();
    }
    static double median(double[] a) { double[] b = a.clone(); Arrays.sort(b); return b[b.length / 2]; }
    static Phys bare(double[] q) { Phys f = new Phys(); f.motor(q[1]); f.gearFr = q[0]; f.drag = q[2]; f.scrub = q[3]; f.spin = q[4]; f.noWalls = true; return f; }
    static final double[] LO = {0, 0.4, 0, 0, 0}, HI = {0.45, 1, 0.12, 6, 6}, STEP = {0.05, 0.1, 0.008, 0.6, 0.4}; static final int N = 5;
    static double cost(List<Piece> ps, double[] q) { double pen = 0; double[] c = q.clone(); for (int i = 0; i < N; i++) { c[i] = Math.max(LO[i], Math.min(HI[i], q[i])); pen += Math.abs(q[i] - c[i]) / STEP[i]; } return err(ps, c) * (1 + 0.1 * pen); }

    static double[] search(List<Piece> ps, double[] s, int n) { double[] x = search(q -> cost(ps, q), s, STEP, HI, n); for (int d = 0; d < N; d++) x[d] = Math.max(LO[d], Math.min(HI[d], x[d])); return x; }
    /** Nelder-Mead. */
    static double[] search(java.util.function.ToDoubleFunction<double[]> cost, double[] s, double[] step, double[] top, int n) {
        int N = s.length; double[][] x = new double[N + 1][]; double[] f = new double[N + 1]; for (int i = 0; i <= N; i++) { x[i] = s.clone(); if (i > 0) x[i][i - 1] += x[i][i - 1] + step[i - 1] > top[i - 1] ? -step[i - 1] : step[i - 1]; f[i] = cost.applyAsDouble(x[i]); }
        for (int k = 0; k < n; k++) {
            for (int i = 1; i <= N; i++) for (int j = i; j > 0 && f[j] < f[j - 1]; j--) { double t = f[j]; f[j] = f[j - 1]; f[j - 1] = t; double[] u = x[j]; x[j] = x[j - 1]; x[j - 1] = u; }
            double[] c = new double[N]; for (int i = 0; i < N; i++) for (int d = 0; d < N; d++) c[d] += x[i][d] / N;
            double[] a = mix(c, x[N], -1); double fa = cost.applyAsDouble(a);
            if (fa < f[0]) { double[] b = mix(c, x[N], -2); double fb = cost.applyAsDouble(b); if (fb < fa) { x[N] = b; f[N] = fb; } else { x[N] = a; f[N] = fa; } }
            else if (fa < f[N - 1]) { x[N] = a; f[N] = fa; }
            else { double[] b = mix(c, x[N], fa < f[N] ? -0.5 : 0.5); double fb = cost.applyAsDouble(b); if (fb < Math.min(fa, f[N])) { x[N] = b; f[N] = fb; } else for (int i = 1; i <= N; i++) { x[i] = mix(x[0], x[i], 0.5); f[i] = cost.applyAsDouble(x[i]); } }
        }
        int b = 0; for (int i = 1; i <= N; i++) if (f[i] < f[b]) b = i; return x[b];
    }
    static double[] mix(double[] c, double[] x, double k) { double[] o = new double[c.length]; for (int i = 0; i < o.length; i++) o[i] = c[i] + k * (x[i] - c[i]); return o; }
    static <T> List<T> some(List<T> p, int n) { if (p.size() <= n) return p; List<T> o = new ArrayList<>(); for (int i = 0; i < n; i++) o.add(p.get((int) ((long) i * p.size() / n))); return o; }

    static String fit(List<File> logs) {
        List<Piece> all = new ArrayList<>(); StringBuilder bad = new StringBuilder(); for (File f : logs) try { all.addAll(cut(read(f))); } catch (Exception e) { bad.append(' ').append(f.getName()).append(": ").append(e.getMessage()).append('.'); }
        int strong = 0; for (Piece p : all) { double m = 0; for (int i = p.i; i < p.i + p.n; i++) m = Math.max(m, Math.max(Math.abs(p.g.l[i]), Math.abs(p.g.r[i]))); if (m > 0.6) strong++; }
        pieces = all.size(); if (all.size() < 30 || strong < 10) return "Not enough driving in the log (" + all.size() + " useful pieces, " + strong + " near full stick; it needs 30 and 10). Nothing changed." + bad;
        Phys now = new Phys(); now.setup(); double[] q0 = {P.DRIVE_FRIC, P.DRIVE_EFF, now.drag, now.scrub, now.spin}; List<Piece> few = some(all, 60), many = some(all, 240); cap = 0.12;
        double[] best = null; double fb = 9; for (double[] s : new double[][]{q0, {0.08, 0.85, 0.003, 0.8, 0.2}, {0.2, 0.7, 0.02, 1.5, 1}}) { double[] q = search(few, s, 90); double e = cost(few, q); if (e < fb) { fb = e; best = q; } }
        for (int k = 0; k < 2; k++) { cap = Math.max(0.008, 1.5 * median(misses(many, best))); best = search(many, best, 80); }      // now the undisturbed pieces decide
        before = median(misses(many, q0)); after = median(misses(many, best));
        if (err(many, best) > err(many, q0) * 1.001) return "The log fits no better than the numbers you have. Nothing changed.";
        Phys f = bare(best); double a = f.time(false), b = f.time(true); if (a > 12 || b > 60) return String.format(Locale.US, "The log gives a robot that hardly moves (4 tiles in %.1f s, 5 turns in %.1f s). Is it a log of a real drive? Nothing changed.", a, b);
        P.DRIVE_FRIC = Math.round(best[0] * 1000) / 1000.0; P.DRIVE_EFF = Math.round(best[1] * 1000) / 1000.0; P.TURN_SCRUB = Math.round(best[3] * 100) / 100.0; P.DRIVE_T = Math.round(a * 100) / 100.0; P.TURN_T = Math.round(b * 100) / 100.0; now = new Phys(); now.setup();
        return String.format(Locale.US, "OK: %s. Typical miss after 0.6 s: %.1f cm (before: %.1f cm), %d pieces.%s", now.driveNote, after * 100, before * 100, all.size(), bad);
    }
}
