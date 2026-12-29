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
    static double LEN = 0.6; static final double TURN_M = 0.4; static double cap = 0.12;        // s, m: a miss much bigger than this is a push or a wall, it hardly counts
    static class Log { double[] t, x, y, h, l, r, v; boolean[] no; }
    static class Piece { Log g; int i, n; double vx, vy, w; }
    public static double before, after; public static int pieces;

    /** Runs only when the logs in the folder are new. Returns a line for the screen ("" = nothing to do). */
    static String auto(File home) {
        File dir = new File(home, "settings"), mark = new File(dir, "drive_fit.txt"); File[] f = dir.listFiles((d, n) -> n.toLowerCase().endsWith(".csv")); if (f == null) return "";
        Arrays.sort(f); List<File> logs = new ArrayList<>(); StringBuilder id = new StringBuilder();
        for (File q : f) if (isLog(q)) { logs.add(q); id.append(q.getName()).append(' ').append(q.length()).append('\n'); }
        if (!RobotCalib.real().isEmpty()) id.append("robot_calib ").append(RobotCalib.real().hashCode()).append('\n');
        if (id.length() == 0) return "";
        try { if (mark.exists() && new String(Files.readAllBytes(mark.toPath()), StandardCharsets.UTF_8).startsWith(id + "=")) return ""; } catch (IOException ignored) { }
        System.out.println(logs.isEmpty() ? "New robot_calib.txt in settings ..." : "New match log in settings: the sim learns how your robot drives, aims and shoots (up to a minute) ...");
        Map<String, Double> old = numbers(); String s = "", tu = "", fl = "", ca = "";
        if (!logs.isEmpty()) {
            Map<String, Double> o2 = numbers(); try { Sim.solveShot(); fl = FlyFit.fit(logs); } catch (RuntimeException e) { back(o2); fl = "FLYWHEEL: the log could not be used (" + e + "). Nothing changed."; }      // first: the drive needs the battery
            o2 = numbers(); try { s = fit(logs); } catch (RuntimeException e) { back(o2); s = "DRIVE: the log could not be used (" + e + "). Nothing changed."; }
            o2 = numbers(); try { tu = TurretFit.fit(logs); } catch (RuntimeException e) { back(o2); tu = "TURRET: the log could not be used (" + e + "). Nothing changed."; }
        }
        Set<String> k = new HashSet<>(); Map<String, Double> now = numbers(); ca = RobotCalib.learn(!now.get("FLY_VPV").equals(old.get("FLY_VPV")), !now.get("TURRET_GAIN").equals(old.get("TURRET_GAIN")), !now.get("RBAT").equals(old.get("RBAT")), k);
        now = numbers(); String e2 = ""; try { for (Map.Entry<String, Double> e : now.entrySet()) if (!e.getValue().equals(old.get(e.getKey()))) Main.set(e.getKey(), e.getValue()); P.load(new File(home, "robot.properties")); } catch (Exception e) { e2 = "could not write robot.properties: " + e; }
        s = String.join("\n", Arrays.asList(s, tu, fl, ca, e2)).replaceAll("\\n{2,}", "\n").trim();
        try { Files.write(mark.toPath(), (id + "=" + (s.startsWith("OK") ? P.DRIVE_T + " " + P.TURN_T : "failed") + "\n" + s + "\n").getBytes(StandardCharsets.UTF_8)); } catch (IOException ignored) { }
        System.out.println("  " + s.replace("\n", "\n  ")); return s;
    }
    private static Map<String, Double> numbers() { Map<String, Double> m = new TreeMap<>(); for (java.lang.reflect.Field f : P.class.getFields()) if (f.getType() == double.class) try { m.put(f.getName(), f.getDouble(null)); } catch (IllegalAccessException ignored) { } return m; }
    private static void back(Map<String, Double> m) { for (Map.Entry<String, Double> e : m.entrySet()) try { P.class.getField(e.getKey()).setDouble(null, e.getValue()); } catch (ReflectiveOperationException ignored) { } }
    /** Do the numbers in use come from a log? */
    static boolean used(File home) { try { return new String(Files.readAllBytes(new File(home, "settings/drive_fit.txt").toPath()), StandardCharsets.UTF_8).contains("=" + P.DRIVE_T + " " + P.TURN_T + "\n"); } catch (IOException e) { return false; } }
    static boolean isLog(File f) { if (f.getName().startsWith("points_")) return true; try (BufferedReader r = new BufferedReader(new FileReader(f))) { for (int i = 0; i < 2; i++) { String l = r.readLine(); if (l != null && l.contains("driveL") && l.contains("head")) return true; } } catch (IOException ignored) { } return false; }

    static final String[][] NAMES = {{"t"}, {"x", "pinX"}, {"y", "pinY"}, {"head", "pinHead"}, {"driveL", "left"}, {"driveR", "right"}, {"volts"}, {"head2"}, {"onHub"}, {"hubHead"}, {"test"}};      // names in a TeleopLite log, in an AUTO POINTS log
    static Log read(File f) throws IOException {
        List<double[]> o = new ArrayList<>(); int[] c = null; int K = NAMES.length;
        for (String s : Files.readAllLines(f.toPath(), StandardCharsets.UTF_8)) {
            if (s.startsWith("#")) continue; String[] q = s.split(",");
            if (c == null) { List<String> h = Arrays.asList(q); c = new int[K]; for (int i = 0; i < K; i++) { c[i] = -1; for (int j = NAMES[i].length - 1; j >= 0; j--) if (h.contains(NAMES[i][j])) c[i] = h.indexOf(NAMES[i][j]); if (c[i] < 0 && i < 7) throw new IOException("no column " + NAMES[i][0]); } continue; }
            try { double[] d = new double[K]; for (int i = 0; i < K; i++) d[i] = c[i] < 0 ? Double.NaN : Double.parseDouble(q[c[i]]); if (o.isEmpty() || d[0] > o.get(o.size() - 1)[0]) o.add(d); } catch (RuntimeException ignored) { }   // half-written last line
        }
        Log g = new Log(); int n = o.size(); double[][] a = new double[K][n]; for (int i = 0; i < n; i++) for (int k = 0; k < K; k++) a[k][i] = o.get(i)[k];
        for (int i = 0; i < n; i++) { a[0][i] /= 1000; a[1][i] /= 1000; a[2][i] /= 1000; a[4][i] *= -1; a[5][i] *= -1; }      // ms, mm; stick up = negative power = forward
        boolean[] no = stuck(a[0], a[1], a[2], a[3], a[4], a[5]);       // before the repair: after it nothing looks stuck any more
        mend(a[1], a[2], a[3], c != null && c[7] >= 0 && c[8] >= 0 ? a[7] : null, a[8]);
        double cf = 0, ct = 0; for (int i = 2; i < n - 8; i++) { double u = Math.cos(a[3][i]), z = Math.sin(a[3][i]), m = (a[1][i + 6] - a[1][i]) * u + (a[2][i + 6] - a[2][i]) * z, w = a[3][i + 6] - a[3][i]; if (Math.abs(m) > 0.6 || Math.abs(w) > 1) continue; cf += (a[4][i] + a[5][i]) * m; ct += (a[5][i] - a[4][i]) * w; }
        if (cf < 0) for (int i = 0; i < n; i++) { double u = a[4][i]; a[4][i] = -a[5][i]; a[5][i] = -u; }                      // this log counts forward the other way round
        if (ct < 0) for (int i = 0; i < n; i++) { double u = a[4][i]; a[4][i] = a[5][i]; a[5][i] = u; }
        g.t = a[0]; g.x = a[1]; g.y = a[2]; g.h = a[3]; g.l = a[4]; g.r = a[5]; g.v = a[6]; g.no = no; return g;
    }
    /** The path as it really was. 29 Dec: the heading of the Pinpoint was dead for hours, and it counts X and Y along that dead heading. So: take every small step along the robot
     *  (that is right), and walk it again along the heading that the code used (h2 = hub gyro where onHub is 1). Jumps (wrong reads, resets) are left out. Heading without jumps. */
    static void mend(double[] x, double[] y, double[] h, double[] h2, double[] onHub) {
        double px = x.length > 0 ? x[0] : 0, py = y.length > 0 ? y[0] : 0, X = px, Y = py, H = h.length > 0 ? h[0] : 0, raw = H;
        for (int i = 1; i < x.length; i++) {
            double dr = Math.IEEEremainder(h[i] - raw, 2 * Math.PI), dx = x[i] - px, dy = y[i] - py, mid = raw + dr / 2;
            double fw = dx * Math.cos(mid) + dy * Math.sin(mid), si = dy * Math.cos(mid) - dx * Math.sin(mid); raw = h[i]; px = x[i]; py = y[i];
            double dH = h2 != null && onHub[i] > 0.5 && onHub[i - 1] > 0.5 ? Math.IEEEremainder(h2[i] - h2[i - 1], 2 * Math.PI) : dr; if (Math.hypot(fw, si) > 0.25 || Math.abs(dH) > 1) { fw = si = 0; dH = 0; }
            X += fw * Math.cos(H + dH / 2) - si * Math.sin(H + dH / 2); Y += fw * Math.sin(H + dH / 2) + si * Math.cos(H + dH / 2); H += dH; x[i] = X; y[i] = Y; h[i] = H; }
    }
    static double slope(double[] t, double[] a, int i) { double mt = 0, ma = 0, p = 0, q = 0; for (int k = i - 2; k <= i + 2; k++) { mt += t[k] / 5; ma += a[k] / 5; } for (int k = i - 2; k <= i + 2; k++) { p += (t[k] - mt) * (a[k] - ma); q += (t[k] - mt) * (t[k] - mt); } return p / q; }

    /** Rows where X or Y is stuck although the motors pushed the robot along that axis (21 Dec: Y stuck at -8743 mm for 20 minutes, the heading worked). A short push at a wall does not count.
     *  1 to 3 rows with garbage in between (a bad read) do not end it. */
    static boolean[] stuck(double[] t, double[] x, double[] y, double[] h, double[] l, double[] r) {
        int n = t.length; boolean[] o = new boolean[n];
        for (int k = 0; k < 2; k++) { double[] a = k == 0 ? x : y; for (int i = 0; i < n; ) { double push = 0; int j = i; for (; j + 1 < n && (a[j + 1] == a[i] || j + 2 < n && a[j + 2] == a[i] || j + 3 < n && a[j + 3] == a[i] || j + 4 < n && a[j + 4] == a[i]); j++) push += Math.abs(l[j] + r[j]) / 2 * Math.abs(k == 0 ? Math.cos(h[j]) : Math.sin(h[j])) * Math.min(0.1, t[j + 1] - t[j]); if (push > 3) for (int m = i; m <= j; m++) o[m] = true; i = j + 1; } }
        return o; }
    static List<Piece> cut(Log g) {
        List<Piece> o = new ArrayList<>(); int n = g.t.length; boolean[] no = g.no;
        for (int i = 2; i < n - 3; ) {
            int k = i; double pow = 0, dist = 0; boolean ok = g.v[i] > 7;
            while (k < n - 3 && g.t[k] - g.t[i] < LEN && ok) { double dt = g.t[k + 1] - g.t[k], d = Math.hypot(g.x[k + 1] - g.x[k], g.y[k + 1] - g.y[k]);
                if (dt > 0.1 || d / dt > 3.5 || Math.abs(g.h[k + 1] - g.h[k]) / dt > 14) ok = false; pow = Math.max(pow, Math.max(Math.abs(g.l[k]), Math.abs(g.r[k]))); dist += d + 0.2 * Math.abs(g.h[k + 1] - g.h[k]); k++; }
            double turn = 0; for (int j = i; j < k; j++) turn += (g.r[j] - g.l[j]) / 2 * (g.t[j + 1] - g.t[j]); if (Math.abs(turn) > 0.15 && Math.abs(g.h[k] - g.h[i]) < 0.01) ok = false;      // turned hard, no change at all: the heading is dead
            double all = 0; for (int j = i; j < k; j++) all += (Math.abs(g.l[j]) + Math.abs(g.r[j])) / 2 / (k - i); if (all > 0.45 && dist < 0.10 || dist == 0 || no[i] || no[k]) ok = false;      // strong power, no motion: it pushes against something. No change at all: a frozen Pinpoint
            if (ok && k < n - 3 && (pow > 0.1 || dist > 0.05)) { Piece p = new Piece(); p.g = g; p.i = i; p.n = k - i; p.vx = slope(g.t, g.x, i); p.vy = slope(g.t, g.y, i); p.w = slope(g.t, g.h, i); if (Math.hypot(p.vx, p.vy) < 3.5) o.add(p); }
            double t0 = g.t[i]; while (i < n - 3 && g.t[i] - t0 < LEN / 2) i++;
        }
        return o;
    }

    /** Typical miss in m (TURN_M m per rad of heading). q = dry friction, torque that arrives, drag, turn resistance: dry, growing with the turn rate. */
    static double err(List<Piece> ps, double[] q) {
        double[] m = misses(ps, q); double e = 0; for (int i = 0; i < m.length; i++) { Piece p = ps.get(i); double d = m[i] * 0.6 / Math.max(0.6, p.g.t[p.i + p.n] - p.g.t[p.i]); e += d * d / (1 + d * d / (cap * cap)); } return Math.sqrt(e / Math.max(1, m.length)); }      // a long piece may miss more
    static double[] misses(List<Piece> ps, double[] q) {
        return IntStream.range(0, ps.size()).parallel().mapToDouble(j -> {
            Piece p = ps.get(j); Log g = p.g; Phys f = bare(q); f.rx = g.x[p.i]; f.ry = g.y[p.i]; f.rh = g.h[p.i]; double c = Math.cos(f.rh), s = Math.sin(f.rh), v = p.vx * c + p.vy * s, r = P.WHEEL_D / 2;
            f.rw = p.w; f.rvx = v * c - p.w * P.CG_X * s; f.rvy = v * s + p.w * P.CG_X * c; f.wL = (v - p.w * P.TRACK / 2) / r; f.wR = (v + p.w * P.TRACK / 2) / r; f.brakeL = f.brakeR = true;
            double e = 0, owe = 0; int m = 0, h0 = p.i;
            for (int i = p.i; i < p.i + p.n; i++) { f.pwrL = g.l[i]; f.pwrR = g.r[i]; f.vbat = g.v[i]; owe += g.t[i + 1] - g.t[i]; int k = (int) Math.round(owe / Phys.DT); owe -= k * Phys.DT; while (k-- > 0) f.alone();
                if (i + 1 - h0 >= p.n / 3 || i + 1 == p.i + p.n) { h0 = i + 1; double d = Math.hypot(Math.hypot(f.rx - g.x[i + 1], f.ry - g.y[i + 1]), TURN_M * Math.IEEEremainder(f.rh - g.h[i + 1], 2 * Math.PI)); e += d * d; m++; } }
            return Math.sqrt(e / Math.max(1, m)); }).toArray();
    }
    /** Drives one piece. {miss forward, miss sideways (m), miss heading (rad), way of the sim, way of the robot (m, along the heading), turn of the sim, of the robot (rad)}. */
    static double[] end(Piece p, double[] q) {
        Log g = p.g; Phys f = bare(q); f.rx = g.x[p.i]; f.ry = g.y[p.i]; f.rh = g.h[p.i]; double c = Math.cos(f.rh), s = Math.sin(f.rh), v = p.vx * c + p.vy * s, r = P.WHEEL_D / 2, owe = 0, ws = 0, wr = 0, ts = 0, h0 = f.rh;
        f.rw = p.w; f.rvx = v * c - p.w * P.CG_X * s; f.rvy = v * s + p.w * P.CG_X * c; f.wL = (v - p.w * P.TRACK / 2) / r; f.wR = (v + p.w * P.TRACK / 2) / r; f.brakeL = f.brakeR = true;
        for (int i = p.i; i < p.i + p.n; i++) { f.pwrL = g.l[i]; f.pwrR = g.r[i]; f.vbat = g.v[i]; owe += g.t[i + 1] - g.t[i]; int k = (int) Math.round(owe / Phys.DT); owe -= k * Phys.DT; double x = f.rx, y = f.ry, h = f.rh; while (k-- > 0) f.alone(); ts += Math.IEEEremainder(f.rh - h, 2 * Math.PI);
            ws += (f.rx - x) * Math.cos(f.rh) + (f.ry - y) * Math.sin(f.rh); wr += (g.x[i + 1] - g.x[i]) * Math.cos(g.h[i]) + (g.y[i + 1] - g.y[i]) * Math.sin(g.h[i]); }
        int e = p.i + p.n; double dx = f.rx - g.x[e], dy = f.ry - g.y[e]; return new double[]{dx * c + dy * s, dy * c - dx * s, Math.IEEEremainder(f.rh - g.h[e], 2 * Math.PI), ws, wr, ts, g.h[e] - h0}; }
    static double median(double[] a) { double[] b = a.clone(); Arrays.sort(b); return b[b.length / 2]; }
    static Phys bare(double[] q) { Phys f = new Phys(); f.motor(q[1]); f.gearFr = q[0]; f.drag = q[2]; f.scrub = q[3]; f.spin = q[4]; f.side = q[5]; f.grip = q[6]; f.pull = q[7]; f.creep = q[8]; f.noWalls = true; return f; }
    static final double[] LO = {0, 0.4, 0, 0, 0, 0, 0.3, -0.1, 0.02}, HI = {0.45, 1, 0.12, 6, 6, 1.2, 1.5, 0.1, 1.5}, STEP = {0.05, 0.1, 0.008, 0.4, 0.3, 0.2, 0.15, 0.02, 0.15}; static final int N = 9;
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
        List<Piece> all = new ArrayList<>(); StringBuilder bad = new StringBuilder(); List<Piece> longer = new ArrayList<>(); for (File f : logs) try { Log g = read(f); all.addAll(cut(g)); double was = LEN; LEN = 1.6; longer.addAll(cut(g)); LEN = was; } catch (Exception e) { bad.append(' ').append(f.getName()).append(": ").append(e.getMessage()).append('.'); }
        int strong = 0; for (Piece p : all) { double m = 0; for (int i = p.i; i < p.i + p.n; i++) m = Math.max(m, Math.max(Math.abs(p.g.l[i]), Math.abs(p.g.r[i]))); if (m > 0.6) strong++; }
        pieces = all.size(); if (all.size() < 30 || strong < 10) return "DRIVE: not enough driving in the log (" + all.size() + " useful pieces, " + strong + " near full stick; it needs 30 and 10). Nothing changed." + bad;
        Phys now = new Phys(); now.setup(); double[] q0 = {P.DRIVE_FRIC, P.DRIVE_EFF, now.drag, now.scrub, now.spin, P.MU_OMNI_SIDE, P.MU_GRIP, P.DRIVE_PULL, P.SLIP_SIDE}; List<Piece> few = new ArrayList<>(some(all, 90)), many = new ArrayList<>(some(all, 350)); few.addAll(some(longer, 50)); many.addAll(some(longer, 250));      // short pieces show the start, long ones the top speed cap = 0.12;
        double[] best = null; double fb = 9; for (double[] s : new double[][]{q0, {0.08, 0.85, 0.003, 0.4, 0.1, 0.5, 0.8, 0.02, 0.4}, {0.2, 0.7, 0.02, 1, 0.5, 0.3, 1, 0, 0.2}}) { double[] q = search(few, s, 200); double e = cost(few, q); if (e < fb) { fb = e; best = q; } }
        for (int k = 0; k < 2; k++) { cap = Math.max(0.008, 1.5 * median(misses(many, best))); best = search(many, best, 170); }      // now the undisturbed pieces decide
        before = median(misses(many, q0)); after = median(misses(many, best));
        if (err(many, best) > err(many, q0) * 1.001) return "DRIVE: the log fits no better than the numbers you have. Nothing changed.";
        Phys f = bare(best); double a = f.time(false), b = f.time(true); if (a > 12 || b > 60) return String.format(Locale.US, "DRIVE: the log gives a robot that hardly moves (4 tiles in %.1f s, 5 turns in %.1f s). Is it a log of a real drive? Nothing changed.", a, b);
        double[] was = {P.DRIVE_T, P.TURN_T, P.DRIVE_FRIC, P.DRIVE_EFF};
        P.DRIVE_FRIC = Math.round(best[0] * 1000) / 1000.0; P.DRIVE_EFF = Math.round(best[1] * 1000) / 1000.0; P.TURN_SCRUB = Math.round(best[3] * 100) / 100.0; P.MU_OMNI_SIDE = Math.round(best[5] * 100) / 100.0; P.MU_GRIP = Math.round(best[6] * 100) / 100.0; P.DRIVE_PULL = Math.round(best[7] * 1000) / 1000.0; P.SLIP_SIDE = Math.round(best[8] * 100) / 100.0; P.DRIVE_T = Math.round(a * 100) / 100.0; P.TURN_T = Math.round(b * 100) / 100.0; now = new Phys(); now.setup();
        return String.format(Locale.US, "OK: DRIVE: 4 tiles %.2f -> %.2f s, 5 turns %.1f -> %.1f s, friction %.2f -> %.2f, torque that arrives %.2f -> %.2f (%s: typical miss after 0.6 s %.1f -> %.1f cm, %d pieces). Top speed %.2f m/s, %.0f deg/s.%s", was[0], P.DRIVE_T, was[1], P.TURN_T, was[2], P.DRIVE_FRIC, was[3], P.DRIVE_EFF, after < 0.012 && all.size() > 80 ? "sure" : after < 0.03 ? "quite sure" : "rough", before * 100, after * 100, all.size(), now.topSpeed, now.topTurn, bad);
    }
}
