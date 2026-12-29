package sim3d;

import java.io.*;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.*;
import java.util.stream.IntStream;

/**
 * Second half of the match-log fit: the turret and the troubles of the sensors.
 * Turret: 0.5 s pieces, the logged motor power and volts drive the sim's turret, the logged pot says where it really went.
 * Troubles: pot spikes, bad Pinpoint poses, a frozen Pinpoint and slow loops are counted, not fitted. They are also the check-up of the real robot.
 */
public class TurretFit {
    static class Log { double[] t, pot, p, v, x, y, h, dl, dr, trim; int n; }
    static final String[] WANT = {"t", "potRaw", "turretP", "volts", "x", "y", "head", "driveL", "driveR", "trim"};
    static double cap; static double[] now() { return new double[]{P.TURRET_GAIN, P.TURRET_TAU * 100, P.TURRET_DELAY * 100, P.TURRET_FRIC * 10}; }      // about the same size each
    static final double[] LO = {0.8, 0.4, 0.5, 0.2}, HI = {4.5, 12, 12, 4}, STEP = {0.4, 0.8, 0.8, 0.4};

    static Log read(File f) throws IOException {
        List<double[]> o = new ArrayList<>(); int[] c = null;
        for (String s : Files.readAllLines(f.toPath(), StandardCharsets.UTF_8)) {
            if (s.startsWith("#")) continue; String[] q = s.split(",");
            if (c == null) { List<String> h = Arrays.asList(q); c = new int[WANT.length]; for (int i = 0; i < c.length; i++) if ((c[i] = h.indexOf(WANT[i])) < 0 && i < 9) throw new IOException("no column " + WANT[i]); continue; }
            try { double[] d = new double[c.length]; for (int i = 0; i < c.length; i++) { d[i] = c[i] < 0 ? Double.NaN : Double.parseDouble(q[c[i]]); if (i < 9 && (Double.isNaN(d[i]) || Double.isInfinite(d[i]))) throw new NumberFormatException(); } if (o.isEmpty() || d[0] > o.get(o.size() - 1)[0]) o.add(d); } catch (RuntimeException ignored) { }
        }
        Log g = new Log(); int n = g.n = o.size(); double[][] a = new double[c == null ? 10 : c.length][n]; for (int i = 0; i < n; i++) for (int k = 0; k < a.length; k++) a[k][i] = o.get(i)[k]; for (int i = 0; i < n; i++) a[0][i] /= 1000;
        g.t = a[0]; g.pot = a[1]; g.p = a[2]; g.v = a[3]; g.x = a[4]; g.y = a[5]; g.h = a[6]; g.dl = a[7]; g.dr = a[8]; g.trim = a[9];
        double k = 0; for (int i = 6; i < n - 3; i++) if (Math.abs(g.pot[i + 3] - g.pot[i - 1]) < 0.3) k += g.p[i - 3] * (g.pot[i + 3] - g.pot[i - 1]);
        if (k < 0) for (int i = 0; i < n; i++) g.p[i] = -g.p[i];      // builds 22 and newer log + = left, the pot goes up to the right
        return g;
    }

    private static boolean same(double[] a) { for (double x : a) if (x != a[0]) return false; return true; }

    // ---- the troubles ----
    static String build(File f) { try (BufferedReader r = new BufferedReader(new FileReader(f))) { java.util.regex.Matcher m = java.util.regex.Pattern.compile("build (\\d+)").matcher(String.valueOf(r.readLine())); return m.find() ? m.group(1) : ""; } catch (IOException e) { return ""; } }
    static class Count { double sec, loop, trim = Double.NaN; int spikes, bad, frozen; double frozenSec; }
    static boolean spike(Log g, int i) { double[] b = {g.pot[i - 3], g.pot[i - 2], g.pot[i + 2], g.pot[i + 3]}; Arrays.sort(b); double m = (b[1] + b[2]) / 2; return b[2] - b[1] < 0.03 && Math.abs(g.pot[i] - m) > 0.05 + (b[2] - b[1]); }
    static boolean wild(Log g, int i) { double dt = Math.max(0.005, g.t[i] - g.t[i - 1]); return Math.hypot(g.x[i] - g.x[i - 1], g.y[i] - g.y[i - 1]) / dt > 4000 || Math.abs(Math.IEEEremainder(g.h[i] - g.h[i - 1], 2 * Math.PI)) / dt > 14; }
    static void count(Log g, Count c) {
        double d = 0; int m = 0, last = -9, lastBad = -9; boolean[] no = DriveFit.stuck(g.t, g.x, g.y, g.h, g.dl, g.dr); double since = g.n > 0 ? g.t[0] : 0; boolean in = false;
        for (int i = 3; i < g.n - 3; i++) {
            double dt = g.t[i] - g.t[i - 1]; if (dt < 0.3) { d += dt; m++; }
            if (spike(g, i)) { if (i - last > 3) c.spikes++; last = i; }
            if (wild(g, i)) { if (i - lastBad > 3) c.bad++; lastBad = i; }
            boolean same = no[i] || g.x[i] == g.x[i - 1] && g.y[i] == g.y[i - 1] && g.h[i] == g.h[i - 1], push = Math.max(Math.abs(g.dl[i]), Math.abs(g.dr[i])) > 0.35;
            if (!same || !push && !in) { since = g.t[i]; in = false; } else if (g.t[i] - since > 0.5) { if (!in) c.frozen++; in = true; c.frozenSec += dt; }
            if (!Double.isNaN(g.trim[i]) && g.trim[i] != 0) c.trim = g.trim[i];
        }
        c.sec += d; c.loop += m;
    }

    // ---- the turret ----
    static class Piece { Log g; int i, n; double v0, w0; }
    static List<Piece> cut(Log g) {
        List<Piece> o = new ArrayList<>();
        for (int i = 8; i < g.n - 5; ) {
            int k = i; boolean ok = g.v[i] > 7; double lo = 9, hi = 0, pw = 0; for (int j = i - 7; j < i; j++) if (g.t[j + 1] - g.t[j] > 0.1) ok = false;
            while (k < g.n - 5 && g.t[k] - g.t[i] < 0.5) { if (g.t[k + 1] - g.t[k] > 0.1 || spike(g, k) || g.pot[k] < 0.05 || g.pot[k] > 3.2) ok = false; lo = Math.min(lo, g.pot[k]); hi = Math.max(hi, g.pot[k]); pw = Math.max(pw, Math.abs(g.p[k])); k++; }
            if (ok && k < g.n - 5 && pw > 0.08 && (hi - lo > 0.03 || pw > 0.3) && lo > Sim.STOP_LO + 0.04 && hi < Sim.STOP_HI - 0.04) { Piece p = new Piece(); p.g = g; p.i = i; p.n = k - i; for (int j = i - 1; j <= i + 1; j++) p.v0 += g.pot[j] / 3; p.w0 = DriveFit.slope(g.t, g.pot, i); o.add(p); }
            double t0 = g.t[i]; while (i < g.n - 5 && g.t[i] - t0 < 0.25) i++;
        }
        return o;
    }
    static double[] misses(List<Piece> ps, double[] q) {
        return IntStream.range(0, ps.size()).parallel().mapToDouble(j -> {
            Piece p = ps.get(j); Log g = p.g; double gain = q[0], tau = q[1] / 100, delay = q[2] / 100, fr = q[3] / 10, st = fr + 0.08, pot = p.v0, w = p.w0, e = 0; int m = 0, c = p.i;
            for (int i = p.i; i < p.i + p.n; i++) {
                double dt = g.t[i + 1] - g.t[i], h = dt / Math.max(1, Math.ceil(dt / 0.002)), k = 1 - Math.exp(-h / tau);
                for (double t = g.t[i]; t < g.t[i + 1] - h / 2; t += h) { while (c < i && g.t[c + 1] <= t - delay) c++; while (c > 0 && g.t[c] > t - delay) c--;
                    double pw = g.p[c], x = Math.abs(pw) < fr ? 0 : pw - Math.copySign(fr, pw); if (Math.abs(w) < 0.01 && Math.abs(pw) < st) { x = 0; w = 0; } w += (x * gain * Sim.shape(pot) * g.v[i] / 12 - w) * k; pot += w * h; }
                double d = pot - g.pot[i + 1]; e += d * d; m++; }
            return Math.sqrt(e / Math.max(1, m)); }).toArray();
    }
    static double cost(List<Piece> ps, double[] q) { double pen = 0, e = 0; double[] c = q.clone(); for (int i = 0; i < 4; i++) { c[i] = Math.max(LO[i], Math.min(HI[i], q[i])); pen += Math.abs(q[i] - c[i]) / STEP[i]; } double[] m = misses(ps, c); for (double d : m) e += d * d / (1 + d * d / (cap * cap)); return Math.sqrt(e / m.length) * (1 + 0.1 * pen); }

    /** Changes P, returns a line for the screen. */
    static String fit(List<File> logs) {
        List<Piece> all = new ArrayList<>(); Count c = new Count(); Set<String> made = new TreeSet<>(); for (File f : logs) try { made.add(build(f)); Log g = read(f); if (g.n < 50 || same(g.pot) && same(g.h)) continue; count(g, c); all.addAll(cut(g)); } catch (IOException ignored) { }
        if (c.sec < 20) return String.format(Locale.US, "TURRET: only %.0f s of usable log, it needs 20. Nothing changed.", c.sec);
        double[] was = {P.TURRET_GAIN * 0.8 * 253, 1000 * (P.TURRET_DELAY + P.TURRET_TAU), P.TURRET_FRIC};
        StringBuilder s = new StringBuilder();
        if (all.size() >= 40) {
            List<Piece> ps = DriveFit.some(all, 250); cap = 0.06; double[] q0 = now(), best = null; double fb = 9; double b0 = DriveFit.median(misses(ps, q0));
            for (double[] st : new double[][]{q0, {2, 3, 5, 1.5}, {3, 1.5, 2.5, 0.8}}) { double[] q = DriveFit.search(z -> cost(ps, z), st, STEP, HI, 110); double e = cost(ps, q); if (e < fb) { fb = e; best = q; } }
            cap = Math.max(0.006, 1.5 * DriveFit.median(misses(ps, best))); best = DriveFit.search(z -> cost(ps, z), best, STEP, HI, 110); for (int i = 0; i < 4; i++) best[i] = Math.max(LO[i], Math.min(HI[i], best[i]));
            double b1 = DriveFit.median(misses(ps, best)); boolean better = b1 < b0;
            if (b1 < b0) { P.TURRET_GAIN = r(best[0], 100); P.TURRET_TAU = r(best[1] / 100, 10000); P.TURRET_DELAY = r(best[2] / 100, 10000); P.TURRET_FRIC = r(best[3] / 10, 1000); P.TURRET_STATIC = r(P.TURRET_FRIC + 0.08, 1000); }
            s.append(String.format(Locale.US, "TURRET: full speed %.0f -> %.0f deg/s, late %.0f -> %.0f ms, friction %.2f -> %.2f (%s: miss after 0.5 s %.1f -> %.1f deg, %d pieces).\n", was[0], P.TURRET_GAIN * 0.8 * 253, was[1], 1000 * (P.TURRET_DELAY + P.TURRET_TAU), was[2], P.TURRET_FRIC, !better ? "the old numbers fit already" : b1 < 0.01 && all.size() > 100 ? "sure" : b1 < 0.03 ? "quite sure" : "rough", b0 * 200, Math.min(b0, b1) * 200, all.size()));
        } else s.append("TURRET: too little motion in the log. Nothing changed.\n");
        P.LOOP_MS = r(1000 * c.sec / Math.max(1, c.loop), 10); P.POT_SPIKE_S = c.spikes == 0 ? 0 : r(c.sec / c.spikes, 10); P.ODO_BAD_S = c.bad == 0 ? 0 : r(c.sec / c.bad, 10); P.ODO_FREEZE_MIN = c.frozen == 0 ? 0 : Math.max(0.5, r(c.sec / 60 / c.frozen, 10)); if (!Double.isNaN(c.trim)) P.TURRET_SLIP = r(c.trim, 10);
        s.append(String.format(Locale.US, "YOUR ROBOT%s in %.0f s of log: %d pot spikes, %d bad Pinpoint poses, loop %.0f ms%s%s.", made.contains("") ? "" : " (TeleopLite build " + String.join(", ", made) + ")", c.sec, c.spikes, c.bad, P.LOOP_MS, Double.isNaN(c.trim) ? "" : String.format(Locale.US, ", pot gear %.0f deg off", c.trim),
                c.frozen > 0 ? String.format(Locale.US, ", THE PINPOINT FROZE %d times (%.0f s): then the turret can not aim while driving. Check its cable", c.frozen, c.frozenSec) : ", the Pinpoint never froze"));
        return s.toString();
    }
    static double r(double v, double k) { return Math.round(v * k) / k; }
    static final String[] KEYS = {"TURRET_GAIN", "TURRET_TAU", "TURRET_DELAY", "TURRET_FRIC", "TURRET_STATIC", "LOOP_MS", "POT_SPIKE_S", "ODO_BAD_S", "ODO_FREEZE_MIN", "TURRET_SLIP"};
}
