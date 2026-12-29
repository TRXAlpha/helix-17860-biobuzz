package sim3d;

import java.io.*;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.*;

/**
 * Third part of the match-log fit: flywheel, feeder and battery. Only a TeleopLite log is needed (columns by name, builds 18 and newer).
 *
 * WHEEL    The logged power x volts drives a wheel model (ticks/s per volt, friction, time constant). The model speed goes through the same 50 ms window as the
 *          speed of the REV hub. Pieces without a ball (start, waiting, coming back after a shot) decide the 3 numbers.
 * BALLS    While stagiu runs, the model alone stays too fast after every ball. Each place where one sudden loss of speed explains the log much better = a ball:
 *          its time and its size. The size gives the inertia of the wheel (FLY_J), the time between two balls gives FEED_S.
 * BATTERY  volts at rest and resistance: the logged volts against the amps that the motors must have taken (their powers, and how fast they turned).
 * Every number is changed only if the log has enough of it. The line on the screen says old value -> new value and how sure.
 */
public class FlyFit {
    static class Log { double[] t, w, p, v, st, dl, dr, x, y, h, tu, in; int n; boolean[] no; }
    static final String[] WANT = {"t", "flyVelD", "flyVelS", "flyP", "volts", "stagiuP", "driveL", "driveR", "x", "y", "head", "turretP", "intakeP"}, HUB = {"head2", "onHub"};
    static final String[] KEYS = {"FLY_VPV", "FLY_FRIC_V", "FLY_TAU", "FLY_J", "FEED_S", "VOC", "RBAT"};
    static final double H = 0.002, WINDOW = 0.05, LATE = 0.004;     // s: model step; the hub counts ticks over 50 ms and has a new number every 10 ms = 5 ms old on average

    static Log read(File f) throws IOException {
        List<double[]> o = new ArrayList<>(), o2 = new ArrayList<>(); int[] c = null, c2 = {-1, -1};
        for (String s : Files.readAllLines(f.toPath(), StandardCharsets.UTF_8)) {
            if (s.startsWith("#")) continue; String[] q = s.split(",");
            if (c == null) { List<String> h = Arrays.asList(q); c = new int[WANT.length]; for (int i = 0; i < c.length; i++) if ((c[i] = h.indexOf(WANT[i])) < 0) throw new IOException("no column " + WANT[i]); for (int i = 0; i < 2; i++) c2[i] = h.indexOf(HUB[i]); continue; }
            try { double[] d = new double[c.length]; for (int i = 0; i < c.length; i++) { d[i] = Double.parseDouble(q[c[i]]); if (Double.isNaN(d[i]) || Double.isInfinite(d[i])) throw new RuntimeException(); } if (o.isEmpty() || d[0] > o.get(o.size() - 1)[0]) { o.add(d); if (c2[0] >= 0 && c2[1] >= 0) o2.add(new double[]{Double.parseDouble(q[c2[0]]), Double.parseDouble(q[c2[1]])}); } } catch (RuntimeException ignored) { }   // half-written line
        }
        Log g = new Log(); int n = g.n = o.size(); double[][] a = new double[WANT.length][n]; for (int i = 0; i < n; i++) for (int k = 0; k < a.length; k++) a[k][i] = o.get(i)[k];
        g.t = a[0]; g.p = a[3]; g.v = a[4]; g.st = a[5]; g.dl = a[6]; g.dr = a[7]; g.x = a[8]; g.y = a[9]; g.h = a[10]; g.tu = a[11]; g.in = a[12]; g.w = new double[n];
        for (int i = 0; i < n; i++) { g.t[i] /= 1000; g.x[i] /= 1000; g.y[i] /= 1000; boolean one = Math.abs(a[1][i]) < 30 && Math.abs(a[2][i]) > 200, two = Math.abs(a[2][i]) < 30 && Math.abs(a[1][i]) > 200; g.w[i] = Math.abs(one ? a[2][i] : two ? a[1][i] : (a[1][i] + a[2][i]) / 2); }
        g.no = DriveFit.stuck(g.t, g.x, g.y, g.h, g.dl, g.dr); boolean hub = o2.size() == n; double[] h2 = new double[n], on = new double[n]; for (int i = 0; i < n && hub; i++) { h2[i] = o2.get(i)[0]; on[i] = o2.get(i)[1]; } DriveFit.mend(g.x, g.y, g.h, hub ? h2 : null, on);      // one encoder unplugged: use the other
        return g;
    }

    // ---- the wheel ----
    /** One piece of the log: rows i to i + n. */
    static class Piece { Log g; int i, n; double w0, lo, hi; }
    /** Speed as the hub would report it at every row of the piece, starting from w0. balls: {time, part of the speed lost} or null. */
    static double[] model(Log g, int i0, int n, double w0, double[] q, List<double[]> balls) {
        double w = w0, vpv = q[0], fr = q[1], tau = q[2], pos = 0, t = g.t[i0]; double[] out = new double[n + 1]; int win = (int) Math.round(WINDOW / H), late = (int) Math.round(LATE / H), cap = win + late + 1; double[] ring = new double[cap]; for (int k = 0; k < cap; k++) ring[k] = -(cap - 1 - k) * H * w0; int r = cap - 1, b = 0; out[0] = w0;
        for (int k = 0; k < n; k++) { double p = g.p[i0 + k], v = p * g.v[i0 + k], end = g.t[i0 + k + 1];
            while (t < end - H / 2) {
                if (p == 0) w -= Math.signum(w) * Math.min(w, fr * vpv / tau * H); else w += ((v - fr) * vpv - w) * H / tau; if (w < 0) w = 0;
                if (balls != null) while (b < balls.size() && t >= balls.get(b)[0]) { w *= 1 - balls.get(b)[1]; b++; }
                pos += w * H; r = (r + 1) % cap; ring[r] = pos; t += H; }
            out[k + 1] = (ring[(r - late + cap) % cap] - ring[(r + 1) % cap]) / (win * H); }
        return out; }
    static double start(Log g, int i) { double s = 0; for (int k = i; k < i + 4; k++) s += g.w[k] / 4; return s; }
    /** Pieces of 0.4 to 1.2 s without a ball: stagiu is off, and was off long enough before. */
    static List<Piece> cut(Log g) {
        List<Piece> o = new ArrayList<>(); double fed = -9;
        for (int i = 4; i < g.n - 5; ) {
            if (Math.abs(g.st[i]) > 0.05) fed = g.t[i]; if (g.t[i] - fed < 0.35 || g.v[i] < 7) { i++; continue; }
            int k = i; double lo = 1e9, hi = 0; boolean ok = true; while (k < g.n - 5 && g.t[k] - g.t[i] < 1.2 && Math.abs(g.st[k]) < 0.05 && g.p[k] >= 0) { if (g.t[k + 1] - g.t[k] > 0.1 || Math.abs(g.w[k + 1] - g.w[k]) > 300) { ok = false; break; } lo = Math.min(lo, g.w[k]); hi = Math.max(hi, g.w[k]); k++; }
            if (ok && g.t[k] - g.t[i] > 0.4 && hi > 200) { Piece p = new Piece(); p.g = g; p.i = i; p.n = k - i; p.lo = lo; p.hi = hi; p.w0 = start(g, i); o.add(p); }
            i = Math.max(k, i + 1); }
        return o; }
    static double miss(Piece p, double[] q) {                       // typical miss, ticks/s. The start speed is only known to a step of 20: try a few
        double best = 1e18; for (double d : p.hi - p.lo > 150 ? new double[]{0} : new double[]{-8, 0, 8}) { double[] m = model(p.g, p.i, p.n, Math.max(0, p.w0 + d), q, null); double e = 0; for (int k = 1; k <= p.n; k++) e += Math.pow(m[k] - p.g.w[p.i + k], 2); best = Math.min(best, e / p.n); } return Math.sqrt(best); }
    static final double[] LO = {60, 0, 0.1}, TOP = {400, 2.5, 2.5}, STEP = {15, 0.2, 0.12};
    /** Friction and ticks/s per volt can hardly be told apart: one start and one speed. So the friction stays near the old number (0.15 V away costs 30 %), unless the log
     *  has a wheel that runs out without power (Square): that shows the friction alone. */
    static double fric0; static boolean coast;
    static double cost(List<Piece> ps, double[] q, double cap) {
        double pen = (coast ? 0.02 : 3) * Math.pow((q[1] - fric0) / 0.15, 2), e = 0, all = 0; double[] c = q.clone(); for (int i = 0; i < 3; i++) { c[i] = Math.max(LO[i], Math.min(TOP[i], q[i])); pen += Math.abs(q[i] - c[i]) / STEP[i]; }
        for (Piece p : ps) { double d = miss(p, c), w = p.n * (p.hi - p.lo > 300 ? 3 : 1); e += w * d * d / (1 + d * d / (cap * cap)); all += w; } return Math.sqrt(e / all) * (1 + 0.1 * pen); }

    // ---- the balls ----
    /** Finds the balls in rows a to b (stagiu runs): the times and losses that explain the log. */
    static List<double[]> balls(Log g, int a, int b, double[] q) {
        List<double[]> got = new ArrayList<>(); int n = b - a; double w0 = start(g, a), e = sse(g, a, n, w0, q, got);
        for (int round = 0; round < 5; round++) {
            double be = e; List<double[]> best = null;
            for (double t = g.t[a]; t < g.t[b] - 0.09; t += 0.02) { boolean near = false; for (double[] x : got) near |= Math.abs(x[0] - t) < 0.10; if (near) continue; for (double d : new double[]{0.04, 0.08, 0.13}) { List<double[]> tr = with(got, t, d); double x = sse(g, a, n, w0, q, tr); if (x < be) { be = x; best = tr; } } }
            if (best == null) break;
            for (double s = 1; s > 0.2; s /= 2) for (int again = 0; again < 2; again++) for (int k = 0; k < best.size(); k++) for (double[] m : new double[][]{{0.012, 0}, {-0.012, 0}, {0, 0.012}, {0, -0.012}}) { List<double[]> tr = new ArrayList<>(); for (int j = 0; j < best.size(); j++) tr.add(j == k ? new double[]{best.get(j)[0] + s * m[0], Math.max(0.005, best.get(j)[1] + s * m[1])} : best.get(j)); double x = sse(g, a, n, w0, q, tr); if (x < be) { be = x; best = tr; } }
            if (e - be < Math.max(0.12 * e, 25 * 12 * 12)) break;      // the new ball must explain a lot more than noise (12 ticks/s) in half a second
            e = be; got = best; }
        got.removeIf(x -> x[1] < 0.02); return got; }
    private static List<double[]> with(List<double[]> l, double t, double d) { List<double[]> o = new ArrayList<>(l); o.add(new double[]{t, d}); o.sort((x, y) -> Double.compare(x[0], y[0])); return o; }
    private static double sse(Log g, int a, int n, double w0, double[] q, List<double[]> b) { double[] m = model(g, a, n, w0, q, b); double e = 0; for (int k = 1; k <= n; k++) e += Math.pow(m[k] - g.w[a + k], 2); return e; }

    // ---- the battery ----
    /** Straight line volts = V0 - R x amps - k x ampere-seconds. {V0, R, spread of R, typical miss, spread of the amps}. */
    static double[] battery(List<Log> logs, double[] q) {
        double[][] A = new double[3][4]; double yy = 0; int n = 0; double sa = 0, saa = 0; Phys ph = new Phys(); ph.setup(); double r = P.WHEEL_D / 2;
        for (Log g : logs) { boolean[] no = g.no; double used = 0, fly = 0; if (logs.size() > 1 && g != longest(logs)) continue;      // one battery = one log: the longest
            for (int i = 6; i < g.n - 4; i++) { double dt = g.t[i + 1] - g.t[i]; if (dt > 0.1) continue;
                double w = Math.IEEEremainder(g.h[i + 3] - g.h[i - 3], 2 * Math.PI) / (g.t[i + 3] - g.t[i - 3]), c = Math.cos(g.h[i]), s = Math.sin(g.h[i]), f = ((g.x[i + 3] - g.x[i - 3]) * c + (g.y[i + 3] - g.y[i - 3]) * s) / (g.t[i + 3] - g.t[i - 3]);
                double amps = 1.2 + 4 * Math.abs(g.tu[i - 1]) + 1.5 * Math.abs(g.in[i - 1]), dir = -(g.dl[i] + g.dr[i]); double v = g.v[i], fv = Math.max(0, g.p[i - 1] * v - g.w[i] / q[0]); amps += 2 * fv / P.FLY_OHM * g.p[i - 1];
                double L = -g.dl[i - 1], R = -g.dr[i - 1]; amps += Math.max(0, (L * v - ph.ke * (f - w * P.TRACK / 2) / r) / ph.ohm * L) + Math.max(0, (R * v - ph.ke * (f + w * P.TRACK / 2) / r) / ph.ohm * R); used += amps * dt;
                boolean steady = Math.abs(g.dl[i] - g.dl[i - 2]) + Math.abs(g.dr[i] - g.dr[i - 2]) + Math.abs(g.p[i] - g.p[i - 2]) < 0.1 && Math.abs(f) < 4 && Math.abs(w) < 14; if (!steady || no[i] || v < 7 || Math.abs(g.st[i]) > 0.05 || amps > 80 || f * dir < -0.5) continue;
                double[] z = {1, -amps, -used / 10800}; for (int a = 0; a < 3; a++) { for (int b = 0; b < 3; b++) A[a][b] += z[a] * z[b]; A[a][3] += z[a] * v; } yy += v * v; n++; sa += amps; saa += amps * amps; } }
        if (n < 300) return null; A[2][2] += 0.02 * n; A[2][3] += 0.02 * n * 0.5;      // a 3 Ah pack loses about 0.5 V while it is used up: start from that
        double[][] B = new double[3][]; for (int i = 0; i < 3; i++) B[i] = A[i].clone();
        for (int i = 0; i < 3; i++) { int m = i; for (int k = i + 1; k < 3; k++) if (Math.abs(B[k][i]) > Math.abs(B[m][i])) m = k; double[] t = B[i]; B[i] = B[m]; B[m] = t; if (Math.abs(B[i][i]) < 1e-9) return null; for (int k = 0; k < 3; k++) if (k != i) { double f = B[k][i] / B[i][i]; for (int j = i; j < 4; j++) B[k][j] -= f * B[i][j]; } }
        double[] x = {B[0][3] / B[0][0], B[1][3] / B[1][1], B[2][3] / B[2][2]}; double sse = yy; for (int a = 0; a < 3; a++) { sse -= 2 * x[a] * A[a][3]; for (int b = 0; b < 3; b++) sse += x[a] * x[b] * A[a][b]; } double miss = Math.sqrt(Math.max(1e-6, sse / n)), sd = Math.sqrt(Math.max(0, saa / n - sa / n * sa / n));
        return new double[]{x[0], x[1], 0.03 * Math.abs(x[1]) + miss / Math.max(0.1, sd) / Math.sqrt(n / 20.0), miss, sd}; }      // neighbours in the log are not independent: 1 of 20 counts
    private static Log longest(List<Log> l) { Log b = l.get(0); for (Log g : l) if (g.n > b.n) b = g; return b; }

    private static double mean(double[] v, int a, int b) { double s = 0; for (int i = a; i < b; i++) s += v[i]; return s / Math.max(1, b - a); }      // FEED_S is for 12 V
    static double r(double v, double k) { return Math.round(v * k) / k; }
    static String sure(double part) { return part < 0.03 ? "sure" : part < 0.08 ? "quite sure" : "rough"; }
    static double spread(List<Double> l, double mid) { double[] a = new double[l.size()]; for (int i = 0; i < a.length; i++) a[i] = Math.abs(l.get(i) - mid); return Math.max(0.02 * mid, 1.48 * DriveFit.median(a) / Math.sqrt(a.length)); }      // never better than 2 %: the model is not perfect
    static double mid(List<Double> l) { double[] a = new double[l.size()]; for (int i = 0; i < a.length; i++) a[i] = l.get(i); return DriveFit.median(a); }

    /** Changes P. Returns the lines for the screen. */
    static String fit(List<File> files) {
        List<Log> logs = new ArrayList<>(); String bad = ""; List<Piece> all = new ArrayList<>();
        for (File f : files) try { Log g = read(f); if (g.n < 100) { bad += " " + f.getName() + ": too short."; continue; } logs.add(g); all.addAll(cut(g)); } catch (Exception e) { bad += " " + f.getName() + ": " + e.getMessage() + "."; }
        if (logs.isEmpty()) return "FLYWHEEL: no usable log. Nothing changed." + bad;
        double sec = 0; for (Piece p : all) sec += p.g.t[p.i + p.n] - p.g.t[p.i]; int up = 0; for (Piece p : all) if (p.hi - p.lo > 300) up++;
        if (sec < 4 || all.size() < 4) return String.format(Locale.US, "FLYWHEEL: only %.0f s without a ball in the log, it needs 4. Nothing changed%s%s", sec, bad, batteryLine(logs, new double[]{P.FLY_VPV, P.FLY_FRIC_V, P.FLY_TAU}));
        fric0 = RobotCalib.volts(P.FLY_FRIC_V); coast = false; for (Piece p : all) { int off = 0; for (int i = p.i; i < p.i + p.n; i++) if (p.g.p[i] == 0) off++; coast |= off > 0.9 * p.n && p.hi - p.lo > 60; }
        double[] q0 = {P.FLY_VPV, P.FLY_FRIC_V, P.FLY_TAU}, best = null; double fb = 1e18; List<Piece> few = new ArrayList<>(), rest = new ArrayList<>(); for (Piece p : all) (p.hi - p.lo > 300 || p.g.p[p.i + p.n / 2] == 0 ? few : rest).add(p); few = new ArrayList<>(DriveFit.some(few, 25)); few.addAll(DriveFit.some(rest, 40)); final List<Piece> ps = few;
        boolean spin = up > 0;                                      // without a start from a low speed the friction and the time constant can not be seen
        for (double[] s : new double[][]{q0, {200, 0.6, 0.4}, {160, 0.3, 0.9}}) { double[] s1 = spin ? s : new double[]{s[0]}; double[] q = DriveFit.search(z -> cost(ps, spin ? z : new double[]{z[0], q0[1], q0[2]}, 40), s1, STEP, TOP, 70); if (!spin) q = new double[]{q[0], q0[1], q0[2]}; double e = cost(ps, q, 40); if (e < fb) { fb = e; best = q; } }
        if (spin) { final double c2 = Math.max(8, 2 * fb); best = DriveFit.search(z -> cost(ps, z, c2), best, new double[]{4, 0.08, 0.04}, TOP, 60); }
        for (int i = 0; i < 3; i++) best[i] = Math.max(LO[i], Math.min(TOP[i], best[i]));
        List<Double> m0 = new ArrayList<>(), m1 = new ArrayList<>(); for (Piece p : ps) { m0.add(miss(p, q0)); m1.add(miss(p, best)); } double b0 = mid(m0), b1 = mid(m1);
        StringBuilder s = new StringBuilder();
        if (b1 > 40) return String.format(Locale.US, "FLYWHEEL: the logged speed does not follow the logged power (miss %.0f ticks/s). Slipping, or one motor off? Nothing changed.%s", b1, bad);
        if (cost(ps, best, 40) <= cost(ps, q0, 40) * 1.001) {
            s.append(String.format(Locale.US, "FLYWHEEL: ticks/s per volt %.0f -> %.0f, friction %.2f -> %.2f V%s, spin-up time %.2f -> %.2f s (%s: miss %.0f -> %.0f ticks/s, %d pieces, %d starts)%s", P.FLY_VPV, best[0], P.FLY_FRIC_V, best[1], coast ? "" : " (not seen: press Square for 3 s in a log)", P.FLY_TAU, best[2], !spin ? "only the first one, no start in the log" : b1 < 12 && up > 1 ? "sure" : "quite sure", b0, b1, all.size(), up, spin ? "" : ". The other two are the old ones"));
            P.FLY_VPV = r(best[0], 10); P.FLY_FRIC_V = r(best[1], 100); P.FLY_TAU = r(best[2], 1000);
        } else s.append("FLYWHEEL: the numbers you have fit the log already");

        // ---- balls ----
        List<Double> dip = new ArrayList<>(), gap = new ArrayList<>(); double[] q = {P.FLY_VPV, P.FLY_FRIC_V, P.FLY_TAU}; int runs = 0;
        for (Log g : logs) for (int i = 4; i < g.n - 5; i++) {
            if (g.st[i] < 0.5 || g.st[i - 1] >= 0.5 || g.w[i] < 500 || runs > 80) continue;
            int a = Math.max(4, i - 5), b = i; while (b < g.n - 5 && g.t[b] - g.t[a] < 3 && g.w[b] > 400 && g.p[b] > 0 && g.t[b + 1] - g.t[b] < 0.1 && (g.st[b] >= 0.5 || g.t[b] - lastOn(g, b) < 0.25)) b++; if (g.t[b] - g.t[a] < 0.35) continue; runs++;
            List<double[]> got = balls(g, a, b, q); for (int k = 0; k < got.size(); k++) { dip.add(got.get(k)[1]); if (k > 0 && on(g, got.get(k - 1)[0], got.get(k)[0])) gap.add((got.get(k)[0] - got.get(k - 1)[0]) * mean(g.v, a, b) / 12); } i = b; }
        if (dip.size() < 4) s.append(String.format(Locale.US, ".\nBALLS: only %d found in the log, it needs 4. Nothing changed", dip.size()));
        else {
            double d = mid(dip), sd = spread(dip, d), kw = Sim.wheelK * Sim.TICK, old = P.FLY_J, j = Sim.ballM(P.POLLEN_KG) * kw * kw / d; for (int k = 0; k < 20; k++) { P.FLY_J = j; Sim.solveWheel(); double have = lost(); j = Math.max(2e-5, Math.min(5e-3, j * have / d)); } P.FLY_J = r(j, 1e7); Sim.solveWheel(); double now = lost(); P.FLY_J = old; Sim.solveWheel(); double was = lost(); P.FLY_J = r(j, 1e7); Sim.solveWheel();
            s.append(String.format(Locale.US, ".\nBALLS: one POLLEN takes %.1f -> %.1f %% of the speed (%s: %d balls, +-%.1f %%), wheel inertia %.2f -> %.2f e-4 kg m2", 100 * was, 100 * now, dip.size() < 8 ? "rough" : sure(sd / d), dip.size(), 100 * sd, old * 1e4, P.FLY_J * 1e4));
            gap.removeIf(x -> x > 1.2 || x < 0.08); if (gap.size() < 3) s.append(". Time per ball: too few balls one after the other"); else { double g = mid(gap); s.append(String.format(Locale.US, ", time per ball %.2f -> %.2f s (%s: %d pairs)", P.FEED_S, g, gap.size() < 6 ? "rough" : sure(spread(gap, g) / g), gap.size())); P.FEED_S = r(g, 100); }
        }
        return s + batteryLine(logs, q) + bad; }
    /** Part of the speed that a POLLEN takes from the wheel in the sim, as this fit measures it: without the help of the motors. */
    static double lost() { return 1 - Sim.after(P.SHOT_TPS, Sim.wheelK, false) / P.SHOT_TPS; }
    private static double lastOn(Log g, int b) { for (int k = b; k >= 0; k--) if (g.st[k] >= 0.5) return g.t[k]; return -9; }
    private static boolean on(Log g, double a, double b) { for (int i = 0; i < g.n; i++) if (g.t[i] > a && g.t[i] < b && g.st[i] < 0.5) return false; return true; }
    private static String batteryLine(List<Log> logs, double[] q) {
        double[] b = battery(logs, q); if (b == null || b[4] < 3) return ".\nBATTERY: the amps change too little in this log. Nothing changed";
        if (b[1] < 0.01 || b[1] > 0.4 || b[0] < 10 || b[0] > 14.5 || b[2] > 0.5 * b[1]) return String.format(Locale.US, ".\nBATTERY: the log gives no clear answer (%.2f V, %.3f ohm). Nothing changed", b[0], b[1]);
        String s = String.format(Locale.US, ".\nBATTERY: at rest %.2f -> %.2f V, resistance %.3f -> %.3f ohm (%s, +-%.3f)%s", P.VOC, b[0], P.RBAT, b[1], sure(b[2] / b[1] / 2), b[2], b[1] > 0.12 ? ". HIGH: old battery or a loose plug" : ""); P.VOC = r(b[0], 100); P.RBAT = r(b[1], 1000); return s; }
}
