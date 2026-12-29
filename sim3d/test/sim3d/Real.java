package sim3d;

import java.io.File;
import java.util.*;

/** Is the sim like the REAL robot? ./check.sh real TRAIN TEST: learns from the logs in TRAIN, then drives the logs in TEST (never seen) again with their motor powers and volts
 *  and says how far the sim robot ends from the real one. Without TRAIN: ./check.sh real - TEST = the numbers in robot.properties. */
public class Real {
    static List<File> logs(String d) { File[] f = new File(d).listFiles((x, n) -> n.endsWith(".csv")); Arrays.sort(f); List<File> o = new ArrayList<>(); for (File q : f) if (DriveFit.isLog(q)) o.add(q); return o; }
    static double at(double[] a, double p) { double[] b = a.clone(); Arrays.sort(b); return b.length == 0 ? Double.NaN : b[(int) Math.min(b.length - 1, p * b.length)]; }
    static void score(String name, List<File> fs) throws Exception {
        System.out.println("---- " + name);
        for (double len : new double[]{0.6, 2}) { DriveFit.LEN = len; List<DriveFit.Piece> all = new ArrayList<>(); StringBuilder per = new StringBuilder();
            Phys n = new Phys(); n.setup(); double[] q = {P.DRIVE_FRIC, P.DRIVE_EFF, n.drag, n.scrub, n.spin, P.MU_OMNI_SIDE, P.MU_GRIP, P.DRIVE_PULL, P.SLIP_SIDE};
            for (File f : fs) { List<DriveFit.Piece> p = DriveFit.cut(DriveFit.read(f)); if (p.size() < 5) continue; double[] m = DriveFit.misses(p, q); per.append(String.format(Locale.US, "  %s %.1f cm (%d)", f.getName().replaceAll(".*1229_|.csv", ""), 100 * at(m, .5), p.size())); all.addAll(p); }
            double[] m = DriveFit.misses(all, q), e = ends(all, q); double way = 0; for (DriveFit.Piece p : all) for (int i = p.i; i < p.i + p.n; i++) way += Math.hypot(p.g.x[i + 1] - p.g.x[i], p.g.y[i + 1] - p.g.y[i]) / all.size();
            System.out.printf(Locale.US, "DRIVE  %.1f s blind: typical miss %.1f cm, 90 %% under %.1f cm (drives %.0f cm in that time), %d pieces | end: %.1f cm, %.1f deg | sim/real way %.2f, turn %.2f%n   %s%n", len, 100 * at(m, .5), 100 * at(m, .9), 100 * way, all.size(), 100 * e[0], e[1], e[2], e[3], per); }
        habits(); DriveFit.LEN = 0.6; List<TurretFit.Piece> t = new ArrayList<>(); for (File f : fs) if (f.getName().startsWith("lite")) t.addAll(TurretFit.cut(TurretFit.read(f)));
        double[] m = TurretFit.misses(t, TurretFit.now()); System.out.printf(Locale.US, "TURRET 0.5 s blind: typical miss %.1f deg, 90 %% under %.1f deg, %d pieces%n", at(m, .5) * 200, at(m, .9) * 200, t.size());
        double[] q = {P.FLY_VPV, P.FLY_FRIC_V, P.FLY_TAU}; List<FlyFit.Piece> w = new ArrayList<>(); for (File f : fs) if (f.getName().startsWith("lite")) try { w.addAll(FlyFit.cut(FlyFit.read(f))); } catch (Exception e) { System.out.println(e); }
        List<Double> up = new ArrayList<>(), st = new ArrayList<>(); for (FlyFit.Piece p : w) (p.hi - p.lo > 300 ? up : st).add(FlyFit.miss(p, q)); System.out.printf(Locale.US, "WHEEL  typical miss %.0f ticks/s at speed (%d pieces), %.0f in a start (%d)%n", st.isEmpty() ? 0 : FlyFit.mid(st), st.size(), up.isEmpty() ? 0 : FlyFit.mid(up), up.size());
    }
    /** Where the robot turns around (mm ahead of the drive wheels) and how it curves with straight sticks (deg to the left per m), at a power. */
    static void habits() {
        double[] vs = {9.7, 10.6, 11, 11.1}, real = {0.62, 1.01, 1.22, 1.33}; for (int k = 0; k < 2; k++) { Phys f = new Phys(); f.setup(); f.noWalls = true; f.rest(); f.pwrL = k == 0 ? 1 : -1; f.pwrR = 1; System.out.print(k == 0 ? "START  full stick from a stop, m/s after 0.3 0.6 0.9 1.2 s:" : "       turn on the spot, deg/s after 0.2 0.4 0.6 0.9 s:"); double[] T = k == 0 ? new double[]{.3, .6, .9, 1.2} : new double[]{.2, .4, .6, .9};
            for (int i = 1, j = 0; j < 4; i++) { f.vbat = vs[j]; f.alone(); if (i * Phys.DT >= T[j] - 1e-9) { System.out.printf(Locale.US, k == 0 ? "  %.2f" : "  %.0f", k == 0 ? Math.hypot(f.rvx, f.rvy) : Math.toDegrees(f.rw)); j++; } } System.out.println(k == 0 ? "   real: 0.62  1.01  1.22  1.33" : "   real: 75-80  105  115  ~110-140 (it varies a lot)"); }
        for (double u : new double[]{0.45, 1}) { Phys f = new Phys(); f.setup(); f.noWalls = true; double[] o = new double[4]; for (int k = 0; k < 4; k++) { f.rest(); f.vbat = 11; f.pwrL = k == 0 ? -u : k == 1 ? u : k == 2 ? u : -u; f.pwrR = k == 0 ? u : k == 1 ? -u : k == 2 ? u : -u; for (int i = 0; i < 700; i++) f.alone();
                double vl = 0, vf = 0, w = 0; for (int i = 0; i < 700; i++) { double x = f.rx, y = f.ry, h = f.rh; f.alone(); double c = Math.cos(h), s = Math.sin(h); vf += (f.rx - x) * c + (f.ry - y) * s; vl += (f.ry - y) * c - (f.rx - x) * s; w += Math.IEEEremainder(f.rh - h, 2 * Math.PI); }
                o[k] = k < 2 ? -1000 * vl / w : Math.toDegrees(w / vf); if (k == 1) System.out.printf(Locale.US, "HABIT  power %.2f: turns around a point %.0f / %.0f mm ahead of the wheels (left / right), %.0f deg/s", u, o[0], o[1], Math.toDegrees(Math.abs(w)) / 0.7); if (k == 3) System.out.printf(Locale.US, "; straight sticks curve %.1f deg/m forward, %.1f back, %.2f m/s%n", o[2], o[3], Math.abs(vf) / 0.7); } } }
    // ---- clean runs from a stop, and the habits, as measured in the logs of 29 Dec: {start 4 speeds, turn 4 speeds, turning point at 0.45 and 1, curve forward and back} ----
    static final double[] WANT = {0.62, 1.01, 1.22, 1.33, 78, 112, 134, 150, 40, 85, 3.2, 1.5, 43}, TOL = {0.03, 0.03, 0.04, 0.05, 12, 14, 15, 15, 20, 20, 0.8, 0.8, 5};
    static double[] shows(double[] q) {
        double[] vs = {9.7, 10.6, 11, 11.1}, T1 = {.3, .6, .9, 1.2}, T2 = {.2, .4, .6, .9}, o = new double[13]; for (int k = 0; k < 2; k++) { Phys f = DriveFit.bare(q); f.rest(); f.pwrL = k == 0 ? 1 : -1; f.pwrR = 1; double[] T = k == 0 ? T1 : T2; for (int i = 1, j = 0; j < 4; i++) { f.vbat = vs[j]; f.alone(); if (i * Phys.DT >= T[j] - 1e-9) { o[4 * k + j] = k == 0 ? Math.hypot(f.rvx, f.rvy) : Math.toDegrees(f.rw); j++; } } }
        for (int k = 0; k < 4; k++) { Phys f = DriveFit.bare(q); f.rest(); f.vbat = k == 0 ? 11.6 : 11; double u = k == 0 ? 0.45 : k == 3 ? -1 : 1; f.pwrR = u; f.pwrL = k < 2 ? -u : u; double vl = 0, vf = 0, w = 0; for (int i = 0; i < 1200; i++) { double x = f.rx, y = f.ry, h = f.rh; f.alone(); if (i < 500) continue; double c = Math.cos(h), s = Math.sin(h); vf += (f.rx - x) * c + (f.ry - y) * s; vl += (f.ry - y) * c - (f.rx - x) * s; w += Math.IEEEremainder(f.rh - h, 2 * Math.PI); }
            o[8 + k] = k < 2 ? -1000 * vl / (Math.abs(w) < 0.02 ? 0.02 : w) : Math.toDegrees(w / vf); if (k == 0) o[12] = Math.toDegrees(Math.abs(w)) / 0.7; }
        return o; }
    static double far(double[] q) { double[] o = shows(q); double e = 0; for (int i = 0; i < 13; i++) e += Math.pow(Math.max(-4, Math.min(4, (o[i] - WANT[i]) / TOL[i])), 2) / 12; return Math.sqrt(e); }
    /** Search that likes both: the short blind pieces and the clean runs. */
    static void tune(List<File> fs) throws Exception {
        List<DriveFit.Piece> a = new ArrayList<>(); DriveFit.LEN = 0.6; for (File f : fs) a.addAll(DriveFit.cut(DriveFit.read(f))); final List<DriveFit.Piece> ps = DriveFit.some(a, 200); Phys n = new Phys(); n.setup();
        DriveFit.cap = 0.05; double[] q0 = {P.DRIVE_FRIC, P.DRIVE_EFF, n.drag, n.scrub, n.spin, P.MU_OMNI_SIDE, P.MU_GRIP, P.DRIVE_PULL, P.SLIP_SIDE}, best = null; final double e0 = DriveFit.err(ps, q0); double fb = 1e9;
        java.util.function.ToDoubleFunction<double[]> cost = z -> DriveFit.cost(ps, z) / e0 * 3 + far(clip(z)) * 0.8 + 3 * Math.abs(ends(ps, clip(z))[3] - 1.03);
        for (double[] s : new double[][]{q0, {0.06, 0.6, 0.005, 0.1, 0.1, 0.5, 0.6, 0.05, 0.4}, {0.05, 0.55, 0.003, 0.05, 0.3, 0.7, 0.8, 0.03, 0.8}, {0.08, 0.6, 0.002, 0.3, 0.05, 0.4, 0.5, 0.08, 0.15}}) { double[] z = s; for (int k = 0; k < 2; k++) z = DriveFit.search(cost, z, DriveFit.STEP, DriveFit.HI, 230); z = clip(z); double e = cost.applyAsDouble(z); System.out.printf(Locale.US, "  cost %.3f pieces %.3f habits %.2f %s%n", e, DriveFit.err(ps, z) / e0, far(z), Arrays.toString(z)); if (e < fb) { fb = e; best = z; } }
        double[] o = shows(best); for (int i = 0; i < 13; i++) System.out.printf(Locale.US, "%s%.2f (%.2f)", i % 4 == 0 ? "\n  " : "  ", o[i], WANT[i]); Phys f = DriveFit.bare(best); System.out.printf(Locale.US, "%nDRIVE_FRIC=%.3f DRIVE_EFF=%.3f TURN_SCRUB=%.2f MU_OMNI_SIDE=%.2f MU_GRIP=%.2f DRIVE_PULL=%.3f SLIP_SIDE=%.2f DRIVE_T=%.2f TURN_T=%.2f%n", best[0], best[1], best[3], best[5], best[6], best[7], best[8], f.time(false), f.time(true)); }
    static double[] clip(double[] z) { double[] c = z.clone(); for (int i = 0; i < c.length; i++) c[i] = Math.max(DriveFit.LO[i], Math.min(DriveFit.HI[i], c[i])); return c; }
    /** At the end of the pieces: typical miss in m and deg, and how much too far the sim goes / turns (1 = right). */
    static double[] ends(List<DriveFit.Piece> ps, double[] q) {
        double[] d = new double[ps.size()], a = new double[ps.size()]; double sw = 0, rw = 0, st = 0, rt = 0; int n = 0;
        for (DriveFit.Piece p : ps) { double[] o = DriveFit.end(p, q); d[n] = Math.hypot(o[0], o[1]); a[n++] = Math.abs(Math.toDegrees(o[2])); sw += Math.abs(o[3]); rw += Math.abs(o[4]); st += Math.abs(o[5]); rt += Math.abs(o[6]); }
        return new double[]{at(d, .5), at(a, .5), sw / rw, st / rt}; }
    public static void main(String[] a) throws Exception {
        Sim.init(); List<File> te = logs(a[1]); score("before", te); if (a[0].equals("-")) return; if (a[0].equals("tune")) { tune(te); return; }
        System.out.println("---- learning\n" + DriveFit.fit(logs(a[0]))); List<File> l = new ArrayList<>(); for (File f : logs(a[0])) if (f.getName().startsWith("lite")) l.add(f);
        System.out.println(TurretFit.fit(l)); System.out.println(FlyFit.fit(l)); score("after, on logs it has never seen", te);
        for (String k : new String[]{"DRIVE_FRIC", "DRIVE_EFF", "DRIVE_T", "TURN_T", "TURN_SCRUB", "MU_OMNI_SIDE", "MU_GRIP", "DRIVE_PULL", "SLIP_SIDE", "TURRET_GAIN", "TURRET_TAU", "TURRET_DELAY", "TURRET_FRIC", "TURRET_STATIC", "FLY_VPV", "FLY_FRIC_V", "FLY_TAU", "FLY_J", "FEED_S", "VOC", "RBAT", "LOOP_MS", "POT_SPIKE_S", "ODO_BAD_S", "ODO_FREEZE_MIN", "TURRET_SLIP"}) System.out.println(k + " = " + P.class.getField(k).getDouble(null));
    }
}
