package sim3d;

import java.util.*;

/** Does a good shot stay in the CELL, with 0 to 7 POLLEN in it already? ./check.sh cell [shots per fill level]
 *  A good shot = aimed at the middle of the opening from 100, 130 or 160 cm, with the scatter of robot.properties and the backspin of a hood.
 *  -Dset=SHOT_ANGLE=70,BOUNCE_CELL_CM=20,MU_BALL=0.3 other numbers of robot.properties */
public class Cell {
    
    /** Balls that lie in the raised red CELL, at rest. */
    static Phys filled(int n, Random q) {
        Phys p = Check.fresh(); p.hold[0] = 1.5; int up = p.up[0]; double[] m = Phys.mouth(up);      // hold 1.5: this test is about bouncing, the HIVE must not tip
        for (int i = 0; i < n; i++) { Check.lone(p, false).at(-Phys.HIVE_X + (q.nextDouble() - 0.5) * 0.36, m[0] - up * 0.07, m[1] - 0.04); Check.run(p, 0.8); }
        Check.run(p, 1.5); return p; }
    static Phys.Ball shoot(Phys p, double cm, double angle, Random q) {
        double v = Sim.speedFor(cm, angle) * (1 + q.nextGaussian() * P.SCATTER_SPEED), el = Math.toRadians(angle + q.nextGaussian() * P.SCATTER_DEG), side = (q.nextDouble() - 0.5) * Math.toRadians(70), a = Math.toRadians(q.nextGaussian() * P.SCATTER_DEG * 0.7);
        int up = p.up[0]; double tx = -Phys.HIVE_X, ty = up * Phys.tagRowY(), X = tx - cm / 100 * Math.sin(side), Y = ty + up * cm / 100 * Math.cos(side), h = Math.atan2(ty - Y, tx - X) + a, c = Math.cos(h), s = Math.sin(h);
        Phys.Ball b = Check.lone(p, false); b.at(X + P.EXIT_FWD * c, Y + P.EXIT_FWD * s, P.EXIT_H); b.noRobot = 9; b.vx = v * Math.cos(el) * c; b.vy = v * Math.cos(el) * s; b.vz = v * Math.sin(el); double w = P.SHOT_SPIN * v / b.r; b.wx = w * s; b.wy = -w * c; return b; }
    /** {part that stays in, part that went in and came out again, shots}. */
    static double[] stay(int fill, int n, double angle) {
        int in = 0, out = 0; Random q = new Random(77 + fill);
        for (int k = 0; k < n; k++) {
            Phys p = filled(fill, q); int up = p.up[0]; if (p.inCell(0) != fill) { k--; continue; } Phys.Ball b = shoot(p, 100 + 30 * (k % 3), angle, q); boolean was = false, tip = false;
            for (int i = 0; i < 3500 && !tip; i++) { p.step(); if (p.cellOf(0, b.x, b.y, b.z) == up) was = true; tip = Math.abs(p.phi[0]) < Phys.TILT - 0.1; }
            if (tip || p.inCell(0) >= fill + 1) in++; else if (was) out++;
        }
        return new double[]{(double) in / n, (double) out / n, n}; }
    public static void main(String[] a) {
        P.load(new java.io.File(Sim.HOME, "robot.properties")); for (String k : System.getProperty("set", "").split(",")) if (k.contains("=")) try { P.class.getField(k.split("=")[0]).setDouble(null, Double.parseDouble(k.split("=")[1])); } catch (Exception x) { throw new RuntimeException(x); } int n = a.length > 0 ? Integer.parseInt(a[0]) : 60; double an = P.SHOT_ANGLE, all = 0;
        System.out.printf(Locale.US, "shot angle %.0f deg, spin %.1f, %d shots per line%n", an, P.SHOT_SPIN, n);
        for (int f = 0; f < 8; f++) { double[] r = stay(f, n, an); all += r[0]; System.out.printf(Locale.US, "%d POLLEN in the CELL: %3.0f %% stay in, %3.0f %% bounce out, %3.0f %% never went in%n", f, 100 * r[0], 100 * r[1], 100 * (1 - r[0] - r[1])); }
        System.out.printf(Locale.US, "all: %.0f %% stay in%n", 100 * all / 8);
    }
}
