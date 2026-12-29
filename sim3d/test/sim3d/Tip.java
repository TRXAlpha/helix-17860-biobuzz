package sim3d;

import java.util.*;

/** With how many POLLEN in it does the HIVE tip? Real shots into the CELL, 4 fast ones, a pause, 4 more, as the robot does. ./check.sh tip [times]   -Dset=TIP_POLLEN=7,TIP_SPREAD=0.05 */
public class Tip {
    /** Balls (POLLEN) that are in the raised CELL when it starts to tip. fast = how much faster than a normal shot the balls arrive. */
    static int one(int nectar, boolean burst, double fast, int k) {
        Random q = new Random(500 + k); Phys p = Check.fresh(); p.rnd = new Random(900 + k); p.resetHives(); int up = p.up[0], in = 0; double[] m = Phys.mouth(up);
        for (int i = 0; i < nectar; i++) { Phys.Ball b = Check.lone(p, true); b.at(-Phys.HIVE_X - 0.13 + 0.13 * i, m[0] - up * 0.07, m[1] - 0.04); Check.run(p, 0.8); }
        for (int n = 1; n < 14; n++) { Phys.Ball b = Cell.shoot(p, 100 + 30 * (k % 3), P.SHOT_ANGLE, q); boolean kick = fast == 1;
            for (int i = 0; i < (burst && n % 4 != 0 ? 350 : 3500); i++) { p.step();
                if (!kick && p.cellOf(0, b.x, b.y, b.z) == up) { b.vx *= fast; b.vy *= fast; b.vz *= fast; kick = true; }
                if (Math.abs(p.phi[0]) >= Phys.TILT - 0.03) { in = 0; for (Phys.Ball o : p.balls) if (o.m < 0.03 && p.cellOf(0, o.x, o.y, o.z) == up) in++; } else return in; } }
        return 0; }
    static double[] many(int nectar, boolean burst, double fast, int n) { double[] c = new double[15]; for (int k = 0; k < n; k++) { int r = one(nectar, burst, fast, k); c[r] += 100.0 / n; c[14] += (double) r / n; } return c; }
    static void line(String s, double[] c) { StringBuilder o = new StringBuilder(); for (int i = 0; i < 14; i++) if (c[i] > 0) o.append(String.format(Locale.US, "  %d: %.0f %%", i, c[i])); System.out.printf(Locale.US, "%-46s mean %.1f |%s%n", s, c[14], o); }
    public static void main(String[] a) {
        P.load(new java.io.File(Sim.HOME, "robot.properties")); for (String k : System.getProperty("set", "").split(",")) if (k.contains("=")) try { P.class.getField(k.split("=")[0]).setDouble(null, Double.parseDouble(k.split("=")[1])); } catch (Exception x) { throw new RuntimeException(x); }
        int n = a.length > 0 ? Integer.parseInt(a[0]) : 60; line("empty CELL, one by one", many(0, false, 1, n)); line("empty CELL, 4 fast + 4 fast", many(0, true, 1, n)); line("one by one, balls 50 % faster (big momentum)", many(0, false, 1.5, n)); line("3 NECTAR in it (start of the match), 4 fast", many(3, true, 1, n)); } }
