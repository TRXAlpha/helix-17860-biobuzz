package sim3d;

import java.util.*;
import org.firstinspires.ftc.teamcode.teleop.lite.*;
import sim.World;

/** The real TeleopLite shoots from many distances, standing still and driving. How many go in? ./check.sh shots */
public class Shots {
    static int in, all, out; static StringBuilder why;
    static void go(double cm, double side, double drive, int seed) {
        World.rnd = new Random(seed); Sim.rnd = new Random(seed + 7); Sim.init(); Sim.solveShot(); if (Boolean.getBoolean("table")) Sim.makeTable(); Sim.play("free", TeleopLiteRed.class, "", null, "");
        double a = Math.toRadians(side), y = -(Phys.tagRowY() + cm / 100 * Math.cos(a)), x = -Phys.HIVE_X - cm / 100 * Math.sin(a), h = Math.toRadians(90) + Math.toRadians(60) - a + (drive != 0 ? Math.toRadians(-60) + a : 0);
        Sim.ph.placeRobot(x - P.PIVOT_FWD * Math.cos(h), y - P.PIVOT_FWD * Math.sin(h), drive != 0 ? 0 : h); World.odoLift(); if (drive != 0) Sim.ph.placeRobot(x + 0.85, y, Math.PI);     // the CELL on the right: the turret does not reach far to the left
        double[] s = new double[8]; double t0 = World.t; for (Phys.Ball b : Sim.ph.balls) if (b.id >= 40 && b.id < 48 || b.state == Phys.FREE && b.z > 0.9) b.state = Phys.WAITING;   // empty CELLs: no tip
        int tip = Sim.ph.tips[0];
        while (World.t - t0 < 7.5) { Arrays.fill(s, 0); double t = World.t - t0; s[5] = t > (drive != 0 ? 2.3 : 2.6) && t < 6 ? 1 : 0; if (drive != 0 && t > 2.2) s[1] = -drive * (Sim.ph.rx > x - 0.8 ? 1 : 0); Sim.pad(s); for (int i = 0; i < 20; i++) Sim.tick(); if (Sim.ph.tips[0] != tip) break; }
        in += Sim.hits; all += Sim.shots; out += Sim.missOut; if (why.length() < 90 && Sim.lastShot.startsWith("MISS")) why.append(Sim.lastShot.replaceAll(".*: ", "")).append("; ");
    }
    public static void main(String[] a) {
        Sim.table().delete(); new java.io.File(Sim.HOME, "settings/turret_trim.txt").delete();
        for (double d = 70; d <= 170; d += 10) { in = all = out = 0; why = new StringBuilder(); for (int k = 0; k < 6; k++) go(d, k % 2 == 0 ? 0 : 35, 0, k); System.out.printf(Locale.US, "standing, %3.0f cm: %2d of %2d in (%3.0f %%)  bounced out %d  %s%n", d, in, all, 100.0 * in / Math.max(1, all), out, why); }
        for (double v = 0.3; v <= 0.71; v += 0.2) { in = all = out = 0; why = new StringBuilder(); for (int k = 0; k < 8; k++) go(110, 0, v, 20 + k); System.out.printf(Locale.US, "driving past, stick %.1f: %2d of %2d in (%3.0f %%)  bounced out %d  %s%n", v, in, all, 100.0 * in / Math.max(1, all), out, why); }
        Sim.table().delete();
        for (double an = 50; an <= 75; an += 5) { double d = 60; while (d < 300 && Double.isNaN(Sim.speedFor(d, an))) d++; System.out.printf(Locale.US, "shot angle %.0f deg: closest possible distance %.0f cm%n", an, d); }
    }
}
