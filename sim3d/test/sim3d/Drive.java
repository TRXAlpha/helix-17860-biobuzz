package sim3d;

import java.util.*;
import org.firstinspires.ftc.teamcode.teleop.lite.*;
import sim.World;

/** The REAL TeleopLite plays whole matches in the 3D sim, with a simple driver: collect, go to a spot, hold R2, follow the HIVE when it tips. ./check.sh drive 6 */
public class Drive {
    static double[] stick = new double[8]; static double gx, gy; static boolean L1, R2;
    static void toward(double x, double y, double max, boolean front) {    // left stick + right stick to a point
        double dx = x - Sim.ph.rx, dy = y - Sim.ph.ry, d = Math.hypot(dx, dy), e = World.wrap(Math.atan2(dy, dx) - Sim.ph.rh); double dir = 1;
        if (!front && Math.abs(e) > Math.PI / 2) { dir = -1; e = World.wrap(e + Math.PI); }
        stick[2] = -Math.max(-0.8, Math.min(0.8, 1.3 * e + (Math.abs(e) > 0.06 ? Math.copySign(0.13, e) : 0)));     // right = +
        stick[1] = -dir * Math.min(max, 0.15 + d * 1.6) * Math.max(0, Math.cos(e) * 1.3 - 0.3);                       // up = -
    }
    static int half(double y) { return y > 0 ? 1 : -1; }
    public static void main(String[] a) {
        int n = a.length > 0 ? Integer.parseInt(a[0]) : 4; boolean trace = Boolean.getBoolean("v"); int S = 0, H = 0, Tp = 0;
        for (int g = 0; g < n; g++) {
            World.rnd = new Random(100 + g); Sim.rnd = new Random(200 + g); Sim.init(); Sim.blue = g % 2 == 1; Sim.spot = Sim.blue ? 1 : 0; int me = Sim.blue ? 1 : 0; double hx = Sim.blue ? Phys.HIVE_X : -Phys.HIVE_X;
            if (Boolean.getBoolean("table")) Sim.makeTable(); else Sim.table().delete();
            Sim.solveShot(); Random q = new Random(g); long ns = System.nanoTime(); double t0 = World.t, nextPad = 0, stuck = 0, sx = 0, sy = 0, shootT = 0, back = 0; Phys.Ball want = null;
            Sim.play("teleop", Sim.blue ? TeleopLiteBlue.class : TeleopLiteRed.class, "TeleopLite", null, "");
            while (Sim.phase != Sim.DONE && Sim.error.isEmpty()) {
                if (World.t >= nextPad) {
                    nextPad = World.t + 0.02; Arrays.fill(stick, 0); Phys p = Sim.ph; int up = p.up[me];
                    if (Math.hypot(p.rx - sx, p.ry - sy) > 0.05) { sx = p.rx; sy = p.ry; stuck = World.t; }
                    int bits = 0; double home = P.SHOT_HOME_CM / 100, spotY = up * (Phys.tagRowY() + home * 0.85), spotX = hx + (Sim.blue ? 1 : -1) * home * 0.53;
                    if (World.t < back) { stick[1] = 0.6; stick[2] = 0.4; }
                    else if (World.t - stuck > 1.5 && !(Sim.mag.size() > 0 && shootT > 0)) { back = World.t + 0.5; stuck = World.t; want = null; }
                    else if (Sim.mag.size() >= 3 || shootT > 0 && !Sim.mag.isEmpty()) {
                        want = null; double d = Math.hypot(spotX - Sim.pivotX(), spotY - Sim.pivotY());
                        if (shootT == 0 && d > 0.10) { double tx = spotX, ty = spotY; if (half(p.ry) != up && Math.abs(p.ry) > 0.02 || Math.abs(p.ry) < 0.75 && half(p.ry) != up) { tx = Sim.blue ? 1.25 : -1.25; ty = up * 0.9; } toward(tx, ty, 0.9, false); }
                        else {                                             // stand so that the CELL is well inside the turret's range, then hold R2
                            double e = World.wrap(Math.atan2(up * Phys.tagRowY() - Sim.pivotY(), hx - Sim.pivotX()) + Math.toRadians(70) - p.rh);
                            if (shootT == 0 && Math.abs(e) > 0.5) stick[2] = -Math.copySign(0.45, e);
                            else { if (shootT == 0) shootT = World.t; stick[5] = 1; if (up != half(p.ry) || World.t - shootT > 7) shootT = 0; } }
                    } else {
                        shootT = 0; bits |= 1 << 4;
                        if (want == null || want.state != Phys.FREE || want.z > 0.08) { double best = 1e9; want = null; for (Phys.Ball b : p.balls) if (b.state == Phys.FREE && b.z < 0.06 && !Sim.inFlower(b) && Math.abs(b.x) < 1.70 && Math.abs(b.y) < 1.70 && !(Math.abs(Math.abs(b.x) - 0.628) < 0.33 && Math.abs(b.y) < 0.8)) {
                            double d = Math.hypot(b.x - p.rx, b.y - p.ry) + (half(b.y) != half(p.ry) ? 1 : 0); if (d < best) { best = d; want = b; } } }
                        if (want == null) { if (!Sim.mag.isEmpty()) shootT = 0; toward(q.nextDouble() * 2 - 1, up * 1.2, 0.5, true); }
                        else { double tx = want.x, ty = want.y; if (Math.abs(p.ry) < 0.75 == false && half(ty) != half(p.ry) && Math.abs(ty) > 0.3) { tx = Sim.blue ? 1.25 : -1.25; ty = Math.abs(p.rx - tx) < 0.25 ? want.y : p.ry; } toward(tx, ty, 0.6, true); }
                    }
                    stick[6] = bits; Sim.pad(stick);
                    if (trace && Math.abs(World.t % 2) < 0.02) System.out.printf(Locale.US, "%5.1f pos %.2f %.2f %4.0f deg balls %d shots %d hits %d tips %d up %d fly %.0f vbat %.2f | %s%n", World.t - t0, p.rx, p.ry, Math.toDegrees(p.rh), Sim.mag.size(), Sim.shots, Sim.hits, p.tips[me], up, World.fly, World.vbat, String.join(" | ", World.tele.shown.subList(0, Math.min(3, World.tele.shown.size()))));
                }
                Sim.tick();
            }
            double real = (System.nanoTime() - ns) / 1e9; S += Sim.shots; H += Sim.hits; Tp += Sim.ph.tips[me]; int[] sc = Sim.score();
            System.out.printf(Locale.US, "match %d %-4s  shots %3d  in the CELL %3d (%3.0f %%)  low %d high %d side %d edge %d out %d   tips %d   points %d %s   %.0fx real time %s%n", g + 1, Sim.blue ? "BLUE" : "RED", Sim.shots, Sim.hits, 100.0 * Sim.hits / Math.max(1, Sim.shots), Sim.missShort, Sim.missLong, Sim.missSide, Sim.missOther, Sim.missOut, Sim.ph.tips[me], sc[0], Arrays.toString(sc), (World.t - t0) / real, Sim.error);
        }
        System.out.printf(Locale.US, "ALL: %d shots, %.0f %% in, %d tips%n", S, 100.0 * H / Math.max(1, S), Tp);
    }
}
