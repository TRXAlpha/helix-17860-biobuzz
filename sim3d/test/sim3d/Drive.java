package sim3d;

import java.util.*;
import org.firstinspires.ftc.teamcode.teleop.lite.*;
import sim.World;

/** The REAL TeleopLite plays whole matches in the 3D sim, with a simple driver: collect, go to a spot, hold L2 + L1 like the real driver (logs of 29 Dec: 233 times L2, L1 with it in 96 %, R2 never), follow the HIVE when it tips. ./check.sh drive 6 */
public class Drive {
    static double[] stick = new double[8]; static double gx, gy; static boolean L1, R2, pull, r2 = Boolean.getBoolean("r2"), circle = !Boolean.getBoolean("nocircle"); static double jamT, spit, mouth, esc = 1, last, skipT, wantT, few; static int skip = -1, wantId = -1;
    static void toward(double x, double y, double max, boolean front) {    // left stick + right stick to a point
        double dx = x - Sim.ph.rx, dy = y - Sim.ph.ry, d = Math.hypot(dx, dy), e = World.wrap(Math.atan2(dy, dx) - Sim.ph.rh); double dir = 1;
        if (!front && Math.abs(e) > Math.PI / 2) { dir = -1; e = World.wrap(e + Math.PI); }
        stick[2] = -Math.max(-0.8, Math.min(0.8, 1.3 * e + (Math.abs(e) > 0.06 ? Math.copySign(0.13, e) : 0)));     // right = +
        stick[1] = -dir * Math.min(max, 0.15 + d * 1.6) * Math.max(0, Math.cos(e) * 1.3 - 0.3);                       // up = -
    }
    // ---- the way round the frame: straight if it is free, else over the corners of a box around it ----
    static final double BX = 0.93, BY = 0.80, CX = 1.13, CY = 1.02;
    static boolean free(double x0, double y0, double x1, double y1) { for (int i = 0; i <= 40; i++) { double u = i / 40.0, x = x0 + u * (x1 - x0), y = y0 + u * (y1 - y0); if (Math.abs(x) < BX && Math.abs(y) < BY) return false; } return true; }
    static double[] way(double x, double y, double gx, double gy) {
        if (Math.abs(x) < BX && Math.abs(y) < BY) return Math.abs(x) < 0.4 ? new double[]{x, Math.copySign(CY, y)} : new double[]{Math.copySign(CX, x), y + Math.copySign(0.15, y)};   // too close: out first
        if (free(x, y, gx, gy)) return new double[]{gx, gy};
        double[][] c = {{-CX, -CY}, {-CX, CY}, {CX, CY}, {CX, -CY}}; double best = 1e9; double[] w = {gx, gy};
        for (double[] a : c) { if (!free(x, y, a[0], a[1])) continue; double d = Math.hypot(a[0] - x, a[1] - y); if (d < 0.15) d -= 0.0;
            for (int k = -1; k < 4; k++) { double[] b = k < 0 ? a : c[k]; if (!free(a[0], a[1], b[0], b[1]) || !free(b[0], b[1], gx, gy)) continue; double t = d + Math.hypot(b[0] - a[0], b[1] - a[1]) + Math.hypot(gx - b[0], gy - b[1]); if (t < best) { best = t; w = d < 0.15 ? b == a ? new double[]{gx, gy} : b : a; } } }
        return w; }
    /** A ball at a wall: line up half a meter away, then straight at the wall. */
    static void wall(Phys.Ball b) {
        boolean xw = Math.abs(b.x) > Math.abs(b.y); double lim = Phys.HALF - 0.235, k = Math.signum(xw ? b.x : b.y), h = xw ? (k > 0 ? 0 : Math.PI) : k * Math.PI / 2, side = Math.max(-lim, Math.min(lim, xw ? b.y : b.x)), out = k * 1.05;
        double off = (xw ? Sim.ph.ry : Sim.ph.rx) - side, e = World.wrap(h - Sim.ph.rh), deep = k * (xw ? Sim.ph.rx : Sim.ph.ry);
        if (Math.abs(off) < 0.19 && deep > 0.75) { if (Math.abs(e) > 0.2) stick[2] = -Math.copySign(0.4, e); else { stick[1] = -0.55; stick[2] = -1.5 * e; } }
        else go(xw ? out : side, xw ? side : out, 0.7, false);
    }
    static void go(double x, double y, double max, boolean front) { double[] w = way(Sim.ph.rx, Sim.ph.ry, x, y); boolean last = w[0] == x && w[1] == y; toward(w[0], w[1], last ? max : 0.9, front && last); }
    static int half(double y) { return y > 0 ? 1 : -1; }
    public static void main(String[] a) {
        int n = a.length > 0 ? Integer.parseInt(a[0]) : 4; boolean trace = Boolean.getBoolean("v"); int S = 0, H = 0, Tp = 0;
        for (int g = 0; g < n; g++) {
            World.rnd = new Random(100 + g); Sim.rnd = new Random(200 + g); Sim.init(); Sim.blue = g % 2 == 1; Sim.spot = Sim.blue ? 1 : 0; int me = Sim.blue ? 1 : 0; double hx = Sim.blue ? Phys.HIVE_X : -Phys.HIVE_X;
            if (Boolean.getBoolean("table")) Sim.makeTable(); else Sim.table().delete();
            Sim.solveShot(); Random q = new Random(g); long ns = System.nanoTime(); jamT = spit = mouth = few = 0; double t0 = World.t, nextPad = 0, stuck = 0, sx = 0, sy = 0, shootT = 0, back = 0; Phys.Ball want = null;
            Sim.play("teleop", Sim.blue ? TeleopLiteBlue.class : TeleopLiteRed.class, "TeleopLite", null, "");
            while (Sim.phase != Sim.DONE && Sim.error.isEmpty()) {
                if (World.t >= nextPad) {
                    nextPad = World.t + 0.02; Arrays.fill(stick, 0); Phys p = Sim.ph; int up = p.up[me];
                    if (Math.hypot(p.rx - sx, p.ry - sy) > 0.05) { sx = p.rx; sy = p.ry; stuck = World.t; }
                    int bits = 0; double home = P.SHOT_HOME_CM / 100, spotY = up * (Phys.tagRowY() + home * 0.85), spotX = hx + (Sim.blue ? 1 : -1) * home * 0.53;
                    boolean jam = false; for (Phys.Ball b : p.balls) if (b.color != Phys.YELLOW && b.state == Phys.FREE && b.z < 0.1) { double ax = b.x - p.rx, ay = b.y - p.ry, lx = ax * Math.cos(p.rh) + ay * Math.sin(p.rh); if (lx > 0.2 && lx < P.ROLLER_X + 0.06 && Math.abs(-ax * Math.sin(p.rh) + ay * Math.cos(p.rh)) < 0.15) jam = true; }
                    jamT = jam ? jamT + 0.02 : 0; mouth += jam ? 0.02 : 0;
                    if (P.TAKES_NECTAR <= 0 && jamT > 0.6 && circle && World.t >= spit) { spit = World.t + 0.7; jamT = 0; want = null; }
                    if (World.t < spit) { stick[1] = 0.6; stick[2] = 0.25; bits |= 2; }      // a NECTAR in the mouth: Circle + drive back
                    else if (World.t < back) { stick[1] = esc * 0.7; stick[2] = 0.3; }
                    else if (World.t - stuck > 1.5 && !(Sim.mag.size() > 0 && shootT > 0)) { back = World.t + 0.8; esc = last > 0 ? -1 : 1; stuck = World.t; want = null; }      // away from what it pushed against
                    else if (Sim.mag.size() >= (World.t < few ? 1 : 3) || shootT > 0 && !Sim.mag.isEmpty()) {
                        want = null; double d = Math.hypot(spotX - Sim.pivotX(), spotY - Sim.pivotY());
                        if (shootT == 0 && d > 0.10) { go(spotX, spotY, 0.9, false); }
                        else {                                             // stand so that the CELL is well inside the turret's range, then hold R2
                            double e = World.wrap(Math.atan2(up * Phys.tagRowY() - Sim.pivotY(), hx - Sim.pivotX()) + Math.toRadians(70) - p.rh);
                            boolean fire = false; for (String l : World.tele.shown) if (l.startsWith("SHOOT") && l.contains("FIRE")) fire = true;
                            if (shootT == 0 && !fire && Math.abs(e) > 0.5) stick[2] = -Math.copySign(0.45, e);
                            else { if (shootT == 0) shootT = World.t; double off = Math.abs(World.wrap(Math.atan2(up * Phys.tagRowY() - Sim.pivotY(), hx - Sim.pivotX()) - Sim.turretField())); if (off < Math.toRadians(5) && World.fly > P.SHOT_TPS - 60 || pull) { pull = off < Math.toRadians(8); stick[4] = 1; bits |= 1 << 4; } if (r2) { stick[4] = 0; stick[5] = 1; }      // he looks at the turret, then pulls
                                    if (up != half(p.ry) || World.t - shootT > 7) shootT = 0; } }
                    } else {
                        shootT = 0; pull = false; bits |= 1 << 4;
                        if (want == null || want.state != Phys.FREE || want.z > 0.08) { double best = 1e9; want = null; for (Phys.Ball b : p.balls) if (b.state == Phys.FREE && b.z < 0.06 && (b.color == Phys.YELLOW || P.TAKES_NECTAR > 0) && !Sim.inFlower(b) && !(Math.abs(Math.abs(b.x) - 0.628) < 0.33 && Math.abs(b.y) < 0.8)) {
                            double d = Math.hypot(b.x - p.rx, b.y - p.ry) + (half(b.y) != half(p.ry) ? 1 : 0); if (b.id == skip && World.t < skipT) continue; if (d < best) { best = d; want = b; } } }
                        if (want != null && want.id != wantId) { wantId = want.id; wantT = World.t; } if (want != null && World.t - wantT > 6) { skip = want.id; skipT = World.t + 12; want = null; wantId = -1; }
                        if (want == null) { if (!Sim.mag.isEmpty()) few = World.t + 15; toward(q.nextDouble() * 2 - 1, up * 1.2, 0.5, true); }
                        else if (Math.max(Math.abs(want.x), Math.abs(want.y)) > 1.55) wall(want); else go(want.x, want.y, 0.6, true);
                    }
                    if (World.t >= back && Math.abs(stick[1]) > 0.1) last = stick[1];
                    stick[6] = bits; Sim.pad(stick);
                    if (trace && Math.abs(World.t % 2) < 0.02) System.out.printf(Locale.US, "cell %d phi %.1f ", p.inCell(me), Math.toDegrees(p.phi[me])); if (trace && Math.abs(World.t % 2) < 0.02) System.out.printf(Locale.US, "%5.1f pos %.2f %.2f %4.0f deg want %s stick %.2f %.2f balls %d shots %d hits %d tips %d up %d fly %.0f vbat %.2f | %s%n", World.t - t0, p.rx, p.ry, Math.toDegrees(p.rh), want == null ? "-" : String.format(Locale.US, "%.2f,%.2f", want.x, want.y), stick[1], stick[2], Sim.mag.size(), Sim.shots, Sim.hits, p.tips[me], up, World.fly, World.vbat, String.join(" | ", World.tele.shown.subList(0, Math.min(3, World.tele.shown.size()))));
                }
                Sim.tick();
            }
            double real = (System.nanoTime() - ns) / 1e9; S += Sim.shots; H += Sim.hits; Tp += Sim.ph.tips[me]; int[] sc = Sim.score();
            System.out.printf(Locale.US, "match %d %-4s  shots %3d  in the CELL %3d (%3.0f %%)  low %d high %d side %d edge %d out %d   tips %d   points %d %s   NECTAR in the mouth %.0f s   %.0fx real time %s%n", g + 1, Sim.blue ? "BLUE" : "RED", Sim.shots, Sim.hits, 100.0 * Sim.hits / Math.max(1, Sim.shots), Sim.missShort, Sim.missLong, Sim.missSide, Sim.missOther, Sim.missOut, Sim.ph.tips[me], sc[0], Arrays.toString(sc), mouth, (World.t - t0) / real, Sim.error);
        }
        System.out.printf(Locale.US, "ALL: %d shots, %.0f %% in, %d tips%n", S, 100.0 * H / Math.max(1, S), Tp);
    }
}
