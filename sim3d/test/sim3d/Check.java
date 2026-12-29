package sim3d;

import java.util.*;
import sim.World;

/** Physics checks against things we know: school physics, the manual, the data sheets. ./check.sh */
public class Check {
    static int bad = 0;
    static void ok(String what, double got, double lo, double hi, String why) {
        boolean g = got >= lo && got <= hi; if (!g) bad++;
        System.out.printf(Locale.US, "%s  %-62s %9.3f   (%.3f to %.3f: %s)%n", g ? "PASS" : "FAIL", what, got, lo, hi, why); }
    static Phys.Ball lone(Phys p, boolean nectar) { Phys.Ball b = new Phys.Ball(); b.r = nectar ? Phys.NECTAR_R : Phys.POLLEN_R; b.m = nectar ? P.NECTAR_KG : P.POLLEN_KG; p.balls.add(b); return b; }
    static Phys fresh() { Phys p = new Phys(); p.setup(); p.resetHives(); p.placeRobot(-1.5, -1.5, 0); p.balls.clear(); return p; }
    static void run(Phys p, double s) { for (int i = 0; i < s * 1000; i++) p.step(); }

    /** Puts balls one after the other in the raised red CELL. Returns after how many it tips (gently = lowered in, else thrown at 2.5 m/s). */
    static int tipsAt(int nectar, boolean thrown, int seed) {
        Phys p = fresh(); Random q = new Random(seed); int up = p.up[0]; double c = Math.cos(p.phi[0]), s = Math.sin(p.phi[0]);
        for (int i = 0; i < nectar; i++) { double hy = up * (Phys.C_IN + Phys.NECTAR_R + 0.002), hz = Phys.C_FLOOR + Phys.NECTAR_R + 0.001; lone(p, true).at(-Phys.HIVE_X + (i - 1) * 0.095, hy * c - hz * s, Phys.PIVOT_Z + hy * s + hz * c); }
        run(p, 1);
        for (int n = 1; n <= 14; n++) {
            double[] m = Phys.mouth(up); Phys.Ball b = lone(p, false); b.at(-Phys.HIVE_X + (q.nextDouble() - 0.5) * 0.3, m[0] - (thrown ? 0 : up * 0.07), m[1] + (thrown ? 0 : -0.04));
            if (thrown) { b.vy = -up * 2.3; b.vz = -0.8; }
            run(p, 3.5); if (p.up[0] != up || Math.abs(p.phi[0]) < Phys.TILT - 0.02) return n;
        }
        return 99;
    }

    /** Balls + HIVES, J. */
    static double energy(Phys p) {
        double e = 0; for (Phys.Ball b : p.balls) e += b.m * ((b.vx * b.vx + b.vy * b.vy + b.vz * b.vz) / 2 + (b.wx * b.wx + b.wy * b.wy + b.wz * b.wz) * b.r * b.r / 3 + Phys.G * b.z);
        for (int h = 0; h < 2; h++) e += Phys.H_I * p.phiV[h] * p.phiV[h] / 2 + Phys.H_M * Phys.G * Phys.H_COM * p.hold[h] * Math.cos(p.phi[h]); return e; }

    public static void main(String[] a) {
        P.load(new java.io.File(Sim.HOME, "robot.properties"));
        // ---- one ball ----
        Phys p = fresh(); Phys.Ball b = lone(p, false); double cd = P.DRAG_CD; P.DRAG_CD = 0; P.LIFT_CL = 0;
        b.at(0, 1, 1); b.vx = 2; b.vz = 3; run(p, 0.6); ok("no air: x after 0.6 s", b.x, 1.199, 1.201, "2 m/s x 0.6 s"); ok("no air: z after 0.6 s", b.z, 1.028, 1.040, "1 + 3 t - g t^2 / 2 = 1.034");
        P.DRAG_CD = cd;
        p = fresh(); b = lone(p, false); b.at(0, 1.2, 1 + b.r); double top = 0; boolean hit = false; for (int i = 0; i < 1500; i++) { p.step(); if (b.vz > 0) hit = true; if (hit && b.vz <= 0) break; if (hit) top = Math.max(top, b.z - b.r); }
        ok("drop from 100 cm on a tile: comes back to (cm)", top * 100, P.BOUNCE_TILE_CM * 0.85, P.BOUNCE_TILE_CM * 1.05, "robot.properties, a bit less from the air");
        p = fresh(); b = lone(p, false); b.at(-1.0, 1.2, b.r); b.vx = 1; b.wy = 1 / b.r; run(p, 6); ok("rolls 1 m/s on tiles: stops after (m)", b.x + 1, P.ROLL_M * 0.93, P.ROLL_M * 1.02, "robot.properties"); ok("... and really stops (m/s)", Math.hypot(b.vx, b.vy), 0, 1e-6, "at rest");
        p = fresh(); b = lone(p, false); b.at(-1.0, 1.2, b.r); b.vx = 1; double cr = p.cRoll; p.cRoll = 0; run(p, 0.4); p.cRoll = cr; ok("thrown sliding at 1 m/s: rolls at", b.vx, 0.585, 0.605, "hollow ball: 3/5 of the speed"); ok("... spin x radius", b.wy * b.r, b.vx - 0.01, b.vx + 0.01, "rolling = no slip");
        p = fresh(); b = lone(p, true); Phys.Ball o = lone(p, true); b.at(-0.5, 1.2, 1.4); o.at(0, 1.2, 1.4); b.vx = 3; double e0 = b.vx * b.m; run(p, 0.2); ok("ball hits ball: momentum kept", (b.vx + o.vx) * b.m / e0, 0.96, 1.001, "minus a little air");
        // ---- pile: no shaking, no sinking ----
        p = fresh(); for (int i = 0; i < 12; i++) lone(p, i % 3 == 0).at(-1.75 + 0.02 * (i % 3), 1.75 - 0.02 * (i % 2), 0.1 + 0.1 * i); run(p, 6); double mv = 0, low = 1, sum = 0; for (Phys.Ball q : p.balls) { mv = Math.max(mv, Math.sqrt(q.vx * q.vx + q.vy * q.vy + q.vz * q.vz)); low = Math.min(low, q.z - q.r); }
        ok("12 balls dropped in a corner: fastest after 6 s (m/s)", mv, 0, 0.02, "quiet"); ok("... deepest in the floor (mm)", -low * 1000, -0.5, 1, "not sinking");
        for (int k = 0; k < 2; k++) {                               // energy never comes from nothing, and a pile really lies still
            p = k == 0 ? Cell.filled(4, new Random(3)) : fresh(); Random q = new Random(5); for (int i = 0; i < (k == 0 ? 3 : 8); i++) { Phys.Ball w = lone(p, false); if (k == 0) w.at(-Phys.HIVE_X + (i - 1) * 0.1, Phys.mouth(p.up[0])[0], Phys.mouth(p.up[0])[1] + 0.05 + 0.1 * i); else w.at(1.6 + 0.05 * (i % 3), 1.6 + 0.05 * (i % 2), 0.2 + 0.08 * i); w.vx = q.nextGaussian(); w.vy = k == 0 ? 2.5 : 3 * q.nextGaussian(); w.vz = -q.nextDouble() * 3; w.wx = 80 * q.nextGaussian(); w.wy = 80 * q.nextGaussian(); }
            double e = energy(p), worst = 0, start = e; for (int i = 0; i < 6000; i++) { p.step(); double x = energy(p); worst = Math.max(worst, x - e); e = x; } double[][] was = new double[p.balls.size()][]; for (int i = 0; i < was.length; i++) { Phys.Ball w = p.balls.get(i); was[i] = new double[]{w.x, w.y, w.z}; }
            run(p, 4); double far = 0, fast = 0; for (int i = 0; i < was.length; i++) { Phys.Ball w = p.balls.get(i); far = Math.max(far, Math.sqrt(Math.pow(w.x - was[i][0], 2) + Math.pow(w.y - was[i][1], 2) + Math.pow(w.z - was[i][2], 2))); fast = Math.max(fast, Math.sqrt(w.vx * w.vx + w.vy * w.vy + w.vz * w.vz)); }
            String w = k == 0 ? "3 fast balls into a CELL with 4" : "8 fast balls into a corner"; ok(w + ": energy grows in one step (mJ)", worst * 1000, -1, 0.1, String.format(Locale.US, "of %.0f mJ: only the push out of an overlap", start * 1000)); ok("... the pile moves in 4 s (mm)", far * 1000, 0, 2, "at rest, nobody can see 2 mm"); ok("... fastest ball then (m/s)", fast, 0, 0.005, "at rest"); }
        // ---- the CELL holds a good shot ----
        double min = 1, sum2 = 0; StringBuilder each = new StringBuilder(); for (int f = 0; f < 8; f++) { double[] w = Cell.stay(f, 36, P.SHOT_ANGLE); min = Math.min(min, w[0]); sum2 += w[0] / 8; each.append(String.format(Locale.US, " %.0f", 100 * w[0])); }
        System.out.println("      good shots that stay in a CELL with 0 to 7 POLLEN, %:" + each); ok("good shots that stay in, all fill levels (%)", 100 * sum2, 99, 100, "team, 29 Dec: on the real field none bounces out"); ok("... at the worst fill level (%)", 100 * min, 94, 100, "at most 1 of 18");
        // ---- FLOWER ----
        p = fresh(); for (int i = 0; i < 4; i++) lone(p, false).at(p.flowers[1].x, p.flowers[1].y, 0.0355 + i * 0.0715); run(p, 5); int in = 0; for (Phys.Ball q : p.balls) if (Math.hypot(q.x - p.flowers[1].x, q.y - p.flowers[1].y) < 0.04) in++; ok("4 POLLEN stay in a FLOWER", in, 4, 4, "manual 10.3.1");
        // ---- HIVE ----
        for (int k = 0; k < 2; k++) { int lo = 99, hi = 0, l2 = 99, h2 = 0; for (int s = 1; s <= 12; s++) { int n = tipsAt(0, k == 1, s), m = tipsAt(3, k == 1, s); lo = Math.min(lo, n); hi = Math.max(hi, n); l2 = Math.min(l2, m); h2 = Math.max(h2, m); }
            String w = k == 1 ? "thrown in" : "lowered in"; System.out.printf("      %s: empty CELL tips at %d-%d POLLEN, with 3 NECTAR at %d-%d%n", w, lo, hi, l2, h2);
            ok("empty CELL, " + w + ": tips at POLLEN no.", (lo + hi) / 2.0, 6, 7.5, "team, 29 Dec: about 7, sometimes 6"); ok("3 NECTAR, " + w + ": tips at POLLEN no.", (l2 + h2) / 2.0, 1.5, 3.5, "3 NECTAR weigh as much as 5 POLLEN"); }
        p = fresh(); int n = 0; for (int i = 0; i < 10; i++) { lone(p, false).at(-Phys.HIVE_X + (i % 5 - 2) * 0.08, Phys.mouth(-1)[0] + 0.07, Phys.mouth(-1)[1] - 0.04 + (i / 5) * 0.08); }
        double t0 = 0, t1 = 0; for (int i = 0; i < 9000; i++) { p.step(); if (t0 == 0 && p.phi[0] > -Phys.TILT + 0.03) t0 = p.t; if (t1 == 0 && p.up[0] > 0) t1 = p.t; } for (Phys.Ball q : p.balls) if (q.z < 0.1) n++;
        ok("10 POLLEN: one swing takes (s)", t1 - t0, 0.4, 2.0, "guess: about 1 s"); ok("... and all fall out of the lowered CELL", n, 10, 10, "lowered CELL is empty");
        // ---- drive ----
        p = fresh(); p.placeRobot(-1.7, 1.45, 0); p.rx = -1.7; p.vbat = 12; p.pwrL = p.pwrR = 1; double v1 = 0, tt = 0; for (int i = 0; i < 1300; i++) { p.step(); double v = p.vxAxle(); v1 = Math.max(v1, v); if (tt == 0 && v > 1) tt = p.t; }
        double free = P.DRIVE_RPM / 60 * Math.PI * P.WHEEL_D; ok("fastest on the field in 1.3 s (m/s)", v1, p.topSpeed * 0.7, p.topSpeed * 1.02, String.format(Locale.US, "top speed %.2f, motor alone %.2f", p.topSpeed, free)); ok("0 to 1 m/s takes (s)", tt, 0.15, 1.2, "with friction");
        p = fresh(); p.noWalls = true; ok("4 tiles from a stop, full stick (s)", p.time(false), P.DRIVE_T - 0.03, P.DRIVE_T + 0.03, "DRIVE_T"); ok("5 turns on the spot, full stick (s)", p.time(true), P.TURN_T - 0.4, P.TURN_T + 0.4, "TURN_T");
        double[] pw = {0.08, 0.3, 0.20, 0.36}, go4 = new double[4]; for (int i = 0; i < 4; i++) { p = fresh(); p.placeRobot(-1.0, 1.2, 0); p.vbat = 12.5; p.pwrR = pw[i]; p.pwrL = i < 2 ? pw[i] : -pw[i]; run(p, 1); go4[i] = i < 2 ? p.vxAxle() : Math.toDegrees(p.rw); }
        ok("power 0.08: does not move (m/s)", go4[0], -0.01, 0.01, "like the autos"); ok("power 0.30: drives (m/s)", go4[1], 0.05, 0.5, "MIN_DRIVE_POWER"); ok("turn power 0.20: does not turn (deg/s)", go4[2], -1, 1, "HEADING_KS = 0.3"); ok("turn power 0.36: turns (deg/s)", go4[3], 5, 120, "HEADING_KS = 0.3");
        p = fresh(); p.placeRobot(0, 1.2, 0); p.vbat = 12; p.pwrL = -1; p.pwrR = 1; run(p, 0.8); ok("turn in place, full power (deg/s)", Math.toDegrees(p.rw), p.topTurn * 0.75, p.topTurn * 1.16, "top turn rate");
        // The weight is ahead of the grip axle: m w^2 d pulls the robot forward while it spins, the motors hold it back with k = 2 kt ke eff / (R r^2) per m/s.
        p = fresh(); p.placeRobot(0, 1.2, 0); p.vbat = 12; p.rollRes = p.gearFr = p.stick = p.side = p.pull = p.drag = p.scrub = p.spin = 0; p.grip = 1; p.creep = 0.01; p.pwrL = -0.25; p.pwrR = 0.25; run(p, 3); double sv = 0, sw = 0; for (int i = 0; i < 300; i++) { p.step(); sv += p.vxAxle() * Math.cos(p.rh) + p.vyAxle() * Math.sin(p.rh); sw += p.rw; } sv /= 300; sw /= 300;
        double r = P.WHEEL_D / 2, k2 = 2 * p.kt * p.ke * P.DRIVE_EFF / p.ohm / (r * r), want = P.MASS * sw * sw * P.CG_X / k2; ok(String.format(Locale.US, "slow turn (%.0f deg/s), no friction: drifts forward (m/s)", Math.toDegrees(sw)), sv, want * 0.95, want * 1.05, "formula: m w^2 d / k");
        p = fresh(); p.placeRobot(-1.0, 1.2, Math.PI); p.vbat = 12; p.pwrL = p.pwrR = 1; run(p, 3); ok("full speed into the wall: front stops at the wall (mm inside)", (-Phys.HALF - (p.rx - (P.LENGTH - P.REAR))) * 1000, -8, 6, "does not go through");
        p = fresh(); p.placeRobot(0, 0, 0); p.vbat = 12; p.pwrL = p.pwrR = 1; run(p, 2); ok("full speed into the A-frame: stops there (x of the front, m)", p.rx + P.LENGTH - P.REAR, 0.590, 0.610, "base bar at 0.602");
        p = fresh(); for (int k = -1; k <= 1; k += 2) lone(p, false).at(-1.79, 1.2 + k * 0.10, Phys.POLLEN_R); p.placeRobot(-1.0, 1.2, Math.PI); p.vbat = 12; p.pwrL = p.pwrR = 0.3; run(p, 3);
        ok("2 balls in the open mouth, robot against the wall: roller axle to wall (mm)", (p.rx - P.ROLLER_X + Phys.HALF) * 1000, 50, 110, "the balls lie between them, not inside the robot");
        // ---- NECTAR does not fit: it stops at the axle at every speed, and Circle + back frees it ----
        double tn = P.TAKES_NECTAR; P.TAKES_NECTAR = 0; int taken = 0, under = 0, stuck = 0, all = 0;
        for (double sp = 0.4; sp < 1.7; sp += 0.4) for (double off = 0; off < 0.13; off += 0.06) {
            Sim.init(); P.TAKES_NECTAR = 0; for (Phys.Ball q : Sim.ph.balls) q.state = Phys.WAITING; Sim.mag.clear(); Phys.Ball q = Sim.ph.balls.get(40); q.at(-0.4, 1.2 + off, q.r); Sim.ph.placeRobot(-1.3, 1.2, 0); World.newOpMode(); all++;
            for (int i = 0; i < 9000; i++) { double v = Sim.ph.vxAxle(), u = i > 5700 && i < 7200 ? -0.4 : Sim.ph.rx > 0.45 || i > 4500 ? 0 : Phys.clamp((sp - v) * 2 + sp / 2.3, 1); World.m("intake").power = i < 5000 ? 1 : i < 5700 ? -1 : 0; World.m("stanga").power = -u; World.m("dreapta").power = u; Sim.powerStep(); Sim.rollerStep(); Sim.ph.step(); World.t += 0.001;
                double ax = (q.x - Sim.ph.rx) * Math.cos(Sim.ph.rh) + (q.y - Sim.ph.ry) * Math.sin(Sim.ph.rh) - P.ROLLER_X; if (i == 4900 && ax < 0) under++; if (i == 8900 && ax < 0.3) stuck++; }
            if (q.state == Phys.HELD) taken++;
        }
        ok("NECTAR taken by the intake (of " + all + " tries)", taken, 0, 0, "team: it cannot"); ok("... slipped under the axle", under, 0, 0, "91 mm ball, 81 mm gap"); ok("... still stuck after Circle + back", stuck, 0, 0, "the driver can get rid of it"); P.TAKES_NECTAR = tn;
        // ---- the balls at the walls: how the match starts ----
        double[][] go = {{-0.85, 0.91, Math.PI}, {-1.60, -0.85, -Math.PI / 2}}; int[] got = new int[2];
        for (int k = 0; k < 2; k++) { Sim.init(); for (Sim.Held q : Sim.mag) q.b.state = Phys.WAITING; Sim.mag.clear(); Sim.ph.placeRobot(go[k][0], go[k][1], go[k][2]); World.newOpMode(); World.m("intake").power = 1;
            for (int i = 0; i < 4000; i++) { World.m("stanga").power = -0.45; World.m("dreapta").power = 0.45; Sim.powerStep(); Sim.rollerStep(); Sim.ph.step(); World.t += 0.001; } got[k] = Sim.mag.size(); }
        ok("LOADING ZONE: POLLEN taken in one push", got[0], 4, 4, "a full load"); ok("GARDEN: POLLEN taken in one push", got[1], 3, 4, "the real robot takes all 4 (29 Dec)");
        // ---- the real robot's shot table: does the sim find the angle again? ----
        Sim.init(); double k0 = 0.0052; StringBuilder tb = new StringBuilder("# robot\n"); for (int d = 100; d <= 200; d += 25) tb.append(d).append(',').append(Math.round(Sim.speedFor(d, 66) / k0 * (1 + 0.004 * (d % 50 == 0 ? 1 : -1)))).append('\n');
        com.qualcomm.robotcore.util.ReadWriteFile.writeFile(Sim.table(), tb.toString()); Sim.solveShot(); ok("shot_table.csv of a 66 deg robot: angle found (deg)", Sim.shotAngle, 63, 69, "table with 0.4 % errors"); ok("... speed per tick/s (mm/s)", Sim.shotK * 1000, 5.1, 5.3, "5.2");
        Sim.makeTable(); boolean kept = Sim.kept().exists(); Sim.noTable(); String back = com.qualcomm.robotcore.util.ReadWriteFile.readFile(Sim.table()); ok("switch the sim table on and off: the robot's table is back", kept && back.equals(tb.toString()) ? 1 : 0, 1, 1, "same file"); Sim.table().delete();
        // ---- speed ----
        Sim.init(); long ns = System.nanoTime(); for (int i = 0; i < 20000; i++) { Sim.powerStep(); Sim.ph.step(); } double x = 20 / ((System.nanoTime() - ns) / 1e9); ok("speed: x real time with 56 balls", x, 4, 1e6, "1 = just enough");
        System.out.println(bad == 0 ? "ALL PASS" : bad + " FAILED"); if (bad > 0) System.exit(1);
    }
}
