package sim;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.firstinspires.ftc.teamcode.teleop.lite.TeleopLite;
import org.firstinspires.ftc.teamcode.teleop.lite.TeleopLiteBlue;
import org.firstinspires.ftc.teamcode.teleop.lite.TeleopLiteRed;
import org.firstinspires.ftc.teamcode.teleop.safe.TeleopSafeBlue;

import java.util.function.Supplier;

/** TELEOP SAFE vs TELEOP LITE on the simulated robot: tracking while driving, pot slip latch, shoot while moving. */
public class LiteTest {
    static final double LOOP = 0.020, DT = 0.001;
    static double TRUE_TOF_S = 0.25, TRUE_TOF_PER_M = 0.15;   // the "real" ball in the sim
    interface Script { void at(double t); }
    static int fails = 0;

    static double sumErr, maxErr, sumMiss, maxMiss; static int n, shots, lastShots;

    static OpMode op;                                         // the OpMode of the last run (tests read its state)
    static void run(Supplier<OpMode> mk, double tEnd, double measureFrom, Script sc) {
        sumErr = maxErr = sumMiss = maxMiss = 0; n = shots = lastShots = 0;
        op = mk.get();
        op.init();
        for (int i = 0; i < 25; i++) { op.init_loop(); physics(); }
        op.start();
        double t0 = World.t;
        while (World.t - t0 < tEnd) {
            double t = World.t - t0;
            sc.at(t);
            op.loop();
            physics();
            if (t >= measureFrom) { double e = Math.abs(World.aimErr()); sumErr += e; maxErr = Math.max(maxErr, e); n++; }
            if (World.shots > lastShots) { lastShots = World.shots; if (t >= measureFrom) shot(); }
        }
        op.stop();
    }

    /** Where the ball really goes: turret direction x ball speed + robot velocity. Miss = angle off the CELL. */
    static void shot() {
        double d = World.trueDistCm() / 100, vb = d * 1000 / (TRUE_TOF_S + TRUE_TOF_PER_M * d);
        double a = World.camHeading();
        double ux = vb * Math.cos(a) + World.v * Math.cos(World.h), uy = vb * Math.sin(a) + World.v * Math.sin(World.h);
        double want = Math.atan2(World.HY - World.py(), World.HX - World.px());
        double miss = Math.abs(Math.toDegrees(World.wrap(Math.atan2(uy, ux) - want)));
        sumMiss += miss; maxMiss = Math.max(maxMiss, miss); shots++;
    }

    static void physics() { for (int i = 0; i < LOOP / DT; i++) { World.step(DT); World.deliver(); } }
    static void place(double xCm, double yCm, double headDeg, double potV) {
        World.reset(); World.x = xCm * 10; World.y = yCm * 10; World.h = Math.toRadians(headDeg); World.potV = potV; World.PIVOT_FWD = TeleopLite.PIVOT_FWD_MM;
        // the turret from the match logs (sim/fit.sh + the 21 Dec logs): power to pot V/s 2.3-2.5, friction 0.08-0.13,
        // breakaway (stiction) median 0.19, delay + lag 50-60 ms. Not the old guess "friction 0.2 = SAFE's kS".
        World.TURRET_GAIN = 2.4; World.TURRET_FRIC = 0.1; World.TURRET_STATIC = 0.18; World.TURRET_TAU = 0.02; World.TURRET_DELAY = 0.03; }
    /** Pot volts for a turret angle (World's true pot model). */
    static double voltsFor(double deg) {
        double lo = 0.3, hi = 2.0;
        for (int i = 0; i < 60; i++) { double m = (lo + hi) / 2; if (World.turretDeg(m) > deg) lo = m; else hi = m; }
        return (lo + hi) / 2;
    }
    static void hive(boolean red, int up) { World.HIVE_X = red ? -324 : 324; World.AUD_TAG = red ? 34 : 38; World.FAR_TAG = red ? 30 : 42; World.OTHER_TAGS = new int[0]; World.hiveSet(up); }
    static double state(String f) { try { java.lang.reflect.Field x = TeleopLite.class.getDeclaredField(f); x.setAccessible(true); return ((Number) x.get(op)).doubleValue(); } catch (ReflectiveOperationException e) { throw new RuntimeException(e); } }
    /** A value of the turret (class Turret). */
    static double turret(String f) { try { java.lang.reflect.Field x = TeleopLite.class.getDeclaredField("turret"); x.setAccessible(true); Object t = x.get(op); java.lang.reflect.Field y = t.getClass().getDeclaredField(f); y.setAccessible(true); return ((Number) y.get(t)).doubleValue(); } catch (ReflectiveOperationException e) { throw new RuntimeException(e); } }
    static void set(Class<?> c, Object o, String f, double v) { try { java.lang.reflect.Field x = c.getDeclaredField(f); x.setAccessible(true); x.setDouble(o, v); } catch (ReflectiveOperationException e) { throw new RuntimeException(e); } }
    static double trimOf(String line) { return Double.parseDouble(line.trim().split(" ")[0]); }
    /** The robot app restarts: build 22 keeps the trim only in turret_trim.txt. file = delete that too. */
    static void forgetTrim(boolean file) { if (file) com.qualcomm.robotcore.util.ReadWriteFile.FS.remove("turret_trim.txt"); }
    static void check(String what, boolean ok) { System.out.printf("      %s %s%n", ok ? "PASS" : "FAIL", what); if (!ok) fails++; }
    static String tl(String k) { String v = World.tele.last.get(k); return v == null ? "-" : v; }

    /** Arc drive around the CELL: forward + turn, with a direction change. */
    static void arc(double t) {
        World.pad.left_stick_y = (float) (t > 1.5 ? (t < 5 ? 0.6 : -0.6) : 0);
        World.pad.right_stick_x = (float) (t > 1.5 ? 0.35 * Math.sin(t * 1.3) : 0);
    }

    public static void main(String[] a) {
        com.qualcomm.robotcore.util.ReadWriteFile.FS.clear();
        org.firstinspires.ftc.teamcode.teleop.lite.TeleopLite.SWAP_INTAKE_STAGIU = false;   // sim robot config is not swapped

        for (String k : System.getProperties().stringPropertyNames()) if (k.startsWith("set.")) try {   // -Dset.kP=0.02: try another value
            TeleopLite.class.getField(k.substring(4)).setDouble(null, Double.parseDouble(System.getProperty(k)));
        } catch (Exception e) { throw new RuntimeException(k, e); }
        System.out.println("=== 1. TRACKING WHILE DRIVING (arc drive, camera on). Mean / max turret error, deg ===");
        TeleopLite.SOTM = false;
        place(0, -150, 90, 0.750); run(TeleopSafeBlue::new, 9, 2, LiteTest::arc);
        double safeMean = sumErr / n, safeMax = maxErr;
        System.out.printf("   SAFE  mean %.2f  max %.2f%n", safeMean, safeMax);
        place(0, -150, 90, 0.750); run(TeleopLiteBlue::new, 9, 2, LiteTest::arc);
        System.out.printf("   LITE  mean %.2f  max %.2f%n", sumErr / n, maxErr);
        check("LITE tracks tighter than SAFE while driving", sumErr / n < safeMean);

        System.out.println("\n=== 1b. Same, stiff turret (friction 0.3) ===");
        place(0, -150, 90, 0.750); World.TURRET_FRIC = 0.3; run(TeleopSafeBlue::new, 9, 2, LiteTest::arc);
        safeMean = sumErr / n;
        System.out.printf("   SAFE  mean %.2f  max %.2f%n", safeMean, maxErr);
        place(0, -150, 90, 0.750); World.TURRET_FRIC = 0.3; run(TeleopLiteBlue::new, 9, 2, LiteTest::arc);
        System.out.printf("   LITE  mean %.2f  max %.2f%n", sumErr / n, maxErr);

        System.out.println("\n=== 1c. SNAP: locked on, then full stick: the robot turns ~60 deg in 0.3 s and stops. Time to within 2 deg and staying ===");
        // "jump": the old version of this test, 60 deg in 0.24 s and from 250 deg/s to 0 in ONE loop. No robot can, and a turret that keeps up
        // must then fly past (dead time + lag 60 ms = 15 deg). Build 21 was 15 deg late, so it showed no overshoot. Only for information.
        double safeSettle = 9;
        for (int k = 0; k < 6; k++) {
            boolean lite = k % 2 == 1, stiff = k == 2 || k == 3, jump = k > 3;
            place(0, -150, 90 + 20, 0.750); if (stiff) World.TURRET_FRIC = 0.3;
            final double[] settled = {-1}, over = {0}, signAt = {0}, end = {2.3};
            run(lite ? TeleopLiteBlue::new : TeleopSafeBlue::new, 4, 99, t -> {
                if (jump) { if (t >= 2 && t < 2 + 12 * LOOP - 1e-6) World.h += Math.toRadians(5); end[0] = 2 + 12 * LOOP; }
                else World.pad.right_stick_x = t >= 2 && t < 2.3 ? -1 : 0;
                if (t < 2) return;
                double e = Math.abs(World.aimErr());
                if (e < 2 && settled[0] < 0) settled[0] = t - 2; else if (e >= 2) settled[0] = -1;
                if (signAt[0] != 0) over[0] = Math.max(over[0], -signAt[0] * World.aimErr());
                if (signAt[0] == 0 && t >= end[0]) signAt[0] = Math.signum(World.aimErr());
            });
            System.out.printf("   %s %-11s settle %.2f s  overshoot %.1f deg%n", lite ? "LITE" : "SAFE", jump ? "jump" : stiff ? "stiff" : "normal", settled[0], over[0]);
            if (!lite && !stiff && !jump) safeSettle = settled[0] > 0 ? settled[0] : 9;
            if (lite && !stiff && !jump) check("LITE settles after a 60 deg turn faster than SAFE, in < 0.8 s, under 2.5 deg overshoot",
                    settled[0] > 0 && settled[0] < Math.min(0.8, safeSettle) && over[0] < 2.5);
        }

        System.out.println("\n=== 2. SAFE: pot slips 0.08 V for 2 s, then reads right again. Does SAFE recover? ===");
        place(0, -150, 90 + 35, 0.750);
        run(TeleopSafeBlue::new, 15, 12, t -> World.POT_OFFSET = t > 2 && t < 4 ? 0.08 : 0);
        System.out.printf("   SAFE after 11 s of a good pot: SAFETY = %s | aim = %s%n", tl("SAFETY"), tl("Turret aim"));

        System.out.println("\n=== 3a. SHOOT WHILE MOVING: drive straight PAST the CELL (sideways to it) ===");
        for (int k = 0; k < 2; k++) {
            TeleopLite.SOTM = k == 1;
            place(-60, -150, 180, 1.1);
            run(TeleopLiteBlue::new, 5, 1.6, t -> { World.pad.triangle = t > 0.2 && t < 0.22; World.pad.left_stick_y = (float) (t > 1.0 ? -0.7 : 0); });
            System.out.printf("   LITE SOTM %-5s shots %2d  miss mean %.2f  max %.2f   speed %.0f mm/s%n", TeleopLite.SOTM, shots, shots > 0 ? sumMiss / shots : 0, maxMiss, Math.abs(World.v));
            if (k == 0) safeMean = sumMiss / Math.max(1, shots);
            else check("SOTM cuts the miss when driving past", shots > 0 && sumMiss / shots < safeMean / 2);
        }

        System.out.println("\n=== 3. SHOOT WHILE MOVING (auto-fire, arc drive). Ball miss angle at each shot, deg ===");
        for (int k = 0; k < 2; k++) {
            TeleopLite.SOTM = k == 1;
            place(0, -150, 90, 0.750);
            run(TeleopLiteBlue::new, 9, 2, t -> { World.pad.triangle = t > 0.2 && t < 0.22; arc(t); });
            System.out.printf("   LITE SOTM %-5s shots %2d  miss mean %.2f  max %.2f%n", TeleopLite.SOTM, shots, shots > 0 ? sumMiss / shots : 0, maxMiss);
            if (k == 0) safeMean = sumMiss / Math.max(1, shots);
            else check("SOTM cuts the miss on the arc", shots > 0 && sumMiss / shots < safeMean);
        }
        System.out.println("   flight time set 30 % wrong:");
        TeleopLite.TOF_S *= 1.3; TeleopLite.TOF_S_PER_M *= 1.3;
        place(0, -150, 90, 0.750);
        run(TeleopLiteBlue::new, 9, 2, t -> { World.pad.triangle = t > 0.2 && t < 0.22; arc(t); });
        System.out.printf("   LITE SOTM true  shots %2d  miss mean %.2f  max %.2f%n", shots, shots > 0 ? sumMiss / shots : 0, maxMiss);
        TeleopLite.TOF_S /= 1.3; TeleopLite.TOF_S_PER_M /= 1.3;

        System.out.println("\n=== 4. LITE standing still: auto-fire, CELL 35 deg right ===");
        TeleopLite.SOTM = true;
        place(0, -150, 90 + 35, 0.750);
        run(TeleopLiteBlue::new, 6, 0, t -> World.pad.triangle = t > 0.2 && t < 0.22);
        System.out.printf("   shots %d, miss max %.2f, screen SHOOT = %s%n", shots, maxMiss, tl("SHOOT"));
        check("standing still: shoots and hits (opening +/-8.5 deg)", shots >= 4 && maxMiss < 4);

        System.out.println("\n=== 5. LITE camera blocked after 1.5 s, drive + turn: odometry keeps the aim ===");
        TeleopLite.SOTM = false;
        place(0, -150, 90, 0.750);
        run(TeleopLiteBlue::new, 6, 4, t -> {
            World.CAMERA_BLOCKED = t > 1.5;
            World.pad.left_stick_y = (float) (t > 1.6 && t < 2.4 ? 0.6 : 0);
            World.pad.right_stick_x = (float) (t > 2.6 && t < 3.4 ? -0.4 : 0);
        });
        System.out.printf("   aim error after moving: max %.2f deg%n", maxErr);
        check("odometry aim holds within 4 deg", maxErr < 4);

        System.out.println("\n=== 6. LITE jammed turret: motor must rest, not push full power all the time ===");
        place(0, -150, 90 + 40, 0.750);
        final int[] hi = {0}, all = {0};
        run(TeleopLiteBlue::new, 5, 99, t -> {
            World.TURRET_JAMMED = t > 0.5;
            if (t > 1.5) { all[0]++; if (Math.abs(World.m("turret").power) > 0.5) hi[0]++; }
        });
        System.out.printf("   high power in %d %% of loops, screen: %s%n", 100 * hi[0] / all[0], tl("Turret"));
        check("jammed: high power under 70 % of the time, STUCK shown", hi[0] < 0.7 * all[0] && tl("Turret").toLowerCase().contains("stuck"));

        System.out.println("\n=== 7. SCAN: camera blocked (no CELL yet), sticky turret. It must sweep its range ===");
        for (double fr : new double[]{0.08, 0.25, 0.35}) {
            place(0, -150, 90, 1.1); World.TURRET_FRIC = fr;
            final double[] lo = {9}, top = {-9};
            run(TeleopLiteBlue::new, 12, 0, t -> { World.CAMERA_BLOCKED = true; lo[0] = Math.min(lo[0], World.potV); top[0] = Math.max(top[0], World.potV); });
            System.out.printf("   friction %.2f: pot swept %.2f .. %.2f V (limits 0.50 .. 1.75)%n", fr, lo[0], top[0]);
            check("scan reaches both ends (friction " + fr + ")", lo[0] < 0.60 && top[0] > 1.65);
        }

        System.out.println("\n=== 8. HARD GUARDS: the turret must never run away ===");
        String[] cases = {"pot unplugged (reads 0 V)", "pot reads 3.3 V", "motor wired backwards", "jammed for good"};
        for (int k = 0; k < 4; k++) {
            {
                place(0, -150, 90 + 40, 1.1);
                final int kk = k; final double[] slam = {0}, full = {0};
                run(TeleopLiteBlue::new, 8, 99, t -> {
                    if (kk == 0) World.POT_MODE = 2;
                    if (kk == 1) World.POT_OFFSET = 3.3 - World.potV + 0 * t;
                    if (kk == 2) World.TURRET_BACKWARDS = true;
                    if (kk == 3) World.TURRET_JAMMED = t > 0.15;       // before it is on target
                    if ((kk == 3 || t > 2) && Math.abs(World.m("turret").power) > 0.5) full[0] += 0.02;   // jam: all of it
                    if (World.potV <= World.STOP_LO + 0.001 || World.potV >= World.STOP_HI - 0.001) slam[0] += 0.02;   // s on a hard stop
                });
                System.out.printf("   %-26s high power after 2 s: %.2f s, on a hard stop: %.2f s | %s%n",
                        cases[k], full[0], slam[0], tl("TURRET"));
                if (k < 3) check(cases[k] + ": under 0.5 s of high power after 2 s, under 0.5 s on a hard stop",
                        full[0] < 0.5 && slam[0] < 0.5);
                else check("jammed: OFF, under 2.5 s of high power in all",
                        full[0] < 2.5 && tl("TURRET").startsWith("OFF: stuck"));
            }
        }

        System.out.println("\n=== 9. NO FALSE ALARMS: a pot that SAFE drives fine must not turn LITE's turret OFF ===");
        String[] ok = {"noisy pot (10 mV)", "pot glitches (8 % of loops)", "pot reads +0.12 V (slipped gear)", "glitches + noise + arc drive"};
        for (int k = 0; k < 4; k++) {
            final int kk = k;
            Script sc = t -> {
                if (kk == 0) World.POT_NOISE = 0.01;
                if (kk == 1 || kk == 3) { World.POT_MODE = 1; World.POT_NOISE = 0.006; }
                if (kk == 2) World.POT_OFFSET = 0.12;
                if (kk == 3) arc(t);
            };
            place(0, -150, 90, 1.1); run(TeleopSafeBlue::new, 10, 3, sc);
            double safeE = sumErr / n;
            place(0, -150, 90, 1.1); run(TeleopLiteBlue::new, 10, 3, sc);
            System.out.printf("   %-34s mean error SAFE %.1f  LITE %.1f deg | %s%n", ok[k], safeE, sumErr / n, tl("TURRET"));
            check(ok[k] + ": LITE stays ON and aims (mean error under 4 deg)", !tl("TURRET").startsWith("OFF") && sumErr / n < 4);
        }
        place(0, -150, 90, World.STOP_HI);                         // on the hard stop, pot gear slipped: reads 1.95 V
        final boolean[] warned = {false};
        run(TeleopLiteBlue::new, 6, 99, t -> { World.POT_OFFSET = 0.11; warned[0] |= tl("Turret").contains("OUTSIDE"); });
        System.out.printf("   %-34s pot now %.2f V (true) | %s | %s%n", "starts on a stop, reads 1.95 V", World.potV, tl("TURRET"), tl("Turret"));
        check("pot reads outside the hard stops: LITE stays ON, warns, drives back inside",
                !tl("TURRET").startsWith("OFF") && World.potV < 1.7 && warned[0]);

        System.out.println("\n=== 10. NO WIGGLE: standing still on target, sticky turret, noisy pot ===");
        for (double[] sn : new double[][]{{0.18, 0.003}, {0.18, 0.006}, {0.25, 0.003}, {0.25, 0.006}, {0.3, 0.003}}) {   // logs: median 0.19, p75 0.25
            double stick = sn[0], noise = sn[1];
            place(0, -150, 110, 0.9);
            final double[] flips = {0}, lastS = {0};
            run(TeleopLiteBlue::new, 8, 3, t -> {
                World.TURRET_STATIC = stick; World.POT_NOISE = noise;
                if (t < 3) return;
                double p = World.m("turret").power, sg = Math.abs(p) < 0.05 ? 0 : Math.signum(p);
                if (sg != 0 && lastS[0] != 0 && sg != lastS[0]) flips[0]++;
                if (sg != 0) lastS[0] = sg;
            });
            System.out.printf("   stiction %.2f, pot noise %.0f mV: power flips %.1f /s, mean aim error %.2f deg%n", stick, noise * 1000, flips[0] / 5, sumErr / n);
            if (stick < 0.3) check("no wiggle (under 1 power flip per second) and on target (under 2 deg)", flips[0] / 5 < 1 && sumErr / n < 2);
            else System.out.println("      (info: stiffer than 3 in 4 of the logged starts; kI creeps it in)");
        }

        System.out.println("\n=== 11. FLYWHEEL: noisy encoder (10 tps), 50 ms speed lag, KV 4 % off. Must be READY most of the time ===");
        for (double kvErr : new double[]{-0.04, 0, 0.04}) {
            World.reset(); World.FLY_NOISE = 10; World.FLY_LAG = 0.05;
            double ks = org.firstinspires.ftc.teamcode.Calib.KS, kv = org.firstinspires.ftc.teamcode.Calib.KV;
            org.firstinspires.ftc.teamcode.Calib.KV = kv * (1 + kvErr);
            org.firstinspires.ftc.teamcode.Flywheel fw = new org.firstinspires.ftc.teamcode.Flywheel(new com.qualcomm.robotcore.hardware.HardwareMap());
            fw.setTarget(1120); fw.setOn(true);
            double over = 0, ready = 0, k = 0;
            for (double t = 0; t < 5; t += LOOP) {
                fw.update(World.vbat); physics();
                over = Math.max(over, World.fly / 1120 - 1);
                if (t > 2) { k++; if (fw.isAtSpeed()) ready++; }
            }
            org.firstinspires.ftc.teamcode.Calib.KV = kv; org.firstinspires.ftc.teamcode.Calib.KS = ks;
            System.out.printf("   KV %+3.0f %%: spin-up overshoot %.1f %%, READY %.0f %% of the time after 2 s%n", kvErr * 100, over * 100, 100 * ready / k);
            check("flywheel READY over 70 % of the time, overshoot under 3 %", ready / k > 0.7 && over < 0.03);
        }

        System.out.println("\n=== 12. BAD CAMERA FRAMES: 15 % of frames wrong (6 deg, 25 % range), standing still. The TARGET must not jump ===");
        int jumps = 0;
        for (long seed = 1; seed <= 4; seed++) {
            place(0, -150, 110, 0.9); World.rnd = new java.util.Random(seed);
            final double[] last = {Double.NaN}; final int[] jm = {0};
            run(TeleopLiteBlue::new, 8, 3, t -> {
                World.BAD_FRAMES = 0.15;
                if (t < 3) return;
                String v = tl("Turret"); int ia = v.indexOf("-> ");
                if (ia < 0) return;
                double tg = Double.parseDouble(v.substring(ia + 3, v.indexOf(" deg")).trim());
                if (!Double.isNaN(last[0]) && Math.abs(tg - last[0]) > 1) jm[0]++;
                last[0] = tg;
            });
            jumps += jm[0];
        }
        System.out.printf("   target jumps over 1 deg in 4 x 5 s: %d (build 21, seed 1: 60 with single pictures, 8 with its median)%n", jumps);
        check("bad frames: target jumps under a quarter of what single pictures give (60)", jumps * 4 < 60);

        System.out.println("\n=== 13. ODOMETRY FROZEN while driving: must be shown on the screen ===");
        place(0, -150, 90, 0.750);
        run(TeleopLiteBlue::new, 5, 99, t -> { World.ODO_FROZEN = t > 2; World.pad.left_stick_y = (float) (t > 1 ? -0.5 : 0); });
        World.pad.left_stick_y = 0;
        System.out.printf("   screen Robot: %s%n", tl("Robot"));
        check("frozen odometry shown", tl("Robot").contains("FROZEN"));

        System.out.println("\n=== 14. CELL IN THE DEAD ZONE, near its middle, wobbling +/-20 deg. The turret must NOT slam end to end ===");
        try {
            TeleopLite op = new TeleopLiteBlue();
            java.lang.reflect.Method rm = TeleopLite.class.getDeclaredMethod("reachable", double.class); rm.setAccessible(true);
            World.reset(); op.init(); LiteTest.op = op;
            java.lang.reflect.Field ft = TeleopLite.class.getDeclaredField("turret"); ft.setAccessible(true); Object tur = ft.get(op);
            java.lang.reflect.Field fdeg = tur.getClass().getDeclaredField("deg"); fdeg.setAccessible(true);
            double dLo = turret("min"), dHi = turret("max"), mid = dHi + (360 - (dHi - dLo)) / 2;
            fdeg.set(tur, dHi);
            int slams = 0;
            for (int i = 0; i < 200; i++) {
                double want = org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.normalizeDegrees(mid + 20 * Math.sin(i * 0.3));
                double tg = (double) rm.invoke(op, want), d = (double) fdeg.get(tur);
                if (Math.abs(tg - d) > 150) slams++;
                fdeg.set(tur, tg);                                  // turret gets there
            }
            fdeg.set(tur, dHi);
            double far = (double) rm.invoke(op, org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.normalizeDegrees(dLo - 5));
            System.out.printf("   end-to-end slams in 200 wobbles: %d | CELL 5 deg past the other end -> target %.1f%n", slams, far);
            check("no slams while wobbling at the middle, but goes to the other end when the CELL is clearly there", slams == 0 && Math.abs(far - dLo) < 0.1);
        } catch (ReflectiveOperationException e) { throw new RuntimeException(e); }

        System.out.println("\n=== 15. NO SHAKE standing still (log 15:41: +/-10 deg at 2 Hz). Turret with the logs' delay + stiction ===");
        // robot still, CELL 16.7 deg left, turret starts at 31 deg (as in the log). Worst logged turret: low friction, 40 ms delay.
        for (int k = 0; k < 2; k++) {
            place(0, -150, 90 - 16.7, voltsFor(31));
            if (k > 0) { World.TURRET_GAIN = 2.3; World.TURRET_FRIC = 0.08; World.TURRET_TAU = 0.014; World.TURRET_DELAY = 0.04; }
            final double[] lastS = {0}, flips = {0}, sum = {0}, cnt = {0}, worst = {0};
            run(TeleopLiteBlue::new, 4, 99, t -> {
                if (t < 1) return;
                double e = Math.abs(World.aimErr()), p = World.m("turret").power, sg = Math.abs(p) < 0.3 ? 0 : Math.signum(p);
                sum[0] += e; cnt[0]++; worst[0] = Math.max(worst[0], e);
                if (sg != 0 && lastS[0] != 0 && sg != lastS[0]) flips[0]++;
                if (sg != 0) lastS[0] = sg;
            });
            System.out.printf("   %-32s: mean error %.2f deg, max %.2f, big power reversals %.1f /s%n",
                    k == 0 ? "sim turret (logs' average)" : "worst logged turret", sum[0] / cnt[0], worst[0], flips[0] / 3);
            check("still and on target: mean under 1.5 deg, max under 4 deg, under 1 reversal per second",
                    sum[0] / cnt[0] < 1.5 && worst[0] < 4 && flips[0] / 3 < 1);
        }

        System.out.println("\n=== 16. SMALL POT SPIKES near the back (0.05-0.15 V, 2 % of loops; logs: 0.02-3 V, ~1 per 10 s) ===");
        for (int k = 0; k < 2; k++) {
            place(0, -150, 90 + 155, 1.4);                       // CELL 155 deg right: turret near the back (~1.5 V)
            final int kk = k; final double[] kicks = {0}, lastP = {0};
            run(TeleopLiteBlue::new, 8, 3, t -> {
                World.POT_MODE = kk == 1 ? 3 : 0;
                double p = World.m("turret").power;
                if (t > 3 && Math.abs(p - lastP[0]) > 0.25) kicks[0]++;   // a sudden power jump = the turret jerks
                lastP[0] = p;
            });
            System.out.printf("   %-10s mean error %.2f deg, max %.2f, turret power jumps (> 0.25 in a loop) %.0f in 5 s%n",
                    k == 1 ? "spikes" : "clean pot", sumErr / n, maxErr, kicks[0]);
            if (k == 1) check("spikes thrown out: no power jumps, mean error under 1.5 deg", kicks[0] == 0 && sumErr / n < 1.5);
        }

        System.out.println("\n=== 17. SWING TO THE END STOP: CELL jumps into the dead zone, target = the 1.75 V end ===");
        // robot turned 205 deg in 0.3 s: CELL behind, just past the low-angle end -> full-speed swing of ~200 deg to the end.
        // FAST: 3.0 V/s (logs: up to 2.9 V/s at the back): no real reading may be thrown out as a spike.
        // No slam into the 1.84 V hard stop (logs 13:36-13:48: it coasted to 1.83 V).
        for (int k = 0; k < 2; k++) {
            boolean fast = k == 1;
            place(0, -150, 90, 0.750);
            if (fast) World.TURRET_GAIN = 3.0;
            final double[] top = {0}, onStop = {0}, rejected = {0}; final boolean[] jumped = {false};
            run(TeleopLiteBlue::new, 5, 99, t -> {
                if (t >= 2 && t < 2 + 16 * LOOP - 1e-6) World.h += Math.toRadians(205 / 16.0);
                if (t < 2) return;
                top[0] = Math.max(top[0], World.potV);
                if (World.potV >= World.STOP_HI - 0.001) onStop[0] += LOOP;
                if (turret("bad") > 0) rejected[0]++;
            });
            System.out.printf("   %-11s pot max %.3f V (hard stop %.2f), on the stop %.2f s, readings thrown out %.0f | %s%n",
                    fast ? "FAST turret" : "sim turret", top[0], World.STOP_HI, onStop[0], rejected[0], tl("Turret"));
            check((fast ? "fast" : "normal") + " swing: no real pot reading thrown out, pot stays under " + (World.STOP_HI - 0.02) + " V",
                    rejected[0] == 0 && top[0] < World.STOP_HI - 0.02 && onStop[0] == 0);
        }

        System.out.println("\n=== 18. POT DIES WHILE SHOOTING (auto-fire, standing still): no shot without a turret angle ===");
        // it dies at 5 times 70 ms apart (a shot every ~0.35 s: one of them lands right after a shot was due)
        String[] dead = {"pot OK (control)", "pot reads 0 V", "pot reads 3.3 V"};
        for (int k = 0; k < 3; k++) {
            int blind = 0;
            for (int ph = 0; ph < 5; ph++) {
                final int kk = k; final double tDie = 3 + 0.07 * ph;
                place(0, -150, 90 + 35, 0.750);
                run(TeleopLiteBlue::new, tDie + 1, tDie + 0.04, t -> {     // shots counted from 2 loops after it dies
                    World.pad.triangle = t > 0.2 && t < 0.22;
                    if (t >= tDie && kk == 1) World.POT_MODE = 2;
                    if (t >= tDie && kk == 2) World.POT_OFFSET = 3.3 - World.potV;
                });
                blind += shots;
            }
            System.out.printf("   %-17s shots in the 1 s after it died, 5 runs: %d | %s%n", dead[k], blind, tl("TURRET"));
            check(dead[k] + (k == 0 ? ": still shoots" : ": no shots"), k == 0 ? blind > 0 : blind == 0);
        }

        System.out.println("\n=== 18b. FIXED SPOT = TOGGLE: right, right again = AIM; right, left = LEFT; touchpad = AIM ===");
        place(0, -150, 90 + 20, 0.750);
        final String[] at = new String[6];
        run(TeleopLiteBlue::new, 7, 99, t -> {
            World.pad.dpad_right = t > 1 && t < 1.2 || t > 2 && t < 2.2 || t > 3 && t < 3.2;
            World.pad.dpad_left = t > 4 && t < 4.2;
            World.pad.touchpad = t > 5 && t < 5.2;
            for (int i = 0; i < 6; i++) if (Math.abs(t - i - 0.9) < 0.011) at[i] = tl("TURRET");
        });
        System.out.println("   " + String.join(" | ", at));
        check("toggle", at[0].startsWith("AIM") && at[1].contains("RIGHT") && at[2].startsWith("AIM") && at[3].contains("RIGHT") && at[4].contains("LEFT") && at[5].startsWith("AIM"));

        System.out.println("\n=== 18c. STICKY TURRET (29 Dec: it stood 3-10 deg off and did not push). Standing robot, target jumps ===");
        for (double fr : new double[]{0.30, 0.45, 0.55}) {
            double off = 0, m = 0; boolean rest = false;
            for (int k = 0; k < 6; k++) {
                place(0, -150, 90 + 15 * (k - 2.5), 1.1); World.TURRET_FRIC = 0.12; World.TURRET_STATIC = fr;
                final double[] o = {0, 0}; final boolean[] re = {false};
                run(TeleopLiteBlue::new, 5, 99, t -> { if (t > 1.5) { o[1]++; if (Math.abs(World.aimErr()) > 2.5) o[0]++; if (tl("TURRET").startsWith("OFF")) re[0] = true; } });
                off += o[0]; m += o[1]; rest |= re[0];
            }
            System.out.printf("   breaks loose at %.2f: more than 2.5 deg off %.0f %% of the time, OFF shown: %s%n", fr, 100 * off / m, rest);
            check("sticky turret " + fr + ": gets there, no false OFF", off < 0.1 * m && !rest);
        }

        System.out.println("\n=== 19. PINPOINT BAD READS (logs: X, Y or heading garbage for one loop; here 3 % of loops) ===");
        final double[] clean19 = {0};
        for (int k = 0; k < 2; k++) {
            place(0, -150, 90 + 20, 0.750);
            if (k == 1) World.ODO_GLITCH = 0.03;
            final double[] lastP = {0}, kicks = {0};
            run(TeleopLiteBlue::new, 9, 2, t -> {
                arc(t);
                double p = World.m("turret").power;
                if (t > 2 && Math.abs(p - lastP[0]) > 0.35) kicks[0]++;
                lastP[0] = p;
            });
            System.out.printf("   %-10s mean error %.2f deg, max %.2f, turret power jumps (> 0.35 in a loop) %.0f in 7 s%n", k == 1 ? "bad reads" : "clean", sumErr / n, maxErr, kicks[0]);
            if (k == 0) clean19[0] = kicks[0]; else check("bad reads thrown out: no more kicks than without them, mean error under 2.5 deg", kicks[0] <= clean19[0] + 1 && sumErr / n < 2.5);
        }

        System.out.println("\n=== 20. POT GEAR SLIPPED 25 deg (the 21 Dec logs). The code must learn it while driving ===");
        double[] err20 = new double[2]; double memory;
        try { java.lang.reflect.Field f = TeleopLite.class.getDeclaredField("TRIM_MEMORY"); f.setAccessible(true); memory = f.getDouble(null); } catch (ReflectiveOperationException e) { throw new RuntimeException(e); }
        for (int k = 0; k < 2; k++) {
            set(TeleopLite.class, null, "TRIM_MEMORY", k == 1 ? memory : 0);         // 0 = learns nothing
            place(0, -170, 90 + 30, 1.0); World.TURRET_SLIP = -25;
            run(TeleopLiteBlue::new, 24, 14, t -> {                  // forward and back past the CELL, turning a little
                World.pad.left_stick_y = (float) (t > 1 ? (t % 4 < 2 ? 0.6 : -0.6) : 0);
                World.pad.right_stick_x = (float) (t > 1 ? 0.25 * Math.sin(t * 1.3) : 0);
            });
            err20[k] = sumErr / n;
            System.out.printf("   learn trim %-5s mean error %.2f deg, max %.2f | trim %s%n", k == 1, err20[k], maxErr, tl("Turret trim"));
        }
        check("trim learned within 6 deg, error clearly smaller, warning shown", Math.abs(Double.parseDouble(tl("Turret trim").split(" ")[0]) + 25) < 6
                && err20[1] < 0.7 * err20[0] && tl("Turret trim").contains("CALIBRATION"));
        place(0, -170, 90 + 30, 1.0);                                 // same drive, good pot: the old trim must go away
        run(TeleopLiteBlue::new, 24, 14, t -> { World.pad.left_stick_y = (float) (t > 1 ? (t % 4 < 2 ? 0.6 : -0.6) : 0); });
        System.out.printf("   pot fixed again: mean error %.2f deg | trim %s%n", sumErr / n, tl("Turret trim"));
        check("good pot: trim back under 5 deg", Math.abs(Double.parseDouble(tl("Turret trim").split(" ")[0])) < 5);

        System.out.println("\n=== 21. STARING AT NOTHING (logs: up to 69 s): the CELL point is wrong, no tags in sight ===");
        place(0, -150, 90 + 20, 0.750);
        final boolean[] moved = {false};
        run(TeleopLiteBlue::new, 12, 11, t -> { if (t > 2 && !moved[0]) { moved[0] = true; World.HX = 2000; World.HY = -1500; World.ROW = -Math.PI / 2; } });   // CELL now far right, its tags toward us
        World.ROW = 0;
        System.out.printf("   9 s later: aim error %.2f deg | %s%n", sumErr / n, tl("TURRET"));
        check("it searched and found the CELL again", sumErr / n < 3);

        System.out.println("\n=== 22. THE REAL HIVE: tags under both CELLS. It must aim at the RAISED one (build 19: the first ID in its list) ===");
        TeleopLite.SOTM = true;
        for (int k = 0; k < 4; k++) {
            boolean red = k < 2; int up = k % 2 == 0 ? -1 : 1; int bad = 0; double worst = 0;
            for (int sp = 0; sp < 5; sp++) {                         // 5 spots on the open side, straight and from the sides
                place((red ? -32.4 : 32.4) + (sp - 2) * 50, up * (Math.abs(sp - 2) == 2 ? 110 : 145), up < 0 ? 100 : -80, 0.9);
                hive(red, up);
                run(red ? TeleopLiteRed::new : TeleopLiteBlue::new, 8, 6, t -> {});
                worst = Math.max(worst, maxErr); if ((int) state("cellBase") != World.FIRST_TAG) bad++;
            }
            System.out.printf("   %s, %s CELL up: wrong CELL at %d of 5 spots, worst aim error %.2f deg%n", red ? "RED " : "BLUE", up < 0 ? "audience" : "far     ", bad, worst);
            check((red ? "RED" : "BLUE") + " aims at the raised CELL from all 5 spots, within 3 deg", bad == 0 && worst < 3);
        }

        System.out.println("\n=== 23. THE HIVE TIPS and we drive round it. The other CELL must be the target when we get there ===");
        TeleopLite.SOTM = false;                                      // (it aims ahead of the CELL while we drive: not an error)
        for (int k = 0; k < 2; k++) {
            place(32.4 - 100, -130, 90, 1.1); hive(false, -1);         // CELL to our right: the turret can reach it all the way
            final double[] on = {-1}, there = {-1}; final boolean[] tip = {false}; final int kk = k;
            run(TeleopLiteBlue::new, 12, 10, t -> {
                World.SEE_LOWERED = kk == 0;
                if (t > 3 && !tip[0]) { tip[0] = true; World.hiveTip(); }
                World.pad.left_stick_y = (float) (t > 4.5 && World.y < 1200 ? -0.7 : 0);
                if (there[0] < 0 && World.y > 500) there[0] = t;
                if (there[0] > 0 && t > there[0] && on[0] < 0 && Math.abs(World.aimErr()) < 3) on[0] = t;
            });
            System.out.printf("   lowered tags %s: on the new CELL %.2f s after we pass the frame, at the end %.2f deg off, cell %.0f (should be %d)%n", k == 0 ? "seen    " : "not seen", on[0] - there[0], maxErr, state("cellBase"), World.FIRST_TAG);
            check("new CELL within 1 s, under 3 deg at the end", on[0] > 0 && on[0] - there[0] < 1 && maxErr < 3 && (int) state("cellBase") == World.FIRST_TAG);
        }

        TeleopLite.SOTM = true;
        System.out.println("\n=== 24. R2 WITHOUT A CELL: the turret sweeps, a ball would go anywhere ===");
        for (int k = 0; k < 2; k++) {
            place(0, -150, 90, 1.1); final int kk = k;
            run(TeleopLiteBlue::new, 6, 1, t -> { World.CAMERA_BLOCKED = true; World.pad.right_trigger = 1; World.pad.left_trigger = kk; });
            System.out.printf("   %-28s shots in 5 s: %d | %s%n", k == 0 ? "R2, camera sees nothing" : "R2 + L2 (shoot anyway)", shots, tl("SHOOT"));
            check(k == 0 ? "no blind shots" : "L2 still shoots", k == 0 ? shots == 0 : shots > 5);
        }

        System.out.println("\n=== 25. CAMERA DIES while aimed: the odometry keeps the aim and R2 still shoots. Dead from the start: FIXED works ===");
        place(0, -150, 90 + 20, 0.750);
        run(TeleopLiteBlue::new, 8, 4, t -> { World.CAMERA_DEAD = t > 2; World.pad.right_trigger = t > 3.5 ? 1 : 0; });
        System.out.printf("   dies after 2 s: %d shots in 4 s, worst miss %.2f deg | %s%n", shots, maxMiss, tl("SHOOT"));
        check("camera died: R2 shoots on the odometry aim, under 4 deg", shots > 5 && maxMiss < 4);
        place(0, -150, 90, 1.1);
        run(TeleopLiteBlue::new, 8, 4, t -> { World.CAMERA_DEAD = true; World.pad.touchpad = t > 2 && t < 2.05; World.pad.right_trigger = t > 3 ? 1 : 0; });
        System.out.printf("   dead from the start, Touchpad = FIXED FRONT: %d shots in 4 s | %s%n", shots, tl("TURRET"));
        check("no camera at all: FIXED + R2 shoots", shots > 5);
        place(0, -150, 90, 1.1); run(TeleopLiteBlue::new, 4, 1, t -> World.CAMERA_DEAD = true);
        check("no camera: the screen says so (" + tl("SHOOT") + ")", tl("SHOOT").contains("NO CAMERA"));

        System.out.println("\n=== 26. SLIPPED GEAR, NEXT RUN: the learned error comes back after a robot restart, the fixed spots use it ===");
        forgetTrim(true);
        place(0, -170, 90 + 30, 1.0); World.TURRET_SLIP = -25;
        run(TeleopLiteBlue::new, 24, 14, t -> { World.pad.left_stick_y = (float) (t > 1 ? (t % 4 < 2 ? 0.6 : -0.6) : 0); World.pad.right_stick_x = (float) (t > 1 ? 0.25 * Math.sin(t * 1.3) : 0); });
        double learned = trimOf(tl("Turret trim"));
        forgetTrim(false);                                          // app restarted: only the file is left
        place(0, -150, 90, 1.1); World.TURRET_SLIP = -25;
        run(TeleopLiteBlue::new, 4, 3, t -> { World.CAMERA_BLOCKED = true; World.pad.touchpad = t > 0.5 && t < 0.55; });
        double front = Math.toDegrees(World.wrap(World.camHeading() - World.h));
        System.out.printf("   learned %+.1f deg (true -25), after the restart %+.1f, FIXED FRONT really points %.1f deg from the front%n", learned, trimOf(tl("Turret trim")), front);
        check("trim survives the restart, FRONT within 7 deg (without it: 25)", Math.abs(trimOf(tl("Turret trim")) - learned) < 0.5 && Math.abs(front) < 7);
        forgetTrim(false); org.firstinspires.ftc.teamcode.Calib.V_FRONT += 0.01;   // turret calibrated again
        place(0, -150, 90, 1.1); run(TeleopLiteBlue::new, 1, 0, t -> World.CAMERA_BLOCKED = true);
        org.firstinspires.ftc.teamcode.Calib.V_FRONT -= 0.01;
        check("a new calibration starts from 0 (" + tl("Turret trim").trim() + ")", Math.abs(trimOf(tl("Turret trim"))) < 0.05);
        forgetTrim(true);

        System.out.println(fails == 0 ? "\nALL PASS" : "\n" + fails + " FAIL");
    }
}
