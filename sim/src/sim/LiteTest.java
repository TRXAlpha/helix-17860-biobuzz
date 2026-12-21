package sim;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.firstinspires.ftc.teamcode.teleop.lite.TeleopLite;
import org.firstinspires.ftc.teamcode.teleop.lite.TeleopLiteBlue;
import org.firstinspires.ftc.teamcode.teleop.safe.TeleopSafeBlue;

import java.util.function.Supplier;

/** TELEOP SAFE vs TELEOP LITE on the simulated robot: tracking while driving, pot slip latch, shoot while moving. */
public class LiteTest {
    static final double LOOP = 0.020, DT = 0.001;
    static double TRUE_TOF_S = 0.25, TRUE_TOF_PER_M = 0.15;   // the "real" ball in the sim
    interface Script { void at(double t); }
    static int fails = 0;

    static double sumErr, maxErr, sumMiss, maxMiss; static int n, shots, lastShots;

    static void run(Supplier<OpMode> mk, double tEnd, double measureFrom, Script sc) {
        sumErr = maxErr = sumMiss = maxMiss = 0; n = shots = lastShots = 0;
        OpMode op = mk.get();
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
        double want = Math.atan2(World.HY - World.y, World.HX - World.x);
        double miss = Math.abs(Math.toDegrees(World.wrap(Math.atan2(uy, ux) - want)));
        sumMiss += miss; maxMiss = Math.max(maxMiss, miss); shots++;
    }

    static void physics() { for (int i = 0; i < LOOP / DT; i++) { World.step(DT); World.deliver(); } }
    static void place(double xCm, double yCm, double headDeg, double potV) {
        World.reset(); World.x = xCm * 10; World.y = yCm * 10; World.h = Math.toRadians(headDeg); World.potV = potV; }
    static void check(String what, boolean ok) { System.out.printf("      %s %s%n", ok ? "PASS" : "FAIL", what); if (!ok) fails++; }
    static String tl(String k) { String v = World.tele.last.get(k); return v == null ? "-" : v; }

    /** Arc drive around the CELL: forward + turn, with a direction change. */
    static void arc(double t) {
        World.pad.left_stick_y = (float) (t > 1.5 ? (t < 5 ? 0.6 : -0.6) : 0);
        World.pad.right_stick_x = (float) (t > 1.5 ? 0.35 * Math.sin(t * 1.3) : 0);
    }

    public static void main(String[] a) {
        com.qualcomm.robotcore.util.ReadWriteFile.FS.clear();

        System.out.println("=== 1. TRACKING WHILE DRIVING (arc drive, camera on). Mean / max turret error, deg ===");
        TeleopLite.SOTM = false;
        place(0, -150, 90, 0.663); run(TeleopSafeBlue::new, 9, 2, LiteTest::arc);
        double safeMean = sumErr / n, safeMax = maxErr;
        System.out.printf("   SAFE  mean %.2f  max %.2f%n", safeMean, safeMax);
        place(0, -150, 90, 0.663); run(TeleopLiteBlue::new, 9, 2, LiteTest::arc);
        System.out.printf("   LITE  mean %.2f  max %.2f%n", sumErr / n, maxErr);
        check("LITE tracks tighter than SAFE while driving", sumErr / n < safeMean);

        System.out.println("\n=== 1b. Same, stiff turret (friction 0.3) ===");
        place(0, -150, 90, 0.663); World.TURRET_FRIC = 0.3; run(TeleopSafeBlue::new, 9, 2, LiteTest::arc);
        safeMean = sumErr / n;
        System.out.printf("   SAFE  mean %.2f  max %.2f%n", safeMean, maxErr);
        place(0, -150, 90, 0.663); World.TURRET_FRIC = 0.3; run(TeleopLiteBlue::new, 9, 2, LiteTest::arc);
        System.out.printf("   LITE  mean %.2f  max %.2f%n", sumErr / n, maxErr);

        System.out.println("\n=== 2. SAFE: pot slips 0.08 V for 2 s, then reads right again. Does SAFE recover? ===");
        place(0, -150, 90 + 35, 0.663);
        run(TeleopSafeBlue::new, 15, 12, t -> World.POT_OFFSET = t > 2 && t < 4 ? 0.08 : 0);
        System.out.printf("   SAFE after 11 s of a good pot: SAFETY = %s | aim = %s%n", tl("SAFETY"), tl("Turret aim"));

        System.out.println("\n=== 3a. SHOOT WHILE MOVING: drive straight PAST the CELL (sideways to it) ===");
        for (int k = 0; k < 2; k++) {
            TeleopLite.SOTM = k == 1;
            place(-60, -150, 180, 1.03);
            run(TeleopLiteBlue::new, 5, 1.6, t -> { World.pad.triangle = t > 0.2 && t < 0.22; World.pad.left_stick_y = (float) (t > 1.0 ? -0.7 : 0); });
            System.out.printf("   LITE SOTM %-5s shots %2d  miss mean %.2f  max %.2f   speed %.0f mm/s%n", TeleopLite.SOTM, shots, shots > 0 ? sumMiss / shots : 0, maxMiss, Math.abs(World.v));
            if (k == 0) safeMean = sumMiss / Math.max(1, shots);
            else check("SOTM cuts the miss when driving past", shots > 0 && sumMiss / shots < safeMean / 2);
        }

        System.out.println("\n=== 3. SHOOT WHILE MOVING (auto-fire, arc drive). Ball miss angle at each shot, deg ===");
        for (int k = 0; k < 2; k++) {
            TeleopLite.SOTM = k == 1;
            place(0, -150, 90, 0.663);
            run(TeleopLiteBlue::new, 9, 2, t -> { World.pad.triangle = t > 0.2 && t < 0.22; arc(t); });
            System.out.printf("   LITE SOTM %-5s shots %2d  miss mean %.2f  max %.2f%n", TeleopLite.SOTM, shots, shots > 0 ? sumMiss / shots : 0, maxMiss);
            if (k == 0) safeMean = sumMiss / Math.max(1, shots);
            else check("SOTM cuts the miss on the arc", shots > 0 && sumMiss / shots < safeMean);
        }
        System.out.println("   flight time set 30 % wrong:");
        TeleopLite.TOF_S *= 1.3; TeleopLite.TOF_S_PER_M *= 1.3;
        place(0, -150, 90, 0.663);
        run(TeleopLiteBlue::new, 9, 2, t -> { World.pad.triangle = t > 0.2 && t < 0.22; arc(t); });
        System.out.printf("   LITE SOTM true  shots %2d  miss mean %.2f  max %.2f%n", shots, shots > 0 ? sumMiss / shots : 0, maxMiss);
        TeleopLite.TOF_S /= 1.3; TeleopLite.TOF_S_PER_M /= 1.3;

        System.out.println("\n=== 4. LITE standing still: auto-fire, CELL 35 deg right ===");
        TeleopLite.SOTM = true;
        place(0, -150, 90 + 35, 0.663);
        run(TeleopLiteBlue::new, 6, 0, t -> World.pad.triangle = t > 0.2 && t < 0.22);
        System.out.printf("   shots %d, miss max %.2f, screen SHOOT = %s%n", shots, maxMiss, tl("SHOOT"));
        check("standing still: shoots and hits (opening +/-8.5 deg)", shots >= 4 && maxMiss < 4);

        System.out.println("\n=== 5. LITE camera blocked after 1.5 s, drive + turn: odometry keeps the aim ===");
        TeleopLite.SOTM = false;
        place(0, -150, 90, 0.663);
        run(TeleopLiteBlue::new, 6, 4, t -> {
            World.CAMERA_BLOCKED = t > 1.5;
            World.pad.left_stick_y = (float) (t > 1.6 && t < 2.4 ? 0.6 : 0);
            World.pad.right_stick_x = (float) (t > 2.6 && t < 3.4 ? -0.4 : 0);
        });
        System.out.printf("   aim error after moving: max %.2f deg%n", maxErr);
        check("odometry aim holds within 4 deg", maxErr < 4);

        System.out.println(fails == 0 ? "\nALL PASS" : "\n" + fails + " FAIL");
    }
}
