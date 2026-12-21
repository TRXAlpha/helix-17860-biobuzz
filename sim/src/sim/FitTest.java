package sim;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.firstinspires.ftc.teamcode.MatchLog;
import org.firstinspires.ftc.teamcode.teleop.lite.TeleopLiteBlue;

import java.util.*;

/**
 * Proves the log -> fit -> replay chain: a "mystery robot" (motors unlike the sim defaults) plays 40 s with the
 * real teleop + MatchLog. Fit must find the mystery values from the log alone. Then the replay must match.
 */
public class FitTest {
    static final String[] KEYS = {"TURRET_GAIN", "TURRET_FRIC", "TURRET_TAU", "TURRET_DELAY", "FLY_VPV", "FLY_FRIC_V", "FLY_TAU",
            "DRIVE_MAX", "DRIVE_FRIC", "DRIVE_TAU_S", "TRACK", "TURN_FRIC"};
    static final double[] MYSTERY = {1.6, 0.18, 0.04, 0.03, 160, 0.7, 0.9, 1100, 0.10, 0.2, 450, 0.35};

    public static void main(String[] a) throws Exception {
        World.FIT = new Properties();                       // ignore any fit.properties here
        org.firstinspires.ftc.teamcode.teleop.lite.TeleopLite.SWAP_INTAKE_STAGIU = false;   // sim robot config is not swapped
        double[] defaults = new double[KEYS.length];
        for (int j = 0; j < KEYS.length; j++) defaults[j] = World.class.getField(KEYS[j]).getDouble(null);

        // ---- 1. a match on the mystery robot, logged by the real MatchLog ----
        World.reset();
        for (int j = 0; j < KEYS.length; j++) World.class.getField(KEYS[j]).setDouble(null, MYSTERY[j]);
        World.x = 0; World.y = 0; World.h = Math.toRadians(90); World.HX = 0; World.HY = 1500;
        World.potV = 0.727;
        OpMode op = new TeleopLiteBlue();
        op.init();
        for (int i = 0; i < 25; i++) { op.init_loop(); Fit.step(0.02); }
        op.start();
        double t0 = World.t;
        Random r = new Random(7);
        double stickY = 0, stickX = 0;
        while (World.t - t0 < 40) {
            double t = World.t - t0;
            if (((int) (t * 50)) % 40 == 0) { stickY = r.nextDouble() * 2 - 1; stickX = r.nextDouble() * 1.4 - 0.7; }
            World.pad.left_stick_y = (float) stickY;
            World.pad.right_stick_x = (float) stickX;
            int s = (int) (t / 1.5);                         // a new turret spot every 1.5 s (exercises the turret)
            boolean edge = t % 1.5 < 0.02;
            World.pad.dpad_up = edge && s % 4 == 0; World.pad.dpad_down = edge && s % 4 == 1;
            World.pad.dpad_right = edge && s % 4 == 2; World.pad.touchpad = edge && s % 4 == 3;
            World.pad.square = t % 6 < 0.02 && t > 1;         // flywheel off/on every 6 s (coast + spin-up)
            op.loop();
            Fit.step(Math.max(0.012, 0.02 + r.nextGaussian() * 0.003));   // uneven loop times, like a real hub
        }
        op.stop();
        String file = latestLog();
        System.out.println("=== FIT TEST: mystery robot, 40 s logged to " + file + " ===");

        // ---- 2. back to the defaults, fit from the log alone ----
        World.reset();
        for (int j = 0; j < KEYS.length; j++) World.class.getField(KEYS[j]).setDouble(null, defaults[j]);
        Fit.load(file);
        Properties p = Fit.fitAll();
        int bad = 0;
        for (int j = 0; j < KEYS.length; j++) {
            double got = Double.parseDouble(p.getProperty(KEYS[j]));
            double err = Math.abs(got - MYSTERY[j]) / MYSTERY[j];
            boolean ok = err < 0.15;
            if (!ok) bad++;
            System.out.printf("      %s %-12s mystery %8.3f  fitted %8.3f  (%2.0f %% off, default was %.3f)%n",
                    ok ? "PASS" : "FAIL", KEYS[j], MYSTERY[j], got, err * 100, defaults[j]);
        }

        // ---- 3. replay on the fitted sim ----
        World.FIT = p;
        Fit.replay();
        System.out.println(bad == 0 ? "\nFIT TEST: ALL PASS" : "\nFIT TEST: " + bad + " FAIL");
    }

    static String latestLog() {
        java.io.File[] f = new java.io.File("out-logs/FIRST/lite_logs").listFiles();
        Arrays.sort(f, Comparator.comparingLong(java.io.File::lastModified));
        return f[f.length - 1].getPath();
    }
}
