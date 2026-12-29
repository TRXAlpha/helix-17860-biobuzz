package sim3d;

import java.io.*;
import java.util.*;

/** All numbers of robot.properties. A public static field has the same name as its key. Units: m, kg, s, rad unless the name says so. */
public class P {
    public static double SHOT_HOME_CM = 130, SHOT_TPS = 1120, SHOT_ANGLE = 65, EXIT_H = 0.38, EXIT_FWD = 0.06, SCATTER_SPEED = 0.012, SCATTER_DEG = 0.8;
    public static double MASS = 8, DRIVE_RPM = 435, DRIVE_STALL_NM = 1.83, DRIVE_STALL_A = 9.2, DRIVE_EFF = 0.85, WHEEL_D = 0.102, TRACK = 0.404, WHEELBASE = 0.275,
            WIDTH = 0.452, LENGTH = 0.405, REAR = 0.066, CG_X = 0.11, CG_H = 0.14, MU_GRIP = 1.0, MU_OMNI = 0.85, MU_OMNI_SIDE = 0.04, SLIP_SIDE = 0.3, DRIVE_PULL = 0, DRIVE_STICK = 0, TIP_POLLEN = 8, TIP_SPREAD = 0, TIP_KICK = 0, HIVE_I = 0.4, HIVE_DAMP = 0.35, DRIVE_FRIC = 0.14, DRIVE_T = 2.1, TURN_T = 9, TURN_SCRUB = 1.2;
    public static double TURRET_GAIN = 2.3, TURRET_TAU = 0.022, TURRET_DELAY = 0.038, TURRET_FRIC = 0.12, TURRET_STATIC = 0.20, POT_NOISE = 0.002, PIVOT_FWD = 0.07, TURRET_SLIP = 20, REAL_FAULTS = 1, SLIP_STEP = 5, SLIP_MIN = 2, POT_SPIKE_S = 10, POT_MOTOR_NOISE = 0.006, ODO_BAD_S = 10, HEAD_NOISE = 0.001, ODO_FREEZE_MIN = 12, ODO_SHAKE_MM = 0.05, BAD_FRAME_S = 3;
    public static double FLY_VPV = 183, FLY_FRIC_V = 0.4, FLY_TAU = 0.6, FLY_NOISE = 1, FLY_J = 2.75e-4, FLY_OHM = 1.3, FLY_ARC = 0.10, FLY_GRIP = 12, SHOT_SPIN = 1;
    public static double FEED_S = 0.30, FEED_TAU = 0.05, ROLLER_X = 0.285, ROLLER_Z = 0.085, ROLLER_R = 0.052, ROLLER_W = 0.27, ROLLER_V = 1.6, ROLLER_K = 100, ROLLER_MU = 2.2,
            CAPACITY = 4, TAKES_NECTAR = 0, FLOWER_INTAKE = 0;
    public static double VOC = 12.8, RBAT = 0.06, CAM_PITCH = 25, CAM_FWD = 0.03, CAM_H = 0.30, CAM_FPS = 40, MIN_TAG_PX = 10, LOOP_MS = 18, PAD_DELAY_MS = 25;
    public static double POLLEN_KG = 0.0249, NECTAR_KG = 0.0413, BOUNCE_TILE_CM = 16, BOUNCE_HARD_CM = 25, BOUNCE_CELL_CM = 8, BOUNCE_BALL_CM = 25, MU_BALL = 0.2, MU_CELL = 0.2, CELL_LIP = 0.0035, ROLL_M = 1.5, DRAG_CD = 0.5, LIFT_CL = 0.12;

    /** What went wrong while reading the file (shown on the screen). */
    public static String problem = "";

    public static void load(File f) {
        problem = "";
        Properties p = new Properties();
        try (Reader r = new InputStreamReader(new FileInputStream(f), "UTF-8")) { p.load(r); }
        catch (IOException e) { problem = "robot.properties not read: " + e.getMessage(); return; }
        for (String k : p.stringPropertyNames()) {
            try {
                double v = Double.parseDouble(p.getProperty(k).trim());
                if (Double.isNaN(v) || Double.isInfinite(v)) throw new NumberFormatException();
                P.class.getField(k).setDouble(null, v);
            } catch (NoSuchFieldException e) { problem += "unknown key " + k + ". "; }
            catch (Exception e) { problem += k + " is not a number. "; }
        }
    }
    /** Bounce of a ball (0-1) from the height it comes back from a 100 cm drop. */
    static double bounce(double cm) { return Math.sqrt(Math.max(0, Math.min(90, cm)) / 100); }
}
