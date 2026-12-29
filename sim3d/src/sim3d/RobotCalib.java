package sim3d;

import java.io.*;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.*;

/**
 * robot_calib.txt of the real robot (Calib writes it, key=value) in sim3d/settings. The code in the sim reads it by itself. Here the SIM ROBOT learns from it too:
 * the pot volts of FRONT, RIGHT and BACK always, the other numbers only if no match log said it better. A number that still has the default of Calib was not measured: ignored.
 * A calibration that you run IN the sim changes the file too. Such a file teaches the sim robot nothing (it would learn its own mistakes): the robot's file is kept aside.
 */
public class RobotCalib {
    private static final Map<String, Double> DEFAULT = new HashMap<>();
    static { String[] k = "KS 0.05 KV 0.00043 BAT_R 0.06 T_DEG_S 520 T_TAU 0.022 T_DELAY 0.038 T_FRIC 0.10 T_KICK 0.20 T_ZERO 0".split(" "); for (int i = 0; i < k.length; i += 2) DEFAULT.put(k[i], Double.parseDouble(k[i + 1])); }
    static File file() { return new File(Sim.HOME, "settings/robot_calib.txt"); } static File kept() { return new File(Sim.HOME, "settings/robot_calib_robot.txt"); } static File mine() { return new File(Sim.HOME, "settings/robot_calib_from_sim.txt"); }
    static String text(File f) { try { return new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8); } catch (IOException e) { return ""; } }
    private static void write(File f, String s) { try { Files.write(f.toPath(), s.getBytes(StandardCharsets.UTF_8)); } catch (IOException e) { System.out.println(f.getName() + ": " + e); } }
    private static String before = "";
    /** An OpMode starts / ends in the sim: did it write a new calibration? */
    static void opStarts() { before = text(file()); }
    static void opEnds() { String now = text(file()); if (now.equals(before)) return; if (!before.isEmpty() && !before.equals(text(mine()))) write(kept(), before); write(mine(), now); before = now; }

    /** The numbers of the real robot, or empty. */
    static Properties real() {
        Properties p = new Properties(); String s = text(file()); if (s.isEmpty() || s.equals(text(mine()))) s = text(kept()); try { p.load(new StringReader(s)); } catch (IOException | IllegalArgumentException ignored) { } return p; }
    private static double num(Properties p, String k, double lo, double hi) { try { double v = Double.parseDouble(p.getProperty(k, "").trim()); return v >= lo && v <= hi && !(DEFAULT.containsKey(k) && Math.abs(DEFAULT.get(k) - v) < 1e-9) ? v : Double.NaN; } catch (NumberFormatException e) { return Double.NaN; } }
    /** Where FRONT, RIGHT and BACK really are on the pot. */
    static void pot() {
        Sim.V_FRONT = 0.750; Sim.V_RIGHT = 1.146; Sim.V_BACK = 1.648; Properties p = real(); double f = num(p, "V_FRONT", 0.3, 2.8), r = num(p, "V_RIGHT", 0.3, 2.8), b = num(p, "V_BACK", 0.3, 2.8);
        if (f < r - 0.1 && r < b - 0.1) { Sim.V_FRONT = f; Sim.V_RIGHT = r; Sim.V_BACK = b; } }
    /** Friction of the flywheel in volts as ROBOT CALIBRATION measured it (KS), else the old number. */
    static double volts(double old) { double ks = num(real(), "KS", 0.001, 0.2); return ks > 0 ? 12 * ks : old; }
    /** Changes P. fly, turret, battery: the log has taught these already. Adds the names of the changed numbers to keys. */
    static String learn(boolean fly, boolean turret, boolean battery, Set<String> keys) {
        Properties p = real(); if (p.isEmpty()) return ""; StringBuilder s = new StringBuilder(); double kv = num(p, "KV", 1e-4, 2e-3), ks = num(p, "KS", 0, 0.3), rb = num(p, "BAT_R", 0.01, 0.4);
        if (!fly && kv > 0) { double v = Math.round(10 / (12 * kv)) / 10.0, f = ks >= 0 ? Math.round(1200 * ks) / 100.0 : P.FLY_FRIC_V; s.append(String.format(Locale.US, ", flywheel %.0f -> %.0f ticks/s per volt, friction %.2f -> %.2f V", P.FLY_VPV, v, P.FLY_FRIC_V, f)); P.FLY_VPV = v; P.FLY_FRIC_V = f; keys.add("FLY_VPV"); keys.add("FLY_FRIC_V"); }
        if (!battery && rb > 0) { s.append(String.format(Locale.US, ", battery %.3f -> %.3f ohm", P.RBAT, rb)); P.RBAT = rb; keys.add("RBAT"); }
        if (!turret) { double[][] lim = {{100, 1200}, {0.004, 0.12}, {0.005, 0.15}, {0.01, 0.4}, {0.02, 0.5}}; String[] a = {"T_DEG_S", "T_TAU", "T_DELAY", "T_FRIC", "T_KICK"}, b = {"TURRET_GAIN", "TURRET_TAU", "TURRET_DELAY", "TURRET_FRIC", "TURRET_STATIC"};
            for (int i = 0; i < 5; i++) { double v = num(p, a[i], lim[i][0], lim[i][1]); if (!(v > 0)) continue; if (i == 0) v = Math.round(v / (0.8 * 253) * 100) / 100.0; try { java.lang.reflect.Field f = P.class.getField(b[i]); s.append(String.format(Locale.US, ", %s %s -> %s", b[i], f.getDouble(null), v)); f.setDouble(null, v); keys.add(b[i]); } catch (ReflectiveOperationException ignored) { } } }
        return "robot_calib.txt: the pot volts of FRONT, RIGHT, BACK are now those of your robot" + s + (s.length() == 0 ? ". The other numbers are defaults or the log knows them better" : ""); }
}
