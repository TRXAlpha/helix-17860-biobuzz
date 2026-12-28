package sim3d;

import sim.World;
import java.io.*;
import java.nio.file.*;
import java.util.*;

/** The match-log fit: a hidden robot drives and logs, then the fit must find how fast it is from the log alone.   ./check.sh fit */
public class FitCheck {
    public static void main(String[] a) throws Exception {
        PrintStream out = System.out; File set = new File(Sim.HOME, "settings"), logs = new File(Sim.HOME, "out-logs/FIRST/lite_logs"); byte[] prop = Files.readAllBytes(new File(Sim.HOME, "robot.properties").toPath()); boolean fine = true;
        double[][] hidden = {{8, 0.14, 0.85, 1.75, 7, 1.2}, {9.5, 0.17, 0.72, 2.7, 11, 0.6}, {7, 0.08, 0.9, 3.4, 13, 2}, {11, 0.22, 0.8, 2.3, 9.5, 1}};   // mass (the fit does not know it), dry friction, torque, seconds for 4 tiles, seconds for 5 turns, dry turn resistance
        for (int k = 0; k < hidden.length; k++) {
            Files.write(new File(Sim.HOME, "robot.properties").toPath(), prop); Sim.init(); for (File f : list(logs)) f.delete(); for (File f : list(set)) f.delete();
            double[] h = hidden[k]; P.MASS = h[0]; P.DRIVE_FRIC = h[1]; P.DRIVE_EFF = h[2]; P.DRIVE_T = h[3]; P.TURN_T = h[4]; P.TURN_SCRUB = h[5]; Sim.ph.setup(); String real = Sim.ph.driveNote; double rt = Sim.ph.time(false), rs; Sim.ph.setup();
            Class<?> t = Class.forName("org.firstinspires.ftc.teamcode.teleop.lite.TeleopLiteRed"); System.setOut(new PrintStream(new ByteArrayOutputStream())); Sim.play("free", t, "Lite", null, ""); Sim.ph.placeRobot(-1.1, 0.9, 0);
            Random q = new Random(5 + k); double nx = World.t + 2, f = 0, r = 0; for (double end = World.t + 95; World.t < end; ) { Sim.tick(); if (World.t >= nx) { nx = World.t + 0.3 + q.nextDouble() * 1.4; int w = q.nextInt(5); f = w == 0 ? 0 : (q.nextBoolean() ? 1 : -1) * (q.nextInt(3) > 0 ? 1 : q.nextDouble()); r = w < 2 ? (q.nextBoolean() ? 1 : -1) * (q.nextInt(3) > 0 ? 1 : q.nextDouble()) : w == 2 ? q.nextDouble() * 0.8 - 0.4 : 0; if (Math.hypot(Sim.ph.rvx, Sim.ph.rvy) < 0.05 && Math.abs(Sim.ph.rw) < 0.2 && Math.abs(f) > 0.5) { f = -f; nx = World.t + 0.9; } Sim.pad(new double[]{0, f, r, 0, 0, 0, 0, 0}); } }
            Sim.stopAll(); System.setOut(out); File[] l = list(logs); Arrays.sort(l, Comparator.comparingLong(File::length)); if (l.length == 0) { out.println("no log written in " + logs); System.exit(1); }
            Files.copy(l[l.length - 1].toPath(), new File(set, l[l.length - 1].getName()).toPath()); P.load(new File(Sim.HOME, "robot.properties")); long n = System.nanoTime(); String s = DriveFit.auto(Sim.HOME);
            boolean ok = s.startsWith("OK") && Math.abs(P.DRIVE_T / h[3] - 1) < 0.05 && Math.abs(P.TURN_T / h[4] - 1) < 0.07; fine &= ok;
            out.printf(Locale.US, "%s  hidden robot: %s (mass %.1f)%n      fit: 4 tiles %.2f s (%.2f), 5 turns %.1f s (%.1f), friction %.3f (%.3f), torque %.2f (%.2f), %.0f s of work, again: '%s'%n", ok ? "PASS" : "FAIL", real, h[0], P.DRIVE_T, h[3], P.TURN_T, h[4], P.DRIVE_FRIC, h[1], P.DRIVE_EFF, h[2], (System.nanoTime() - n) / 1e9, DriveFit.auto(Sim.HOME));
        }
        Files.write(new File(Sim.HOME, "robot.properties").toPath(), prop); for (File f : list(set)) f.delete(); out.println(fine ? "ALL PASS" : "FAILED"); System.exit(fine ? 0 : 1);
    }
    static File[] list(File d) { File[] f = d.listFiles(File::isFile); return f == null ? new File[0] : f; }
}
