package org.firstinspires.ftc.teamcode.teleop.lite;

import android.os.Environment;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.*;
import com.qualcomm.robotcore.hardware.*;
import com.qualcomm.robotcore.util.ElapsedTime;
import java.io.*;
import java.text.SimpleDateFormat;
import java.util.*;
import org.firstinspires.ftc.teamcode.*;

/**
 * AUTO POINTS: writes down where the robot is, for the autos and for the sim. The numbers are the Pinpoint's own: 0, 0, 0 = where you press INIT.
 *   INIT: robot EXACTLY in its start place of the auto, still. D-pad left = RED, right = BLUE.
 *   Sticks drive (slow; R1 = full speed). D-pad up / down = choose the point. X = save (let the sticks go first). O = delete.
 *   HOLD Triangle = DRIVE TEST, 16 s. Needs 2 m free in front of the robot and to the sides. Let go = stop.
 * Files, in FIRST/lite_logs: points_red_*.txt (the points), points_red_*.csv (every loop, for the drive model of the sim).
 */
@TeleOp(name = "AUTO POINTS", group = "calibration")
public class AutoPoints extends OpMode {
    static final String[] NAMES = {"SHOOT 1", "GARDEN: start to collect", "GARDEN: end", "SHOOT 2", "PARK",
            "CORNER audience left", "CORNER audience right", "CORNER far right", "CORNER far left", "BACK AT START"};
    // DRIVE TEST: forward, turn left (-1..1), seconds. It ends about where it began
    private static final double[][] TEST = {{0.4, 0, 1}, {0, 0, 1}, {-0.4, 0, 1}, {0, 0, 1}, {0.7, 0, 0.8}, {0, 0, 1}, {-0.7, 0, 0.8}, {0, 0, 1},
            {1, 0, 0.7}, {0, 0, 1.2}, {-1, 0, 0.7}, {0, 0, 1.2}, {0, 0.6, 0.8}, {0, 0, 0.8}, {0, -0.6, 0.8}, {0, 0, 0.8}, {0, 1, 0.6}, {0, 0, 0.8}, {0, -1, 0.6}, {0, 0, 0.8}};

    final double[][] saved = new double[NAMES.length][];
    String note = "";
    private boolean blue;
    private DcMotor stanga, dreapta;
    private AnalogInput pot;
    private Pose pose;
    private Power power;
    private MatchLog log;
    private int pick;
    private double lastMs, stillSince, testAt = -1, lastScreen;
    private final boolean[] was = new boolean[4];
    private final ElapsedTime clock = new ElapsedTime();
    private String stamp;

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        stanga = hardwareMap.dcMotor.get("stanga");
        dreapta = hardwareMap.dcMotor.get("dreapta");
        dreapta.setDirection(DcMotorSimple.Direction.REVERSE);
        stanga.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        dreapta.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        pot = hardwareMap.get(AnalogInput.class, "potTurela");
        pose = new Pose(hardwareMap);
        power = new Power(hardwareMap);
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpad_left) blue = false;
        if (gamepad1.dpad_right) blue = true;
        double[] p = pose.pinpoint();
        telemetry.addData("ALLIANCE", (blue ? "BLUE" : "RED") + "   (D-pad left = RED, right = BLUE)");
        telemetry.addLine("Robot EXACTLY in the start place of the auto, standing still.");
        telemetry.addData("Pinpoint", Math.hypot(p[0], p[1]) < 50 ? "OK" : "NOT ZERO: robot power OFF and ON");
        telemetry.addData("Control Hub gyro", pose.hubNote());
        telemetry.addData("Battery", "%.2f V", power.read());
        telemetry.update();
    }

    @Override
    public void start() {
        presses();
        clock.reset();
        stamp = new SimpleDateFormat("MMdd_HHmmss", Locale.US).format(new Date());
        MatchLog.NOTE = "AUTO POINTS";
        log = new MatchLog(name(), "t,dt,volts,left,right,pinX,pinY,pinHead,hubHead,x,y,head,v,turn,fault,test");
    }

    private String name() { return blue ? "points_blue" : "points_red"; }

    @Override
    public void loop() {
        double now = clock.milliseconds(), dt = (now - lastMs) / 1000;
        lastMs = now;
        if (dt <= 0) return;
        double volts = power.read(), f = -gamepad1.left_stick_y, l = -gamepad1.right_stick_x, k = gamepad1.right_bumper ? 1 : 0.45;
        f *= k;
        l *= k;
        int step = -1;
        if (!gamepad1.triangle) testAt = -1;
        else {
            if (testAt < 0) testAt = now;
            double t = (now - testAt) / 1000;
            for (step = 0; step < TEST.length && t > TEST[step][2]; step++) t -= TEST[step][2];
            f = step < TEST.length ? TEST[step][0] : 0;
            l = step < TEST.length ? TEST[step][1] : 0;
        }
        double m = Math.max(1, Math.abs(f) + Math.abs(l));
        double[] d = power.drive((-f + l) / m, (-f - l) / m, dt);           // same signs as the TeleOp: - = forward
        stanga.setPower(d[0]);
        dreapta.setPower(d[1]);
        pose.read(dt, -(d[0] + d[1]) / 2 * volts / 12, (d[0] - d[1]) / 2 * volts / 12);
        double[] r = pose.raw;
        if (d[0] != 0 || d[1] != 0 || Math.abs(pose.v) > 15 || Math.abs(pose.turn) > 0.05) stillSince = now;

        boolean[] press = presses();
        if (press[0]) pick = (pick + NAMES.length - 1) % NAMES.length;
        if (press[1]) pick = (pick + 1) % NAMES.length;
        if (press[2]) save(now);
        if (press[3]) { saved[pick] = null; write(); note = "deleted: " + NAMES[pick]; }

        log.row(now, dt, volts, d[0], d[1], r[0], r[1], r[2], pose.hubHead, pose.x, pose.y, pose.head, pose.v, pose.turn, pose.fault ? 1 : 0, step);
        if (now - lastScreen < 100) return;
        lastScreen = now;
        String bad = broken();
        telemetry.addData("PINPOINT", bad.isEmpty() ? "OK" : bad);
        telemetry.addData("now", "x %.0f   y %.0f mm   heading %.1f deg", r[0], r[1], Math.toDegrees(r[2]));
        if (step >= 0) telemetry.addData("DRIVE TEST", step < TEST.length ? (step + 1) + " of " + TEST.length : "DONE. Let go of Triangle");
        telemetry.addLine(note);
        for (int i = 0; i < NAMES.length; i++) telemetry.addLine((i == pick ? "> " : "   ") + line(i));
        telemetry.update();
    }

    /** Not empty = do not believe the Pinpoint, and why. */
    private String broken() {
        if (pose.fault || pose.gone > 0) return "NO DATA / FAULT: check its cable, robot power OFF and ON, INIT again";
        if (pose.onHub || pose.dead || pose.lost) return "HEADING DEAD: robot power OFF and ON, INIT again";
        if (!pose.frozen && Math.hypot(pose.x - pose.raw[0], pose.y - pose.raw[1]) > 150) return "IT JUMPED: back to the start place, INIT again";
        return "";
    }

    private void save(double now) {
        String bad = broken();
        if (!bad.isEmpty()) { note = "NOT SAVED. Pinpoint: " + bad; return; }
        if (now - stillSince < 300) { note = "NOT SAVED: let the sticks go and wait until the robot stands"; return; }
        saved[pick] = new double[]{pose.raw[0], pose.raw[1], Math.toDegrees(pose.raw[2]), pot.getVoltage()};
        note = write() ? "SAVED: " + NAMES[pick] : "FILE ERROR: take a photo of this screen";
        if (pick < NAMES.length - 1) pick++;
    }

    private String line(int i) {
        double[] s = saved[i];
        return NAMES[i] + ": " + (s == null ? "-" : String.format(Locale.US, "x %.0f  y %.0f  h %.1f  pot %.3f", s[0], s[1], s[2], s[3]));
    }

    private boolean write() {
        try {
            File dir = new File(Environment.getExternalStorageDirectory(), "FIRST/lite_logs");
            dir.mkdirs();
            FileWriter w = new FileWriter(new File(dir, name() + "_" + stamp + ".txt"));
            w.write(name() + ": mm, deg, 0 0 0 = the start place\n");
            for (int i = 0; i < NAMES.length; i++) w.write(line(i) + "\n");
            w.close();
            return true;
        } catch (Exception e) { return false; }
    }

    private boolean[] presses() {
        boolean[] b = {gamepad1.dpad_up, gamepad1.dpad_down, gamepad1.cross, gamepad1.circle}, out = new boolean[b.length];
        for (int i = 0; i < b.length; i++) { out[i] = b[i] && !was[i]; was[i] = b[i]; }
        return out;
    }

    @Override
    public void stop() {
        stanga.setPower(0);
        dreapta.setPower(0);
        if (log != null) log.close();
    }
}
