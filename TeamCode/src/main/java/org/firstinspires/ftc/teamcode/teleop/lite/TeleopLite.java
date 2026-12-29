package org.firstinspires.ftc.teamcode.teleop.lite;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.limelightvision.*;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.*;
import com.qualcomm.robotcore.util.*;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.*;

/*
 * TELEOP LITE, build 33. One file for both alliances (TeleopLiteRed / TeleopLiteBlue). Helpers: Turret (motor + pot), Pose (Pinpoint).
 *
 * HOW IT AIMS, every loop:
 *   1. Camera picture -> center of the RAISED CELL as a point on the field (with the pose from when the picture was taken).
 *   2. Turret angle to that point from the odometry. Between the pictures, or without tags, the point stays.
 *   3. Shoot while moving (SOTM): the ball keeps the robot's speed. Aim at CELL - robot speed x ball flight time.
 *
 * DRIVER (PS5):
 *   Left stick Y + right stick X  drive        L1 hold   intake         Circle hold  unjam
 *   R2 hold       shoot when ready (*)         Triangle  auto-fire      Square       flywheel on/off
 *   Touchpad      AIM <-> FIXED                D-pad     spot / AIM     Share        forget the CELL, turret on again
 *   L2 hold       dead man: stagiu forward     R1        freeze turret
 *   (*) R2 waits until the turret is on a CELL that the camera really saw. L2 + L1 shoots anyway.
 */
@Config
public abstract class TeleopLite extends OpMode {
    // ---- turret motor: measured by the calibration, or from the 21 Dec logs ----
    public static double T_DEG_S = 520, T_TAU = 0.022, T_DELAY = 0.038;   // full speed at 12 V, s to reach it, s before a power acts
    public static double T_FRIC = 0.10, T_KICK = 0.20;                    // power lost to friction, power to break loose
    public static double kPos = 14;                  // deg/s of turret speed per deg of error. It shakes: down (10). It is late: up (18)
    public static double HOLD_DEG = 1.0;             // standing this close to the target: no push
    // ---- drive: speed at full power ----
    public static double DRIVE_MM_S = 1550, DRIVE_DEG_S = 160;
    public static double PIVOT_FWD_MM = 70;          // turret pivot ahead of the Pinpoint's tracking point. MEASURE
    // ---- shooting ----
    public static double AIM_SIDE_MM = 120;          // on target = the ball passes this close to the middle (the CELL is 510 mm wide)
    public static boolean SOTM = true;               // aim ahead while driving
    public static double TOF_S = 0.25, TOF_S_PER_M = 0.15;       // ball flight time = TOF_S + TOF_S_PER_M x meters. FILM IT
    public static boolean SWAP_INTAKE_STAGIU = false; // true = the robot configuration has these two names on each other's motor
    public static int PIPELINE = 2;                  // Limelight pipeline with the AprilTags

    private static final String TRIM_FILE = "turret_trim27.txt", LOG_COLUMNS = "t,dt,volts,lsy,rsx,lt,rt,btn,x,y,head,potRaw,deg,target,rate,err,"
            + "turretP,driveL,driveR,flyVelD,flyVelS,flyTarget,flyP,intakeP,stagiuP,frame,camStale,tags,camF,camL,fx,fy,vx,vy,flags,cell,trim,"
            + "head2,hubHead,onHub";

    protected abstract boolean red();

    private DcMotor stanga, dreapta, intake, stagiu;
    private Limelight3A ll;
    private Flywheel fw;
    private Power power;
    private Turret turret;
    Pose pose;
    private MatchLog log;
    private final ElapsedTime clock = new ElapsedTime();
    private double[] me = new double[5];             // turret pivot now: x, y (mm), heading (rad), speed x, y (mm/s)
    private double lastMs, loopAvg, lastScreen;
    // the CELL
    private boolean haveAim, sure, searching, saturated;         // sure = tags seen where they must be. saturated = turret at its end
    private int cellBase = -1, other, nPts, tags;                // lowest tag ID of our CELL, pictures of another CELL, points in the list
    private double fx, fy, aimDist, target, rate, lastSeen = -1e9, lastPicture = -1e9, lastStamp, seenX, seenY, goneAt;
    private double scanMid, scanWide = 360, scanDir = 1;
    private double camF, camL, camAge;                           // last picture: CELL ahead / left of the turret (mm), its age (ms)
    // TRIM: deg the turret really points left of its pot angle (the pot gear slipped). Learned while driving, kept in a file
    private double trim, trimCos, trimSin;
    private double[] mean;
    static double COMPASS = 0.5;
    static double TRIM_MEMORY = 3e6;
    private double outX, outY;                       // direction from the middle of the HIVE to our CELL
    // the last 32 loops, so a picture uses the pose from when it was taken: ms, pivot x, y, camera direction (rad), its speed (deg/s)
    private final double[][] past = new double[32][];
    private int nPast;
    // driver
    boolean nonStop;                                 // AUTO: after the first ball the feeder does not wait for the flywheel any more
    boolean feeding;                                 // the feeder runs = balls go out
    private boolean fixed, frozen, autoFire, aimed, flyWasOn;
    private String fixedName = "";
    private double fixedV, offTargetAt;
    private final boolean[] was = new boolean[8];

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        Calib.load();
        ShotTable.load();
        stanga = hardwareMap.dcMotor.get("stanga");
        dreapta = hardwareMap.dcMotor.get("dreapta");
        intake = hardwareMap.dcMotor.get(SWAP_INTAKE_STAGIU ? "stagiu" : "intake");
        stagiu = hardwareMap.dcMotor.get(SWAP_INTAKE_STAGIU ? "intake" : "stagiu");
        dreapta.setDirection(DcMotorSimple.Direction.REVERSE);
        stagiu.setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotor m : new DcMotor[]{stanga, dreapta, intake, stagiu}) m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        ll = hardwareMap.get(Limelight3A.class, "limelight");
        ll.setPollRateHz(100);
        ll.pipelineSwitch(PIPELINE);
        ll.start();
        pose = new Pose(hardwareMap);
        turret = new Turret(hardwareMap);
        fw = new Flywheel(hardwareMap);
        power = new Power(hardwareMap);
        try {                                        // the trim of the last run counts only for the same pot calibration
            String[] s = ReadWriteFile.readFile(AppUtil.getInstance().getSettingsFile(TRIM_FILE)).trim().split("\\s+");
            if (Math.abs(Double.parseDouble(s[0]) - calibration()) < 1e-6) trim = Math.max(-45, Math.min(45, Double.parseDouble(s[1])));
        } catch (Exception ignored) { }
        trimCos = 3e5 * Math.cos(Math.toRadians(trim));
        trimSin = 3e5 * Math.sin(Math.toRadians(trim));
    }

    private static double calibration() { return Calib.V_FRONT + 10 * Calib.V_RIGHT + 100 * Calib.V_BACK; }

    @Override
    public void init_loop() {
        turret.start();
        double[] p = pose.pinpoint();
        telemetry.addData("ALLIANCE", red() ? "RED" : "BLUE");
        telemetry.addData("Calibration", Calib.fromFile ? "loaded" : "DEFAULTS - run ROBOT CALIBRATION");
        telemetry.addData("Shot table", ShotTable.size() >= 2 ? ShotTable.size() + " points" : "none - fixed speed");
        telemetry.addData("Battery", "%.2f V", power.read());
        telemetry.addData("Pot", "%.3f V = %.0f deg  %s", turret.volts, turret.deg, potNote());
        telemetry.addData("Control Hub gyro", pose.hubNote());
        telemetry.addData("Pinpoint", Math.hypot(p[0], p[1]) < 50 ? "OK" : "NOT ZERO: INIT again. Still not zero: robot power OFF and ON");
        moreTelemetry();
        telemetry.update();
    }

    private String potNote() {
        return turret.noSignal() ? "NO SIGNAL: wire / port 'potTurela'"
                : turret.volts < Calib.V_END_MIN - 0.02 || turret.volts > Calib.V_END_MAX + 0.02 ? "OUTSIDE 0.53-2.00 V: pot gear slipped?" : "";
    }

    @Override
    public void start() {
        fw.setOn(true);
        presses();                                   // buttons held from INIT do not count
        clock.reset();
        MatchLog.NOTE = "build 33 kPos=" + kPos + " T_DEG_S=" + T_DEG_S + " T_DELAY=" + T_DELAY + " T_FRIC=" + T_FRIC + " SOTM=" + SOTM + " HUB_GYRO=" + pose.hubNote().split(":")[0].replace(' ', '_')
                + " FRONT=" + Calib.V_FRONT + " RIGHT=" + Calib.V_RIGHT + " BACK=" + Calib.V_BACK;
        log = new MatchLog(red() ? "lite_red" : "lite_blue", LOG_COLUMNS);
    }

    @Override
    public void loop() {
        double now = clock.milliseconds(), dt = (now - lastMs) / 1000;
        lastMs = now;
        if (dt <= 0) return;
        loopAvg += 0.05 * (dt * 1000 - loopAvg);
        double volts = power.read();

        // ---------- drive ----------
        double fwd = sticks().left_stick_y, spin = -sticks().right_stick_x, m = Math.max(1, Math.abs(fwd) + Math.abs(spin));
        double[] d = power.drive((fwd + spin) / m, (fwd - spin) / m, dt);
        stanga.setPower(d[0]);
        dreapta.setPower(d[1]);

        // ---------- buttons ----------
        boolean[] press = presses();
        boolean r2 = sticks().right_trigger > 0.5, l2 = sticks().left_trigger > 0.5, l1 = sticks().left_bumper;
        if (press[0] && fixed) fixed = false;                                // Touchpad: back to AIM from every spot
        else if (press[0] || press[1]) setFixed("FRONT", Calib.V_FRONT);     // the same D-pad button again: back to AIM too
        if (press[2]) setFixed("BACK", Calib.V_BACK);
        if (press[3]) setFixed("LEFT", Calib.V_LEFT);
        if (press[4]) setFixed("RIGHT", Calib.V_RIGHT);
        if (press[5]) fw.setOn(!fw.isOn());
        if (press[6]) autoFire = !autoFire;
        if (press[7]) frozen = !frozen;
        if (sticks().share) {
            forget();
            turret.restUntil = 0;
            turret.rest = 500;
        }

        // ---------- where are we, where is the CELL ----------
        pose.read(dt, -(d[0] + d[1]) / 2 * volts / 12, (d[0] - d[1]) / 2 * volts / 12);
        turret.read(now, dt);
        me = pose.ahead(0);
        double w = Math.toDegrees(pose.turn), swing = Math.abs(turret.vel + w) + 0.25 * (Math.abs(turret.vel) + Math.abs(w));
        past[nPast++ % past.length] = new double[]{now, me[0], me[1], me[2] + Math.toRadians(turret.deg), swing};
        boolean slow = Math.hypot(me[3], me[4]) < 400 && Math.abs(w) < 30, picture = readCamera(now, slow);
        checkCell(now, slow, r2);
        otherSide();

        // ---------- turret ----------
        double ahead = aim(dt);
        double err = target - turret.deg, p = turret.aim(now, dt, volts, target, ahead, rate, frozen);

        // ---------- flywheel ----------
        if (r2) fw.setOn(true);
        if (fw.isOn() && !flyWasOn && fw.getVelocity() < 100) power.learnFromFlywheelStart();
        flyWasOn = fw.isOn();
        double speed = haveAim && ShotTable.size() >= 2 ? ShotTable.speedFor(aimDist) : Calib.SHOT_SPEED;
        if (Math.abs(speed - fw.getTarget()) > 10) fw.setTarget(speed);
        fw.update(volts);

        // ---------- shoot? ONE RULE: a CELL the camera is sure of (or a fixed spot), and the ball goes into the opening ----------
        double open = Math.max(2, Math.min(6, Math.toDegrees(Math.atan2(AIM_SIDE_MM, 10 * aimDist))));
        boolean known = fixed || haveAim && sure && !searching && !saturated;
        if (aimed) open *= 1.4;                      // once on target: a wobble may be bigger
        if (!known || turret.bad > 1 || Math.abs(err) > open) offTargetAt = now;
        aimed = now - offTargetAt >= 60;
        boolean ready = (aimed || frozen) && fw.isAtSpeed(), feed = ready && (r2 || autoFire && (tags > 0 || fixed)) || nonStop && feeding && r2;
        String why = !fw.isOn() ? "flywheel OFF (Square)"
                : ready ? "FIRE"
                : !known && now - lastPicture > 1000 ? "NO CAMERA: Touchpad = FIXED FRONT"
                : !haveAim ? "looking for tags"
                : saturated && !fixed ? "turret at its end: turn the robot"
                : !known ? "TAGS GONE: HIVE tipped? Other side!  L2 = shoot anyway"
                : !aimed && !frozen ? "aiming" : "flywheel speeding up";

        feeding = feed;

        // ---------- intake + stagiu ----------
        double in = sticks().circle ? -1 : feed || l1 ? 1 : 0, st = sticks().circle ? -1 : feed || l2 ? 1 : 0;
        intake.setPower(in);
        stagiu.setPower(st);

        // ---------- log, screen ----------
        boolean resting = now < turret.restUntil;
        String turretOff = turret.restUntil > 1e11 ? "OFF: WRONG WAY (motor or pot wires?). Share = try again"
                : "OFF: stuck. Rests, then tries again (Share = now)";
        boolean[] b = {sticks().touchpad, sticks().dpad_up, sticks().dpad_down, sticks().dpad_left, sticks().dpad_right, sticks().square,
                sticks().triangle, sticks().right_bumper, sticks().share, sticks().circle, l1, sticks().cross};
        boolean[] f = {fw.isOn(), frozen, fixed, haveAim, aimed, fw.isAtSpeed(), saturated, feed, autoFire, turret.bad == 0, resting,
                pose.fault, pose.frozen, turret.holds, sure, searching};
        log.row(now, dt, volts, sticks().left_stick_y, sticks().right_stick_x, sticks().left_trigger, sticks().right_trigger, bits(b),
                pose.raw[0], pose.raw[1], pose.raw[2], turret.volts, turret.deg, target, rate, err, p, d[0], d[1], fw.getVelD(), fw.getVelS(),
                fw.getTarget(), fw.getPower(), in, st, picture ? 1 : 0, camAge, tags, camF, camL, fx, fy, me[3], me[4], bits(f), cellBase, trim,
                pose.head, pose.hubHead, pose.onHub ? 1 : 0);
        if (now - lastScreen < 100) return;          // 10 times a second is enough
        lastScreen = now;
        telemetry.addData("TURRET", resting ? turretOff : turret.noSignal() ? "OFF: pot " + potNote()
                : fixed ? "FIXED " + fixedName : frozen ? "FROZEN (R1)" : haveAim && !searching ? "AIM" : "SCAN");
        telemetry.addData("SHOOT", (l2 ? "L2 DEAD MAN  " : feed ? "FIRING  " : r2 ? "R2 waits: " : autoFire ? "AUTO-FIRE  " : "") + why);
        telemetry.addData("Speed", "%.0f / %.0f", fw.getVelocity(), fw.getTarget());
        telemetry.addData("CELL", "%s  %d tags  %.0f cm", cellBase < 0 ? "none" : cellBase + "-" + (cellBase + 3), tags, aimDist);
        telemetry.addData("Turret", "%.1f -> %.1f deg  err %.1f  pot %.3f V  %s%s", turret.deg, target, err, turret.volts, potNote(),
                resting ? "  STUCK" : "");
        telemetry.addData("Robot", "%.0f mm/s  %.0f deg/s  %s", Math.hypot(me[3], me[4]), w,
                pose.gone > 3 ? "PINPOINT GIVES NO DATA: " + (pose.onHub ? "Control Hub gyro" : "camera") + " + drive motors. Check its cable"
                : pose.frozen && !pose.dead ? "ODOMETRY FROZEN: aims with drive motors + camera. Check the Pinpoint wire"
                : pose.onHub ? "PINPOINT HEADING DEAD: uses the Control Hub gyro. Robot power OFF and ON"
                : pose.lost ? "PINPOINT HEADING DEAD: camera + drive motors. Shoot standing still. Robot power OFF and ON"
                : pose.fault ? "ODOMETRY FAULT" : "");
        telemetry.addData("Turret trim", "%+.1f deg  %s", trim, Math.abs(trim) > 8 ? "POT GEAR SLIPPED or bad FRONT: run ROBOT CALIBRATION" : "OK");
        moreTelemetry();
        telemetry.addData("Loop", "%.1f ms   battery %.2f V", loopAvg, volts);
        telemetry.addData("Log", log.file.isEmpty() ? "NOT WRITING" : log.file);
        telemetry.update();
    }

    // ===================== 1. the camera: where is the raised CELL? =====================

    /** A new picture with our CELL -> field point fx, fy. */
    private boolean readCamera(double now, boolean slow) {
        if (now - lastSeen > 300) tags = 0;
        LLResult r = ll.getLatestResult();
        if (r == null || r.getTimestamp() == lastStamp) return false;        // the same picture again
        lastStamp = r.getTimestamp();
        lastPicture = now;
        if (!r.isValid() || turret.bad > 0) return false;
        CellVision.Cell cell = CellVision.raised(r, cellBase, Calib.CAM_PITCH_DEG, Calib.DIST_SCALE, red() ? new int[]{30, 34} : new int[]{38, 42});
        if (cell == null) return false;
        if (cellBase < 0 || cell.base == cellBase) other = 0;
        else if (++other < 3) return false;                                  // the other CELL is up: believe it after 3 pictures
        camAge = r.getStaleness() + r.getCaptureLatency() + r.getTargetingLatency();
        camF = cell.c[0];
        camL = cell.c[1];
        tags = cell.n;
        fromLow = cell.fromLowered;
        lastSeen = now;
        double[] then = poseAt(now - camAge);
        if (cell.base != cellBase || searching) nPts = 0;                    // a new CELL: start again
        else if (then[4] > 90 && !pose.lost) return true;                                  // the camera swings: tags count, the point stays
        cellBase = cell.base;
        double qx = camF * Math.cos(then[3]) - camL * Math.sin(then[3]), qy = camF * Math.sin(then[3]) + camL * Math.cos(then[3]);
        if (nPts++ == 0) mean = new double[]{then[1], then[2], qx, qy};
        else if (!pose.frozen) learnTrim(then[1], then[2], qx, qy);
        double c = Math.cos(Math.toRadians(trim)), s = Math.sin(Math.toRadians(trim));
        double dx = then[1] + qx * c - qy * s - fx, dy = then[2] + qx * s + qy * c - fy;
        if (pose.lost && !pose.blind && nPts > 3 && COMPASS > 0) {           // no heading: the CELL shows us where we look
            double e = Math.atan2(fy - then[2], fx - then[1]) - Math.atan2(qy, qx) - Math.toRadians(trim);
            e = COMPASS * AngleUnit.normalizeRadians(e);
            pose.turnBy(e);
            for (double[] q : past) if (q != null) q[3] += e;
            return true;
        }
        // Pinpoint dead (pose.lost): only the newest picture counts. X or Y stuck: mostly the newest.
        // The CELL stands still: average the pictures. One that is far off moves the point only a little
        double part = cell.fromLowered ? 0.1 : slow ? 0.2 : 0.3, far = Math.max(1, Math.hypot(dx, dy));
        double k = pose.lost ? 1 : nPts <= 3 ? 1.0 / nPts : pose.frozen ? 0.6 : Math.min(part, 30 / far);
        fx += k * dx;
        fy += k * dy;
        haveAim = true;
        searching = false;
        if (cell.row != null) {                                              // across the tag row, toward us = the open side
            double a = then[3] + Math.toRadians(trim), nF = -cell.row[1], nL = cell.row[0];
            if (nF * camF + nL * camL > 0) { nF = -nF; nL = -nL; }
            double share = Math.hypot(outX, outY) < 0.8 || nPts <= 3 ? 1 : 0.2;
            outX += share * (nF * Math.cos(a) - nL * Math.sin(a) - outX);
            outY += share * (nF * Math.sin(a) + nL * Math.cos(a) - outY);
        }
        if (cell.sure && nPts >= 3) { sure = true; seenX = me[0]; seenY = me[1]; }
        return true;
    }

    /** The HIVE is one stiff arm. We drove to its other side: aim at the CELL there, only that one can be open to us. */
    private void otherSide() {
        double d = CellVision.CELL_TO_CELL_MM;
        if (!haveAim || pose.frozen || Math.hypot(outX, outY) < 0.8 || (me[0] - fx) * outX + (me[1] - fy) * outY > -d / 2 - 250) return;
        double x = fx - d * outX, y = fy - d * outY;
        cellBase = (red() ? 64 : 80) - cellBase;
        other = nPts = 0;
        sure = searching = false;
        fx = x;
        fy = y;
        outX = -outX;
        outY = -outY;
    }

    /** Pose and camera direction at time t (between two loops). */
    private double[] poseAt(double t) {
        double[] b = past[(nPast - 1) % past.length], a = b;
        for (int i = 2; i <= Math.min(nPast, past.length) && a[0] > t; i++) { b = a; a = past[(nPast - i) % past.length]; }
        double u = b == a ? 0 : Math.max(0, Math.min(1, (t - a[0]) / (b[0] - a[0])));
        double[] p = new double[5];
        for (int i = 0; i < 5; i++) p[i] = a[i] + u * (b[i] - a[i]);
        return p;
    }

    /** The CELL stands still, so when the robot moves, the CELL must move the same way back in the camera. The angle between the two
     *  = how wrong the turret angle is. p = pivot, q = pivot -> CELL, both against their mean of the last second. Longer moves count more. */
    private void learnTrim(double... pq) {
        for (int i = 0; i < 4; i++) mean[i] += 0.02 * (pq[i] - mean[i]);
        double ax = mean[0] - pq[0], ay = mean[1] - pq[1], bx = pq[2] - mean[2], by = pq[3] - mean[3];
        if (Math.hypot(ax, ay) < 50) return;                                 // it stands: only noise (29 Dec: 12 -> 28 deg in 4 s without a move)
        trimCos += ax * bx + ay * by;
        trimSin += bx * ay - by * ax;
        double k = Math.min(1, TRIM_MEMORY / Math.max(1, Math.hypot(trimCos, trimSin)));  // old moves fade out: the gear can slip again
        trimCos *= k;
        trimSin *= k;
        double e = Math.toDegrees(Math.atan2(trimSin, trimCos)) - trim;
        trim += Math.max(-0.3, Math.min(0.3, e));
    }

    /** Are the tags where they must be? Gone from a place where we saw them = the HIVE tipped. Then: no shot, and search. */
    private void checkCell(double now, boolean slow, boolean r2) {
        if (haveAim && nPts > 0 && nPts < 3 && tags == 0) forget();                      // seen for a moment only
        boolean here = Math.hypot(me[0] - seenX, me[1] - seenY) < 150;
        if (fixed || !haveAim || !slow || saturated || lastPicture - lastSeen < 100 || Math.abs(target - turret.deg) > 6 || r2 && !here) goneAt = now;
        if (now - goneAt > 150 && here) sure = false;
        if (now - goneAt > 2500 && !searching && !noScan) {
            searching = true;
            scanMid = turret.deg;
            scanWide = 35;
        }
        searching &= slow && !fixed;                                         // driving: back to the point
    }

    /** AUTO knows where the CELL is before the camera sees it. x, y as the pose. It still shoots only after the camera saw the tags. */
    void aimAt(double x, double y) {
        fx = x;
        fy = y;
        haveAim = true;
    }

    boolean noScan;                                   // AUTO waits for a tip: look at one place, do not search
    private boolean fromLow;                          // the last picture showed only the lowered CELL

    /** The camera sees the raised CELL itself, open to us. (Not: worked out from the lowered one, then it is open to the other side.) */
    boolean seesOpen() { return sure && tags > 0 && !fromLow; }

    /** Who drives. AUTO gives its own sticks: the SDK overwrites gamepad1 with the real controller all the time (29 Dec: the auto lost half of its power). */
    Gamepad sticks() { return gamepad1; }

    void moreTelemetry() { }                          // AUTO adds its own lines

    private void forget() {
        haveAim = searching = sure = false;
        cellBase = -1;
        nPts = other = tags = 0;
        scanWide = 360;
    }

    // ===================== 2 + 3. the turret angle =====================

    /** Sets target and rate (deg, deg/s). Returns the target T_DELAY from now. */
    private double aim(double dt) {
        rate = 0;
        saturated = false;
        if (fixed) return target = clampDeg(Calib.turretDeg(fixedV) - trim);
        if (!haveAim || searching) {                                         // sweep: first near the old point, then wider
            double end = clampDeg(scanMid + scanDir * scanWide);
            if (Math.abs(turret.deg - end) < 5) { scanDir = -scanDir; scanWide *= 2; }
            rate = scanDir * 60;
            target = clampDeg(target + rate * dt);
            return clampDeg(target + rate * T_DELAY);
        }
        double soon = bearing(T_DELAY + 0.01), want = bearing(T_DELAY), nowDeg = bearing(0);
        target = reachable(nowDeg);
        saturated = Math.abs(AngleUnit.normalizeDegrees(nowDeg - target)) > 0.5;
        if (saturated) return target;
        rate = AngleUnit.normalizeDegrees(soon - want) / 0.01;
        return clampDeg(target + AngleUnit.normalizeDegrees(want - nowDeg));
    }

    /** Turret angle to the CELL (deg) t seconds from now. SOTM: to where the CELL seems to be for a ball that keeps the robot's speed. */
    private double bearing(double t) {
        double[] r = pose.ahead(t);
        double dx = fx - r[0], dy = fy - r[1], ax = dx, ay = dy;
        for (int i = 0; i < 3 && SOTM; i++) {                                // the flight time depends on the distance, so: 3 rounds
            double tof = TOF_S + TOF_S_PER_M * Math.hypot(ax, ay) / 1000;
            ax = dx - r[3] * tof;
            ay = dy - r[4] * tof;
        }
        aimDist = Math.max(1, Math.hypot(ax, ay)) / 10;
        return AngleUnit.normalizeDegrees(Math.toDegrees(Math.atan2(ay, ax) - r[2]) - trim);
    }

    /** The turret can not turn all the way. CELL in the dead zone: stay at this end until the other one is 50 deg nearer. */
    private double reachable(double want) {
        for (int k = -1; k <= 1; k++) if (want + 360 * k >= turret.min && want + 360 * k <= turret.max) return want + 360 * k;
        double toMax = Math.abs(AngleUnit.normalizeDegrees(want - turret.max)), toMin = Math.abs(AngleUnit.normalizeDegrees(want - turret.min));
        boolean atMax = turret.max - turret.deg < turret.deg - turret.min;
        return toMax < toMin + (atMax ? 50 : -50) ? turret.max : turret.min;
    }

    // ===================== small helpers =====================

    /** Power left after friction: nothing under it. */
    static double dry(double u, double friction) { return Math.abs(u) <= friction ? 0 : u - Math.copySign(friction, u); }

    private double clampDeg(double a) { return Math.max(turret.min, Math.min(turret.max, a)); }
    /** Go to a fixed spot. Already there: back to AIM. */
    private void setFixed(String name, double volts) {
        fixed = !(fixed && fixedName.equals(name));
        fixedName = name;
        fixedV = volts;
    }
    private static int bits(boolean[] b) { int v = 0; for (int i = 0; i < b.length; i++) if (b[i]) v |= 1 << i; return v; }

    /** Pressed this loop: touchpad, up, down, left, right, square, triangle, R1. */
    private boolean[] presses() {
        boolean[] b = {sticks().touchpad, sticks().dpad_up, sticks().dpad_down, sticks().dpad_left, sticks().dpad_right, sticks().square,
                sticks().triangle, sticks().right_bumper}, e = new boolean[b.length];
        for (int i = 0; i < b.length; i++) { e[i] = b[i] && !was[i]; was[i] = b[i]; }
        return e;
    }

    @Override
    public void stop() {                             // motors first, files last
        for (String name : new String[]{"stanga", "dreapta", "intake", "stagiu", "turret"}) hardwareMap.dcMotor.get(name).setPower(0);
        if (fw != null) fw.stop();
        if (ll != null) ll.stop();
        if (log != null) log.close();
        try {
            ReadWriteFile.writeFile(AppUtil.getInstance().getSettingsFile(TRIM_FILE), calibration() + " " + trim);
        } catch (Exception ignored) { }
    }
}
