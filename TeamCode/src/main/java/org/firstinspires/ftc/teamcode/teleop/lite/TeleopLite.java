package org.firstinspires.ftc.teamcode.teleop.lite;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Calib;
import org.firstinspires.ftc.teamcode.CellVision;
import org.firstinspires.ftc.teamcode.Flywheel;
import org.firstinspires.ftc.teamcode.MatchLog;
import org.firstinspires.ftc.teamcode.Power;
import org.firstinspires.ftc.teamcode.ShotTable;

/*
 * TELEOP LITE: same buttons as TELEOP SAFE, one file for both alliances (TeleopLiteRed / TeleopLiteBlue).
 *
 * HOW IT AIMS (one path, read top to bottom in loop()):
 *   STEP 1  Camera frame -> center of the RAISED CELL as a FIELD point. Uses the pose from when the picture was taken.
 *           The lowered CELL's tags are seen too, but upside down (CellVision.raised). The practice HIVE needs its tag
 *           stickers as in the manual: from the open side the IDs must go UP from left to right.
 *   STEP 2  Every loop: turret angle to that point from the odometry pose. The camera only corrects the point.
 *           No odometry? The pose freezes, the camera keeps moving the point -> it aims on the camera alone.
 *   STEP 3  Feedforward: the turret turns against the robot's turn AND its forward motion. This is what
 *           keeps the aim while driving. Feedback (kP) only removes what is left.
 *   STEP 4  Shoot while moving (SOTM): the ball keeps the robot's speed. Aim at a "virtual" CELL:
 *           CELL - robot velocity x ball flight time. Flywheel speed uses the virtual distance too.
 *           Set SOTM = false to turn it off. MEASURE TOF_S / TOF_S_PER_M (slow-motion video).
 *
 * TUNE THE TURRET (Dashboard, robot on the field, in this order):
 *   1. kS: raise until a 5 deg error always starts the turret moving. Then a bit less.
 *   2. kV: spin the robot in place. Raise until the turret holds still on the CELL.
 *   3. kP: raise until a big error overshoots, then take 30 % off. kD: raise if it wobbles.
 *   4. kI: raise if it stops 1-3 deg short. Lower if it creeps past.
 *   5. TOF: film shots in slow motion, ball flight time at 2 distances -> TOF_S, TOF_S_PER_M.
 *
 * MATCH LOG: every loop goes to FIRST/lite_logs/ (MatchLog). sim/fit.sh fits the sim to it and replays it.
 *
 * DRIVER (PS5):
 *   Left stick Y + right stick X  drive        L1 hold   intake         Circle hold  unjam
 *   R2 hold       shoot when ready (*)         Triangle  auto-fire      Square       flywheel on/off
 *   Touchpad      AIM <-> FIXED                D-pad     fixed spot     Share        forget the CELL
 *   L2 hold       dead man: stagiu forward     R1        freeze turret
 *   (*) R2 waits if there is no CELL, or if the tags are gone where they must be seen (HIVE tipped). L2 + L1 shoots anyway.
 */
@Config
public abstract class TeleopLite extends OpMode {

    // ---- turret control: power = kV*rate + kD*(rate - speed) + kP*error + kS*sign(error) + kI*sum(error) ----
    // kS: UNDER the turret friction (logs: 0.08-0.13; best on the robot: 0.075). kS 0.2 + the motor's ~50 ms delay = the shake.
    // The logs replayed in the sim: half or double of any of these changes the tracking by under 1 deg. Do not hunt for magic gains.
    public static double kP = 0.015, kD = 0.002, kS = 0.075, kV = 0.002;   // kV: motor fit, logs 0.0018-0.0022
    public static double kI = 0.1, I_MAX = 0.4, I_SLOW_DEG_S = 20;   // kI: pushes harder the longer it is stuck
                                                                      // (only while it barely moves: no wind-up)
    public static double DEADBAND_DEG = 0.75, MAX_POWER = 1;
    // NO WIGGLE: on target (inside DEADBAND) AND slow (under HOLD_MAX_VEL) the turret HOLDS: no push until the
    // error passes HOLD_DEG (3 loops; at once if it moves and is over 2 x HOLD_DEG: one noisy reading must not end the hold).
    // Passing the target at speed is NOT on target: the brake (kD) stays on.
    // (log 15:41: it held at 250 deg/s, coasted 14 deg past, pushed back, held again = the shake)
    // Target still: kS grows with the error up to KS_FULL_DEG (a 1 deg error gets a small push, not a full kick).
    public static double HOLD_DEG = 1.5, HOLD_MAX_RATE = 5, HOLD_MAX_VEL = 60, KS_FULL_DEG = 2;
    public static double STUCK_POWER = 0.45, STUCK_MS = 700, STUCK_REST_MS = 500;   // jammed: rest the motor
    public static double POT_ALPHA = 0.6;          // pot smoothing (1 = none). Lower = smoother but later.
    public static double GLITCH_V = 0.4;           // pot jump bigger than this in one loop = bad reading
    // ALWAYS ON: a reading farther from the last GOOD one than the turret can move in that time is a bad reading
    // (holding: more than 0.02 V). Logs: 1-loop spikes of 0.02-3 V (~1 per 10 s); top speed 2.0 (front) to 2.9 V/s (back).
    public static double POT_MAX_V_S = 3.0;
    public static boolean POT_CHECK = true;        // false = trust jumpy pot readings (the hard guards below stay on)
    // HARD GUARDS (always on): turret power 0 if the pot has no signal (0 V / 3.3 V, same test as SAFE),
    // turret OFF until Share if it moves the WRONG WAY for its power, or gets stuck STUCK_LIMIT times.
    // A pot outside the hard stops (about 0.46 / 1.84 V) is only a WARNING: the end stops still push it back inside.
    public static double WRONG_WAY_V = 0.08;                   // net move against the power (~12 deg) -> OFF
    public static int STUCK_LIMIT = 3;
    // ---- intake + stagiu (read in INIT: restart the OpMode after a change) ----
    // SWAP: the robot config has the "intake" and "stagiu" names on each other's motor.
    // REVERSED: that motor still runs the wrong way. + = balls IN / UP.
    public static boolean SWAP_INTAKE_STAGIU = true, INTAKE_REVERSED = false, STAGIU_REVERSED = false;
    // ---- vision ----
    public static int PIPELINE = 2;
    public static double LOST_MS = 300, SCAN_DEG_S = 60;
    public static double SEARCH_MS = 3000;         // aimed at the point, robot still, but no tags this long: sweep (R2 held = no sweep)
    // GONE: the camera works, the turret is on the point, the robot is slow, and at this distance we DID see tags before,
    // but now there are none for GONE_MS = the HIVE tipped or the point is wrong. R2 does not shoot (L2 still does), the
    // turret searches: first SEARCH_DEG to each side of the point, then the whole range. Driving ends the search: back to the point.
    public static double GONE_MS = 1000, SEARCH_DEG = 35, SLOW_MM_S = 400, CAM_DEAD_MS = 1000;
    // TRIM: how far the turret really points from its pot angle (gear slipped, FRONT set by eye). Learned while driving:
    // the CELL stands still, so when the robot moves TRIM_MOVE_MM the CELL must move the opposite way in the camera.
    // The angle between the two = the error. Standing still it changes nothing; while driving it is most of the aim.
    public static boolean LEARN_TRIM = true;
    public static double TRIM_MOVE_MM = 400, TRIM_GAIN = 0.02, TRIM_MAX_DEG = 45;
    private static double trim, trimCal;           // kept between OpModes and in turret_trim.txt; a new calibration starts again from 0
    private static boolean trimKnown;              // learned enough (or read from the file): the fixed spots use it too
    private static final String TRIM_FILE = "turret_trim.txt";
    // The CELL does not move on the field: its point = MEDIAN of the last CELL_FRAMES frames (bad frames drop out,
    // up to 2 of 5). Only the RAISED CELL counts (CellVision.raised). It changes when the HIVE tips: OTHER_FRAMES frames
    // in a row must show the other CELL up before the aim goes there.
    public static int CELL_FRAMES = 5, OTHER_FRAMES = 3;
    // OTHER SIDE: the HIVE is rigid, so one CELL + the direction of its tag row (ROW_FRAMES frames) also give the other CELL.
    // Past the middle of the HIVE by SIDE_MM: aim at the CELL on OUR side at once, the only one that can be open to us.
    public static double SIDE_MM = 250;
    public static int ROW_FRAMES = 20;
    // ODOMETRY FROZEN: pose did not change while the drive pushed for ODO_FROZEN_MS -> warn (fix the Pinpoint wiring).
    public static double ODO_FROZEN_MS = 400;
    // PINPOINT BAD READS (logs: X, Y or heading 0 or garbage for one loop) = the big jumps. Faster than the robot can go
    // = bad: the pose moves on with the last speeds. 3 in a row = real (but no fake speed from it).
    public static double MAX_ROBOT_MM_S = 3000, MAX_ROBOT_DEG_S = 700;
    public static double PIVOT_FWD_MM = 70;        // turret pivot ahead of the Pinpoint's tracking point (logs: 58-102). MEASURE.
    // The CAMERA turning over the field faster than this: frame timing errors are too big, the frame does not move the point.
    // Camera = turret + robot turn: while tracking the two cancel, so a turning robot still gets good frames (FAST_PART:
    // a part of each still counts, the two are not measured at exactly the same time).
    public static double FAST_DEG_S = 90, FAST_PART = 0.25;
    // One frame is not a lock. A frame with 2+ tags counts 4, with 1 tag 1. Under LOCK_SUM: no shot, and if the tags are
    // lost again the point is thrown away (it was the start of "staring at nothing").
    public static int LOCK_SUM = 12;
    // ---- shooting ----
    public static double AIM_TOL_DEG = 3, AIM_SETTLE_MS = 100, SPEED_DEADBAND = 10;
    public static int FIRE_MIN_TAGS = 2;
    // ---- shoot while moving ----
    public static boolean SOTM = true;
    public static double TOF_S = 0.25, TOF_S_PER_M = 0.15;   // ball flight time = TOF_S + TOF_S_PER_M * meters
    public static double VEL_ALPHA = 0.3, OMEGA_ALPHA = 0.7; // smoothing of robot speed / turn rate (1 = none)
    public static double LEAD_S = 0.02, LEAD_MAX_DEG = 4;    // aim this far ahead (kV does most of the work: more lead = over the target)
    public static double WRAP_HYST_DEG = 50;                 // CELL behind the dead zone: stay at this end until clearly nearer the other
    public static double SOTM_MAX_MM_S = 1200;               // auto-fire waits above this robot speed

    protected abstract boolean red();

    private DcMotor stanga, dreapta, turret, intake, stagiu;
    private AnalogInput pot;
    private Limelight3A ll;
    private GoBildaPinpointDriver odo;
    private Flywheel fw;
    private Power power;
    private final ElapsedTime clock = new ElapsedTime();

    // robot (field frame: mm, rad, mm/s). x, y = the turret PIVOT; raw* = what the Pinpoint said
    private double x, y, head, omega, vx, vy, rawX, rawY, rawHead;
    private boolean odoFault, odoFrozen, odoFirst = true;
    private int odoBad;
    private double odoStillSince = -1, lastDrive;
    private int cellBase = -1, nPts, otherN, lockSum;
    private final double[] ptX = new double[9], ptY = new double[9];
    // turret (deg, + = left, 0 = front)
    private double potV, goodV, sinceGood, deg, lastDeg, turretVel, target, rate, minDeg, maxDeg, scanDir = 1, iSum;
    private boolean potOk = true, saturated, holding;
    private int badLoops, deadLoops, wrongLoops, outLoops, stalls;
    private double lastP, pushMs, pushSign;
    private double stuckDeg, stuckSince = -1, restUntil, lastScreen, pushStartV;
    private String turretOff = "";                          // not empty = turret OFF until Share, and why
    // CELL
    private boolean haveAim, searching, fromLowered;
    private double stareSince, goneSince, scanMid, scanAmp, lastCam = -1e9, seenNear = 1e9, seenFar = 0, seenX = 1e9, seenY = 1e9, refT = -1e9, refX, refY, refQx, refQy;
    private int refBase = -1, trimN, scanEnds;
    private double outX, outY;                     // from the HIVE out over our CELL (field, length 1), smoothed
    private int rowN;
    private double fx, fy, aimDist, lastSeen = -1e9, lastStale = 1e9, lastStamp;
    private int tags;
    // modes
    private boolean fixed, frozen, autoFire, flyWasOn;
    private String fixedName = "";
    private double fixedV, lastMs, onSince = -1, loopAvg;
    private final boolean[] prev = new boolean[8];
    // match log (sim/fit.sh reads it): raw inputs + raw outputs, one row per loop
    private MatchLog log;
    private double potRaw, camF, camL, camStale;
    private boolean camFrame;
    public static final String LOG_COLUMNS = "t,dt,volts,lsy,rsx,lt,rt,btn,x,y,head,potRaw,deg,target,rate,err,turretP,"
            + "driveL,driveR,flyVelD,flyVelS,flyTarget,flyP,intakeP,stagiuP,frame,camStale,tags,camF,camL,fx,fy,vx,vy,flags,cell,trim";

    // pose history, so a camera frame uses the pose from when it was taken
    private static final int H = 32;
    private final double[] hT = new double[H], hX = new double[H], hY = new double[H], hHead = new double[H], hDeg = new double[H], hFast = new double[H];
    private int hI;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        Calib.load();
        ShotTable.load();
        stanga = hardwareMap.dcMotor.get("stanga");
        dreapta = hardwareMap.dcMotor.get("dreapta");
        dreapta.setDirection(DcMotorSimple.Direction.REVERSE);
        intake = hardwareMap.dcMotor.get(SWAP_INTAKE_STAGIU ? "stagiu" : "intake");
        stagiu = hardwareMap.dcMotor.get(SWAP_INTAKE_STAGIU ? "intake" : "stagiu");
        intake.setDirection(INTAKE_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        stagiu.setDirection(STAGIU_REVERSED ? DcMotorSimple.Direction.FORWARD : DcMotorSimple.Direction.REVERSE);
        turret = hardwareMap.dcMotor.get("turret");
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        for (DcMotor m : new DcMotor[]{stanga, dreapta, intake, stagiu, turret})
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        pot = hardwareMap.get(AnalogInput.class, "potTurela");

        ll = hardwareMap.get(Limelight3A.class, "limelight");
        ll.setPollRateHz(100);
        ll.pipelineSwitch(PIPELINE);
        ll.start();

        odo = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        odo.setOffsets(-44.3, -6.6, DistanceUnit.MM);
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.REVERSED, GoBildaPinpointDriver.EncoderDirection.FORWARD);
        odo.resetPosAndIMU();                       // pose = 0,0,0 at INIT (keep the robot still)

        fw = new Flywheel(hardwareMap);
        power = new Power(hardwareMap);

        double a = Calib.turretDeg(Calib.V_LIMIT_MIN), b = Calib.turretDeg(Calib.V_LIMIT_MAX);
        minDeg = Math.min(a, b);
        maxDeg = Math.max(a, b);
        resetPot(pot.getVoltage());
        double cal = Calib.V_FRONT + 10 * Calib.V_RIGHT + 100 * Calib.V_BACK;
        if (cal != trimCal) { trimCal = cal; trimKnown = loadTrim(cal); }
    }

    /** The gear error learned in the last run, if the pot calibration is still the same one. false = nothing saved. */
    private static boolean loadTrim(double cal) {
        trim = 0;
        try {
            String[] v = ReadWriteFile.readFile(AppUtil.getInstance().getSettingsFile(TRIM_FILE)).trim().split("\\s+");
            double t = Double.parseDouble(v[1]);
            if (Math.abs(Double.parseDouble(v[0]) - cal) > 1e-6 || !(Math.abs(t) <= TRIM_MAX_DEG)) return false;
            trim = t;
            return true;
        } catch (Exception e) { return false; }
    }

    private static void saveTrim() {
        try { ReadWriteFile.writeFile(AppUtil.getInstance().getSettingsFile(TRIM_FILE), trimCal + " " + trim); } catch (Exception ignored) { }
    }

    /** Start the pot filter at this reading (INIT: the turret may be turned by hand before START). */
    private void resetPot(double v) {
        potV = goodV = v;
        deg = lastDeg = target = Calib.turretDeg(v);
        sinceGood = 0;
    }

    @Override
    public void init_loop() {
        telemetry.addData("ALLIANCE", red() ? "RED" : "BLUE");
        telemetry.addData("Intake / stagiu", "%s%s%s", SWAP_INTAKE_STAGIU ? "names SWAPPED  " : "",
                INTAKE_REVERSED ? "intake REVERSED  " : "", STAGIU_REVERSED ? "stagiu FORWARD" : "");
        telemetry.addData("Calibration", Calib.fromFile ? "loaded" : "DEFAULTS - run ROBOT CALIBRATION");
        telemetry.addData("Shot table", ShotTable.size() >= 2 ? ShotTable.size() + " points" : "none - fixed speed");
        telemetry.addData("Battery", "%.2f V", power.read());
        double v = pot.getVoltage();
        if (v >= 0.03 && v <= 3.25) resetPot(v);
        telemetry.addData("Pot", "%.3f V = %.0f deg  %s", v, Calib.turretDeg(v), v < 0.03 || v > 3.25 ? "NO SIGNAL: wire / port 'potTurela'"
                : v < 0.44 || v > 1.86 ? "OUTSIDE 0.46-1.84 V: pot gear slipped?" : "OK (turn the turret by hand: it must change)");
        telemetry.addData("Pot calibration", "FRONT %.3f  RIGHT %.3f  BACK %.3f V", Calib.V_FRONT, Calib.V_RIGHT, Calib.V_BACK);
        odo.update();
        Pose2D pose = odo.getPosition();
        boolean zero = Math.hypot(pose.getX(DistanceUnit.MM), pose.getY(DistanceUnit.MM)) < 50;   // logs: Y stuck at -8743 for 20 min
        telemetry.addData("Pinpoint", zero ? "OK" : "NOT ZERO: robot moved? INIT again. Still not zero: robot power OFF and ON");
        telemetry.update();
    }

    @Override
    public void start() {
        fw.setOn(true);
        presses();                                  // buttons held from INIT do not count
        clock.reset();
        MatchLog.NOTE = String.format(java.util.Locale.US,               // which code + dashboard values made this log
                "build 20 kP=%s kD=%s kS=%s kV=%s kI=%s LEAD_S=%s POT_CHECK=%s SOTM=%s FRONT=%s RIGHT=%s BACK=%s",
                kP, kD, kS, kV, kI, LEAD_S, POT_CHECK, SOTM, Calib.V_FRONT, Calib.V_RIGHT, Calib.V_BACK);
        log = new MatchLog(red() ? "lite_red" : "lite_blue", LOG_COLUMNS);
    }

    @Override
    public void loop() {
        double now = clock.milliseconds(), dt = (now - lastMs) / 1000.0;
        lastMs = now;
        if (dt <= 0) return;
        loopAvg += 0.05 * (dt * 1000 - loopAvg);
        double volts = power.read();
        boolean[] pr = presses();

        // ---------- drive ----------
        double fwd = gamepad1.left_stick_y, turn = -gamepad1.right_stick_x;
        double m = Math.max(1, Math.abs(fwd) + Math.abs(turn));
        double[] d = power.drive((fwd + turn) / m, (fwd - turn) / m, dt);
        stanga.setPower(d[0]);
        dreapta.setPower(d[1]);
        lastDrive = Math.max(Math.abs(d[0]), Math.abs(d[1]));

        // ---------- sensors ----------
        readOdometry(dt);
        readPot(dt);
        hT[hI] = now; hX[hI] = x; hY[hI] = y; hHead[hI] = head; hDeg[hI] = Calib.turretDeg(goodV);   // unfiltered (as SAFE)
        double w = Math.toDegrees(omega);
        hFast[hI] = Math.abs(turretVel + w) + FAST_PART * (Math.abs(turretVel) + Math.abs(w));
        hI = (hI + 1) % H;
        readCamera(now);                            // STEP 1
        otherSide();

        // ---------- buttons ----------
        if (pr[0]) { if (fixed) fixed = false; else setFixed("FRONT", Calib.V_FRONT); }
        if (pr[1]) setFixed("FRONT", Calib.V_FRONT);
        if (pr[2]) setFixed("BACK", Calib.V_BACK);
        if (pr[3]) setFixed("LEFT", Calib.V_LEFT);
        if (pr[4]) setFixed("RIGHT", Calib.V_RIGHT);
        if (pr[5]) fw.setOn(!fw.isOn());
        if (pr[6]) autoFire = !autoFire;
        if (pr[7]) frozen = !frozen;
        if (gamepad1.share) { haveAim = searching = false; cellBase = -1; nPts = lockSum = 0; tags = 0; turretOff = ""; stalls = 0; wrongLoops = 0; }

        // ---------- turret ----------
        boolean r2 = gamepad1.right_trigger > 0.5, driving = Math.hypot(vx, vy) > SLOW_MM_S;
        double pointCm = Math.hypot(fx - x, fy - y) / 10;             // robot -> CELL point
        boolean seenHere = Math.hypot(x - seenX, y - seenY) < 150                // tags were seen from this very spot,
                || pointCm > seenNear + 10 && pointCm < seenFar - 10;            // or from closer AND from farther
        searching &= !fixed && haveAim && !driving && (!r2 || seenHere);        // driving, or R2 where tags are not a must: back to the point
        aim(dt);                                    // STEPS 2-4 -> target, rate
        double err = target - deg;
        boolean slow = Math.abs(turretVel) <= HOLD_MAX_VEL;
        if (Math.abs(err) <= DEADBAND_DEG && slow) holding = true;                    // on target and stopped: hold
        else if (Math.abs(rate) > HOLD_MAX_RATE || (Math.abs(err) > HOLD_DEG && (++outLoops >= 3 || !slow && Math.abs(err) > 2 * HOLD_DEG))) holding = false;
        if (Math.abs(err) <= HOLD_DEG) outLoops = 0;                                  // target moves / left it (3 loops, or fast)
        double p = kV * rate + (holding ? 0 : kD * (rate - turretVel));              // holding: no noisy damping
        if (holding || err * iSum < 0) iSum = 0;                                      // on target / passed it
        else if (Math.abs(turretVel) < I_SLOW_DEG_S)                                  // stuck: push harder
            iSum = Math.max(-I_MAX / kI, Math.min(I_MAX / kI, iSum + err * dt));
        else iSum *= 0.8;                                                             // it moves: drain, or it overshoots
        if (!holding) p += kP * err + kS * Math.signum(err) * Math.min(1, Math.abs(err) / KS_FULL_DEG)
                + kI * iSum;
        p *= 12.0 / volts;                                          // same push on a full or a tired battery
        p = -Math.max(-MAX_POWER, Math.min(MAX_POWER, p));         // + deg (left) = lower pot volts
        if ((potV >= Calib.V_LIMIT_MAX && p > 0) || (potV <= Calib.V_LIMIT_MIN && p < 0)) p = 0;   // end stops
        // HARD GUARDS. Blocked -> no power, and no stuck / wrong-way counting (nothing is pushing).
        boolean potDead = deadLoops >= 3;                           // 0 V / 3.3 V for 3 loops: no signal
        // one bad pot loop: keep pushing on the last good angle. 2+ in a row: stop.
        boolean blocked = badLoops >= 2 || potDead || frozen || now < restUntil || !turretOff.isEmpty();
        if (blocked) { p = 0; stuckSince = now; stuckDeg = deg; }
        // jammed: high power but under 2 deg of motion for STUCK_MS -> rest; STUCK_LIMIT times -> OFF
        if (Math.abs(p) < STUCK_POWER || Math.abs(deg - stuckDeg) > 2) { stuckDeg = deg; stuckSince = now; }
        else if (now - stuckSince > STUCK_MS) {
            restUntil = now + STUCK_REST_MS; stuckSince = now;
            if (++stalls >= STUCK_LIMIT) turretOff = "stuck " + stalls + "x";
        }
        // wrong way: motor + must raise the pot volts. Uses the checked pot value (glitches ignored) and the NET move
        // since the push started (+200 ms: braking against coasting is normal). 3 loops in a row -> OFF.
        if (potOk) {
            if (Math.abs(lastP) > 0.4 && Math.signum(lastP) == pushSign) pushMs += dt * 1000; else pushMs = 0;
            pushSign = Math.signum(lastP);
            if (pushMs <= 200) { pushStartV = potV; wrongLoops = 0; }
            else if (-pushSign * (potV - pushStartV) > WRONG_WAY_V) wrongLoops++;
            else wrongLoops = 0;
            if (wrongLoops >= 3) {
                turretOff = String.format("WRONG WAY: power %+.1f, pot %.2f -> %.2f V (motor direction?)", pushSign, pushStartV, potV);
                p = 0;
            }
        }
        lastP = p;
        turret.setPower(p);

        // ---------- flywheel ----------
        if (r2) fw.setOn(true);
        if (fw.isOn() && !flyWasOn && fw.getVelocity() < 100) power.learnFromFlywheelStart();
        flyWasOn = fw.isOn();
        double speed = haveAim && ShotTable.size() >= 2 ? ShotTable.speedFor(aimDist) : Calib.SHOT_SPEED;
        if (Math.abs(speed - fw.getTarget()) > SPEED_DEADBAND) fw.setTarget(speed);
        fw.update(volts);

        // ---------- shoot ----------
        boolean onTarget = (fixed || haveAim && lockSum >= LOCK_SUM) && !searching && !saturated && badLoops < 2 && deadLoops == 0   // 1 spike: still ok; 0 V / 3.3 V: no angle
                && Math.abs(err) <= AIM_TOL_DEG;
        if (!onTarget) onSince = -1; else if (onSince < 0) onSince = now;
        // aimed at an empty spot (point wrong, or the HIVE tipped): search. While the robot drives, the odometry aim stays.
        boolean stare = !fixed && !frozen && onTarget && tags == 0;
        if (!stare || r2 || Math.abs(rate) > HOLD_MAX_RATE) stareSince = now;
        if (!stare || !seenHere || driving || now - lastCam > CAM_DEAD_MS) goneSince = now;
        if (now - stareSince > SEARCH_MS || now - goneSince > GONE_MS) { searching = true; scanMid = deg; scanAmp = SEARCH_DEG; scanEnds = 0; stareSince = goneSince = now; }
        boolean steady = onTarget && now - onSince >= AIM_SETTLE_MS;
        boolean slowEnough = !SOTM || Math.hypot(vx, vy) <= SOTM_MAX_MM_S;
        String why = !fw.isOn() ? "flywheel OFF (Square)"
                : frozen ? "turret FROZEN (R1): R2 shoots"
                : fixed ? "FIXED " + fixedName + ": R2 shoots"
                : now - lastCam > CAM_DEAD_MS ? "NO CAMERA: Touchpad = FIXED FRONT"
                : searching ? "NO TAGS: HIVE tipped? Other side!  L2 = shoot anyway"
                : !haveAim ? "scanning for tags"
                : tags < FIRE_MIN_TAGS ? "looking for tags"
                : saturated ? "turret at limit - turn robot"
                : !steady ? "aiming"
                : !slowEnough ? "too fast for SOTM"
                : !fw.isAtSpeed() ? "speeding up" : "FIRE";
        boolean auto = autoFire && why.equals("FIRE");
        boolean r2Ready = frozen || steady;                         // no CELL: the turret sweeps, a shot goes anywhere. L2 = shoot anyway
        boolean feed = fw.isAtSpeed() && (auto || (r2 && r2Ready));

        // ---------- intake + stagiu ----------
        boolean deadMan = gamepad1.left_trigger > 0.5;
        double in, st;
        if (gamepad1.circle)  { in = -1; st = -1; }
        else if (deadMan)     { in = feed || gamepad1.left_bumper ? 1 : 0; st = 1; }
        else if (feed)        { in = 1; st = 1; }
        else                  { in = gamepad1.left_bumper ? 1 : 0; st = 0; }
        intake.setPower(in);
        stagiu.setPower(st);

        // ---------- match log ----------
        boolean[] b = {gamepad1.touchpad, gamepad1.dpad_up, gamepad1.dpad_down, gamepad1.dpad_left, gamepad1.dpad_right,
                gamepad1.square, gamepad1.triangle, gamepad1.right_bumper, gamepad1.share, gamepad1.circle,
                gamepad1.left_bumper, gamepad1.cross};
        boolean[] f = {fw.isOn(), frozen, fixed, haveAim, steady, fw.isAtSpeed(), saturated, feed, autoFire, potOk, now < restUntil,
                odoFault, odoFrozen, holding};
        log.row(now, dt, volts, gamepad1.left_stick_y, gamepad1.right_stick_x, gamepad1.left_trigger, gamepad1.right_trigger,
                bits(b), rawX, rawY, rawHead, potRaw, deg, target, rate, err, p, d[0], d[1], fw.getVelD(), fw.getVelS(),
                fw.getTarget(), fw.getPower(), in, st, camFrame ? 1 : 0, camStale, tags, camF, camL, fx, fy, vx, vy, bits(f), cellBase, trim);

        // ---------- screen (10 times a second is enough, and keeps the loop fast) ----------
        if (now - lastScreen < 100) return;
        lastScreen = now;
        telemetry.addData("TURRET", !turretOff.isEmpty() ? "OFF: " + turretOff + " - Share to retry"
                : deadLoops >= 3 ? String.format("OFF: pot reads %.2f V = NO SIGNAL (wire / port 'potTurela')", potRaw)
                : fixed ? "FIXED " + fixedName : frozen ? "FROZEN (R1)" : haveAim && !searching ? "AIM" : "SCAN");
        telemetry.addData("AUTO-FIRE", autoFire ? "ON" : "OFF - hold R2");
        telemetry.addData("SHOOT", deadMan ? "L2 DEAD MAN" : r2 ? (feed ? "R2: FIRING" : "R2 waiting: " + why) : why);
        telemetry.addData("Speed", "%.0f / %.0f", fw.getVelocity(), fw.getTarget());
        telemetry.addData("Intake / stagiu", "%+.0f / %+.0f  (+ = in)%s", in, st, gamepad1.circle ? "  UNJAM: Circle held" : "");
        telemetry.addData("Tags / dist", "%d / %.0f cm%s", tags, aimDist, SOTM ? " (virtual)" : "");
        telemetry.addData("CELL", cellBase < 0 ? "none" : "tags " + cellBase + "-" + (cellBase + 3) + (fromLowered ? "  (worked out from the LOWERED CELL's tags)" : ""));
        telemetry.addData("Turret", "%.1f -> %.1f deg  err %.1f  pot %.3f V%s%s", deg, target, err, potRaw, potOk ? (potV < 0.44 || potV > 1.86 ? "  OUTSIDE 0.46-1.84 V: pot gear slipped?" : "") : "  POT BAD (glitch)",
                now < restUntil ? "  STUCK - resting" : stalls > 0 ? "  (stuck " + stalls + "x)" : "");
        telemetry.addData("Robot", "%.0f mm/s  %.0f deg/s%s", Math.hypot(vx, vy), Math.toDegrees(omega), odoFault ? "  ODOMETRY FAULT" : odoFrozen ? "  ODOMETRY FROZEN: check Pinpoint wire, restart robot" : "");
        telemetry.addData("Turret trim", "%+.1f deg%s", trim, !trimKnown ? "  (learning: drive around)" : Math.abs(trim) > 8 ? "  POT GEAR SLIPPED or bad FRONT: run ROBOT CALIBRATION" : "  OK");
        telemetry.addData("Loop", "%.1f ms   battery %.2f V", loopAvg, volts);
        telemetry.addData("Log", log == null || log.file.isEmpty() ? "NOT WRITING" : log.file);
        telemetry.update();
    }

    // ===================== STEPS 2-4: where to point the turret =====================

    private void aim(double dt) {
        rate = 0;
        saturated = false;
        if (fixed) { target = clampDeg(Calib.turretDeg(fixedV) - (trimKnown ? trim : 0)); return; }
        if (!haveAim || searching) {                                // no CELL: sweep
            double lo = searching ? Math.max(minDeg, scanMid - scanAmp) : minDeg, hi = searching ? Math.min(maxDeg, scanMid + scanAmp) : maxDeg;
            if (scanDir > 0 ? deg >= hi - 5 : deg <= lo + 5) {      // the TURRET reached the end
                if (searching && ++scanEnds == 2) scanAmp = 360;    // looked at both sides of the point: go on, to the real end
                else scanDir = -scanDir;
            }
            target = clampDeg(target + scanDir * SCAN_DEG_S * dt);
            rate = scanDir * SCAN_DEG_S;
            return;
        }
        // STEP 4: virtual CELL. Flight time depends on distance, distance on the point: 3 rounds is plenty.
        double ax = fx, ay = fy;
        if (SOTM) for (int i = 0; i < 3; i++) {
            double tof = TOF_S + TOF_S_PER_M * Math.hypot(ax - x, ay - y) / 1000;
            ax = fx - vx * tof;
            ay = fy - vy * tof;
        }
        double dx = ax - x, dy = ay - y, r2 = Math.max(dx * dx + dy * dy, 1);
        aimDist = Math.sqrt(r2) / 10;
        // STEP 2: angle to the point, robot frame
        double want = AngleUnit.normalizeDegrees(Math.toDegrees(Math.atan2(dy, dx) - head) - trim);
        target = reachable(want);
        saturated = Math.abs(AngleUnit.normalizeDegrees(want - target)) > 0.5;
        // STEP 3: how fast that angle changes = the point drifting across (driving) minus the robot's turn
        if (saturated) return;
        rate = Math.toDegrees((dy * vx - dx * vy) / r2 - omega);
        if (Math.abs(target - deg) < 10)                            // tracking (not a big swing): lead, the turret is a bit late
            target = clampDeg(target + Math.max(-LEAD_MAX_DEG, Math.min(LEAD_MAX_DEG, rate * LEAD_S)));
    }

    // ===================== sensors =====================

    private void readOdometry(double dt) {
        odo.update();
        Pose2D pose = odo.getPosition();
        double px = pose.getX(DistanceUnit.MM), py = pose.getY(DistanceUnit.MM), h = pose.getHeading(AngleUnit.RADIANS);
        GoBildaPinpointDriver.DeviceStatus s = odo.getDeviceStatus();
        odoFault = s.name().startsWith("FAULT");
        boolean same = px == rawX && py == rawY && h == rawHead;
        rawX = px; rawY = py; rawHead = h;
        px += PIVOT_FWD_MM * Math.cos(h);                            // tracking point -> turret pivot
        py += PIVOT_FWD_MM * Math.sin(h);
        if (odoFirst) { x = px; y = py; head = h; odoFirst = false; }   // no fake speed from the old pose
        double w = AngleUnit.normalizeRadians(h - head) / dt, ux = (px - x) / dt, uy = (py - y) / dt;
        boolean flagged = s == GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ;
        boolean good = !flagged && Math.hypot(ux, uy) < MAX_ROBOT_MM_S && Math.abs(w) < Math.toRadians(MAX_ROBOT_DEG_S);
        if (good) {
            omega += OMEGA_ALPHA * (w - omega);
            vx += VEL_ALPHA * (ux - vx);
            vy += VEL_ALPHA * (uy - vy);
        }
        if (good || !flagged && odoBad >= 2 && !Double.isNaN(px + py + h)) {
            if (!good) { nPts = lockSum = rowN = 0; refT = -1e9; seenX = 1e9; }   // the pose really jumped: find the CELL again
            x = px; y = py; head = h; odoBad = 0;
        } else if (++odoBad < 3) {                                    // bad read: move on with the last speeds
            x += vx * dt; y += vy * dt; head = AngleUnit.normalizeRadians(head + omega * dt);
        } else vx = vy = omega = 0;                                   // no good read for 3 loops: stand still
        // frozen: the drive pushes but the pose does not change at all (Pinpoint not answering / pods unplugged)
        double now = clock.milliseconds();
        if (!same || lastDrive < 0.3) odoStillSince = now;
        else if (now - odoStillSince > ODO_FROZEN_MS) odoFrozen = true;
        if (!same) odoFrozen = false;
        if (odoFrozen) { vx = vy = omega = 0; }
    }

    /** Pot -> turret angle. A jump the turret could not make is ignored for 2 loops (bad contact); the 3rd time it is real. */
    private void readPot(double dt) {
        double raw = potRaw = pot.getVoltage();
        deadLoops = raw < 0.03 || raw > 3.25 ? deadLoops + 1 : 0;
        sinceGood += dt;                                            // time since the last good reading
        double vMax = holding ? 0 : POT_MAX_V_S;                    // holding = braked: it can not move (logs: 99 % under 6 mV)
        boolean bad = Math.abs(raw - goodV) > vMax * sinceGood + 0.02   // faster than the turret can move
                || POT_CHECK && (raw < 0.03 || raw > 3.25 || Math.abs(raw - potV) > GLITCH_V);
        if (bad && raw >= 0.03 && raw <= 3.25 && ++badLoops >= 3) {                    // 3 in a row: it is real
            potV = raw; lastDeg = Calib.turretDeg(raw); bad = false;                    // (no fake speed from the jump)
        }
        potOk = !bad;
        if (bad) return;
        badLoops = 0;
        double span = sinceGood;                                    // more than 1 loop after a bad reading
        goodV = raw;
        sinceGood = 0;
        potV += POT_ALPHA * (raw - potV);
        deg = Calib.turretDeg(potV);
        turretVel += 0.5 * ((deg - lastDeg) / span - turretVel);
        lastDeg = deg;
    }

    /** STEP 1: new frame with our CELL -> field point (fx, fy), using the pose when the picture was taken. */
    private void readCamera(double now) {
        camFrame = false;
        if (now - lastSeen > LOST_MS) {
            tags = 0;
            if (haveAim && lockSum < LOCK_SUM) { haveAim = searching = false; cellBase = -1; }   // seen for a moment only: not a lock
        }
        LLResult r = ll.getLatestResult();
        if (r == null) return;
        double stale = r.getStaleness();
        // NEW PICTURE = the Limelight's own time stamp changed. getStaleness() counts from the last time the hub ASKED (every
        // 10 ms), so it also drops for the same old picture, and it misses new ones. Only used if there is no stamp.
        double stamp = r.getTimestamp();
        boolean fresh = stamp > 0 ? stamp != lastStamp : stale < lastStale;
        lastStamp = stamp;
        lastStale = stale;
        if (fresh) lastCam = now;                                   // the camera works (it may see nothing)
        if (!fresh || !r.isValid()) return;
        CellVision.Cell up = CellVision.raised(r, cellBase, Calib.CAM_PITCH_DEG, Calib.DIST_SCALE, red() ? new int[]{30, 34} : new int[]{38, 42});
        if (up == null || !potOk) return;
        // the other CELL is up now = the HIVE tipped and we came to its other side. OTHER_FRAMES in a row: aim at that one
        if (cellBase < 0 || up.base == cellBase) otherN = 0;
        else if (++otherN < OTHER_FRAMES) return;
        double[] c = up.c;
        double tFrame = now - stale - r.getCaptureLatency() - r.getTargetingLatency();
        camFrame = true; camF = c[0]; camL = c[1]; camStale = now - tFrame;
        int j = (hI - 1 + H) % H;
        for (int s = 0; s < H - 1 && hT[j] > tFrame; s++) j = (j - 1 + H) % H;   // last loop before the picture
        int k = (j + 1) % H;                                        // first loop after it (if there is one yet)
        boolean after = k != hI && hT[k] > hT[j];
        double u = after ? Math.max(0, Math.min(1, (tFrame - hT[j]) / (hT[k] - hT[j]))) : 0;
        tags = up.n;
        fromLowered = up.fromLowered;
        lastSeen = now;
        int base = up.base;
        if (haveAim && Math.max(hFast[j], after ? hFast[k] : 0) > FAST_DEG_S) return;   // swinging: tags count, the point stays
        // pose + turret AT the picture time: in between the two loops (a loop is ~20 ms: at 100 deg/s that is 2 deg)
        double px = hX[j] + u * (hX[k] - hX[j]), py = hY[j] + u * (hY[k] - hY[j]);
        double a = hHead[j] + u * AngleUnit.normalizeRadians(hHead[k] - hHead[j])
                + Math.toRadians(hDeg[j] + u * (hDeg[k] - hDeg[j]));   // turret direction on the field then
        if (!up.fromLowered) learnTrim(tFrame, base, px, py, c[0] * Math.cos(a) - c[1] * Math.sin(a), c[0] * Math.sin(a) + c[1] * Math.cos(a));
        a += Math.toRadians(trim);
        double nx = px + c[0] * Math.cos(a) - c[1] * Math.sin(a);
        double ny = py + c[0] * Math.sin(a) + c[1] * Math.cos(a);
        if (!haveAim || searching || base != cellBase) nPts = lockSum = 0;         // new CELL: start the list again
        if (base != cellBase) rowN = 0;
        if (up.row != null) {                                       // upright tags: the row runs to our right, so "out" = toward us
            double rx = up.row[0] * Math.cos(a) - up.row[1] * Math.sin(a), ry = up.row[0] * Math.sin(a) + up.row[1] * Math.cos(a);
            double g = Math.max(0.05, 1.0 / ++rowN);
            outX += g * (ry - outX);
            outY += g * (-rx - outY);
        }
        int keep = Math.max(1, Math.min(9, CELL_FRAMES));
        if (nPts < keep) nPts++;
        lockSum = Math.min(LOCK_SUM, lockSum + (tags >= 2 ? 4 : 1));
        for (int i = nPts - 1; i > 0; i--) { ptX[i] = ptX[i - 1]; ptY[i] = ptY[i - 1]; }   // newest first
        ptX[0] = nx; ptY[0] = ny;
        fx = median(ptX, nPts);
        fy = median(ptY, nPts);
        cellBase = base;
        haveAim = true;
        searching = false;
        if (tags >= 2) { double d = Math.hypot(fx - x, fy - y) / 10; seenNear = Math.min(seenNear, d); seenFar = Math.max(seenFar, d); seenX = x; seenY = y; }
    }

    /** We drove past the HIVE: take the CELL on our side (its point is worked out, the camera then corrects it). */
    private void otherSide() {
        double len = Math.hypot(outX, outY);
        if (!haveAim || searching || rowN < ROW_FRAMES || len < 0.9) return;
        double ox = outX / len, oy = outY / len, d = CellVision.CELL_TO_CELL_MM;
        if ((x - fx) * ox + (y - fy) * oy + d / 2 > -SIDE_MM) return;   // from the middle of the HIVE, + = the side of our CELL
        fx -= ox * d;
        fy -= oy * d;
        outX = -outX;
        outY = -outY;
        cellBase = (red() ? 30 + 34 : 38 + 42) - cellBase;
        nPts = 0;
    }

    /** px, py = turret pivot; qx, qy = pivot -> CELL on the field if the pot angle were right. See TRIM at the top. */
    private void learnTrim(double t, int base, double px, double py, double qx, double qy) {
        if (!LEARN_TRIM) { trim = 0; return; }
        if (base != refBase || t - refT > 4000) { refBase = base; refT = t; refX = px; refY = py; refQx = qx; refQy = qy; return; }
        double mx = refX - px, my = refY - py, cx = qx - refQx, cy = qy - refQy;   // both should be the same arrow
        double ratio = Math.hypot(cx, cy) / Math.max(1, Math.hypot(mx, my));
        double e = AngleUnit.normalizeDegrees(Math.toDegrees(Math.atan2(my, mx) - Math.atan2(cy, cx)));
        if (Math.hypot(mx, my) < TRIM_MOVE_MM || ratio < 0.75 || ratio > 1.33 || Math.abs(e) > TRIM_MAX_DEG) return;
        trim += Math.max(-0.3, Math.min(0.3, TRIM_GAIN * (e - trim)));
        if (++trimN >= 40) trimKnown = true;
    }

    // ===================== small helpers =====================

    private void setFixed(String name, double volts) { fixed = true; fixedName = name; fixedV = volts; }

    private double clampDeg(double a) { return Math.max(minDeg, Math.min(maxDeg, a)); }

    /** Turret angle for want (tries want and want +/- 360). In the dead zone: the end the turret is at,
     *  until the other end is WRAP_HYST_DEG nearer. Without this the turret slams 258 deg end to end. */
    private double reachable(double want) {
        for (int k = -1; k <= 1; k++) { double a = want + 360.0 * k; if (a >= minDeg && a <= maxDeg) return a; }
        double toMax = Math.abs(AngleUnit.normalizeDegrees(want - maxDeg)), toMin = Math.abs(AngleUnit.normalizeDegrees(want - minDeg));
        if (Math.abs(deg - maxDeg) < Math.abs(deg - minDeg)) return toMax <= toMin + WRAP_HYST_DEG ? maxDeg : minDeg;
        return toMin <= toMax + WRAP_HYST_DEG ? minDeg : maxDeg;
    }

    private static double median(double[] a, int n) {
        double[] s = java.util.Arrays.copyOf(a, n);
        java.util.Arrays.sort(s);
        return n % 2 == 1 ? s[n / 2] : (s[n / 2 - 1] + s[n / 2]) / 2;
    }

    private static int bits(boolean[] b) { int v = 0; for (int i = 0; i < b.length; i++) if (b[i]) v |= 1 << i; return v; }

    /** Pressed this loop: touchpad, up, down, left, right, square, triangle, R1. */
    private boolean[] presses() {
        boolean[] b = {gamepad1.touchpad, gamepad1.dpad_up, gamepad1.dpad_down, gamepad1.dpad_left,
                gamepad1.dpad_right, gamepad1.square, gamepad1.triangle, gamepad1.right_bumper};
        boolean[] e = new boolean[b.length];
        for (int i = 0; i < b.length; i++) { e[i] = b[i] && !prev[i]; prev[i] = b[i]; }
        return e;
    }

    @Override
    public void stop() {
        if (log != null) log.close();
        if (trimN >= 40) saveTrim();
        for (DcMotor mo : new DcMotor[]{stanga, dreapta, intake, stagiu, turret}) if (mo != null) mo.setPower(0);
        if (fw != null) fw.stop();
        if (ll != null) ll.stop();
    }
}
