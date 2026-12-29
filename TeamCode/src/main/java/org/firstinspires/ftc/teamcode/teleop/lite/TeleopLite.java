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

import java.util.Arrays;

/*
 * TELEOP LITE: same buttons as TELEOP SAFE, one file for both alliances (TeleopLiteRed / TeleopLiteBlue).
 *
 * HOW IT AIMS (one path, read top to bottom in loop()):
 *   STEP 1  Camera frame -> center of the RAISED CELL as a FIELD point. Uses the pose from when the picture was taken.
 *           The lowered CELL's tags are seen too, but upside down (CellVision.raised). The practice HIVE needs its tag
 *           stickers as in the manual: from the open side the IDs must go UP from left to right.
 *   STEP 2  Every loop: turret angle to that point from the odometry pose. The camera only corrects the point.
 *           No odometry? The pose freezes, the camera keeps moving the point -> it aims on the camera alone.
 *   STEP 3  Look ahead: a new motor power moves the turret only ~60 ms later. So the code works out where the turret and the
 *           CELL will be then (powers already sent, robot motion, what the drive was just told) and pushes on THAT error.
 *   STEP 4  Shoot while moving (SOTM): the ball keeps the robot's speed. Aim at a "virtual" CELL:
 *           CELL - robot velocity x ball flight time. Flywheel speed uses the virtual distance too.
 *           Set SOTM = false to turn it off. MEASURE TOF_S / TOF_S_PER_M (slow-motion video).
 *
 * TUNE THE TURRET (Dashboard, robot on the field, in this order). The defaults come from the 21 Dec logs:
 *   1. It shakes or overshoots: kPos down (14 -> 8). Still shakes: DELAY_S up (0.038 -> 0.05).
 *   2. It is late while you turn: kPos up (to 18).
 *   3. It stops short: kS up a little. It must stay under the friction.
 *   4. TOF: film shots in slow motion, ball flight time at 2 distances -> TOF_S, TOF_S_PER_M.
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

    // ---- turret control (build 21): a small model of the turret motor, numbers from the 21 Dec logs ----
    // A power works DELAY_S after it was sent (hub, motor, gear play), then the speed follows with MOTOR_TAU_S. Full power at
    // 12 V = MOTOR_DEG_S; the code corrects that number while the turret moves (motorK).
    // speed wanted = speed of the CELL + kPos * error, both DELAY_S from now. kAcc: extra push to change the speed.
    public static double MOTOR_DEG_S = 520, MOTOR_TAU_S = 0.022, DELAY_S = 0.038, MOTOR_FRIC = 0.10;
    // kS: UNDER the turret friction (logs: 0.08-0.13; best on the robot: 0.075).
    public static double kPos = 14, kAcc = 0.5, kS = 0.075;
    // Friction while it moves: starts at kS, learned from the lag (fric). Stuck: TAPS of 20-80 ms instead of a growing push. A push that
    // grows until it breaks loose is seen ~60 ms late = 10 deg too far. A tap can only move it a few degrees. It learns how hard (tapP).
    public static double FRIC_LEARN = 0.02, FRIC_MAX = 0.2, TAP_START = 0.16, TAP_MAX = 0.6, TAP_WAIT_MS = 90, TAP_DEG = 6, TAP_RATE = 12;
    public static double REST_DEG = 1.8, REST_MS = 130;       // the pot moved less than this in that time = the turret stands
    public static double DEADBAND_DEG = 0.75, MAX_POWER = 1;
    // NO WIGGLE: on target (inside DEADBAND) AND slow (under HOLD_MAX_VEL) the turret HOLDS: no push until the
    // error passes HOLD_DEG (3 loops; at once if it moves and is over 2 x HOLD_DEG: one noisy reading must not end the hold).
    // Passing the target at speed is NOT on target: the brake (kD) stays on.
    // (log 15:41: it held at 250 deg/s, coasted 14 deg past, pushed back, held again = the shake)
    public static double HOLD_DEG = 1.5, HOLD_MAX_RATE = 6, HOLD_MAX_VEL = 60;
    public static double STUCK_POWER = 0.45, STUCK_MS = 700, STUCK_REST_MS = 500;   // jammed: rest the motor
    public static double POT_ALPHA = 0.6;          // pot smoothing (1 = none). Lower = smoother but later.
    public static double POT_TRUST = 0.5, POT_TRUST_V = 0.22;   // how much of a surprise goes into angle / speed (rest: motor model)
    public static double GLITCH_V = 0.4;           // pot jump bigger than this in one loop = bad reading
    // ALWAYS ON: a reading farther from where the motor model has the turret than GATE_DEG (+ GATE_S x its speed) is a bad reading.
    // Logs: 1-loop spikes of 0.02-3 V (~1 per 10 s). The turret then runs on the model.
    public static double GATE_DEG = 6, GATE_S = 0.04;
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
    public static double GONE_MS = 2500, TIP_MS = 200, SEARCH_FAR_MS = 8000, SEARCH_DEG = 35, SLOW_MM_S = 400, SLOW_DEG_S = 30, CAM_DEAD_MS = 1000;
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
    // PINPOINT STUCK (21 Dec: Y at -8743 mm for 20 minutes, later X too): a number that does not change although the drive motors
    // must have moved the robot by STUCK_MM (nothing at all changes: 3 loops). Then that number comes from the drive motors, the camera
    // corrects it, and the screen says ODOMETRY FROZEN. When the Pinpoint is back (or restarts at 0) the pose goes on without a jump.
    public static double STUCK_MM = 120, COMPASS = 0.35, COMPASS_RATE = 0.7;
    // DRIVE MODEL: speed at full power (after friction), learned while driving. Used to look ahead and when the Pinpoint is stuck.
    public static double DRIVE_MM_S = 1550, DRIVE_DEG_S = 290, DRIVE_FRIC = 0.14, TURN_FRIC = 0.30, DRIVE_TAU_S = 0.2;
    // PINPOINT BAD READS (logs: X, Y or heading 0 or garbage for one loop) = the big jumps. Faster than the robot can go
    // = bad: the pose moves on with the last speeds. 3 in a row = the Pinpoint started again: go on from where we are.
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
    // On target = the ball passes within AIM_SIDE_MM of the middle of the CELL (opening 510 mm wide): 5 deg at 1.3 m, 3 deg at 2.3 m.
    public static double AIM_SIDE_MM = 120, AIM_TOL_MIN = 2, AIM_TOL_MAX = 6, AIM_SETTLE_MS = 60, SPEED_DEADBAND = 10;
    public static int FIRE_MIN_TAGS = 2;
    public static double APART_DEG = 6, SIDE_MAX_DEG = 75;   // more to the side of the CELL than this: R2 waits (L2 shoots anyway)
    // ---- shoot while moving ----
    public static boolean SOTM = true;
    public static double TOF_S = 0.25, TOF_S_PER_M = 0.15;   // ball flight time = TOF_S + TOF_S_PER_M * meters
    public static double VEL_ALPHA = 0.5, OMEGA_ALPHA = 0.5; // how much a Pinpoint speed counts against the drive model (1 = only the Pinpoint)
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
    private boolean odoFault, odoFrozen, odoFirst = true, deadX, deadY, deadH, jam;
    private int odoBad, stillH;
    private double bX, bY, bH, eX, eY, eH, gX, gY, gH, span;       // tracking point at the last good read, moved since then; that raw read
    private double vFwd, vSide, wantX, wantY, jamU;                // speed of the tracking point along / across the robot, mm/s
    private int apart;
    private double wFix, vModel, wModel, uF, uT, uF0, uT0, uSince;       // drive model: speeds, powers (part of 12 V), last change
    private double fric, tapP, motorK = 1;                         // learned in this OpMode: turret friction, power of a tap that moves it, real / default motor speed
    private int tapFails, sameBad;
    private double wrongAt = -1, wrongV, wrongSign;
    private boolean tapOn;
    private static double driveV = 1, driveW = 1;                  // learned: real / default speed of the drive and of its turns
    private double jamT = -1e9, jamX, jamY, jamQx, jamQy;
    private int cellBase = -1, nPts, otherN, lockSum;
    private final double[] ptX = new double[9], ptY = new double[9];
    // turret (deg, + = left, 0 = front)
    private double potV, goodV, deg, turretVel, target, ahead, rate, minDeg, maxDeg, scanDir = 1, mid;
    private boolean potOk = true, saturated, holding;
    private final double[] cT = new double[32], cP = new double[32];   // turret powers sent (+ = left, part of 12 V) and when
    private int cI;
    private final double[] pots = new double[5];
    private int potI;
    private double should, pushAt, restDeg, restAt, potWas, badSeen;
    private int restOut;
    private boolean resting;                                // it should move but the pot stands still
    private double simDeg, simVel;                          // result of simulate()
    private int badLoops, deadLoops, wrongLoops, outLoops, stalls;
    private double lastP, pushMs, pushGap, pushSign;
    private double tapEnd, tapNext, tapDeg, stuckDeg, stuckSince = -1, restUntil, lastScreen, pushStartV;
    private String turretOff = "";                          // not empty = turret OFF until Share, and why
    // CELL
    private boolean haveAim, searching, fromLowered;
    private double stareSince, goneSince, scanMid, scanAmp, lastCam = -1e9, seenNear = 1e9, seenFar = 0, seenSide = 0, seenX = 1e9, seenY = 1e9, refT = -1e9, refX, refY, refQx, refQy;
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
    private boolean hNew = true;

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
        fric = kS;
        tapP = TAP_START;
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
        Arrays.fill(pots, v);
        restDeg = mid = potWas = Calib.turretDeg(v);
        deg = target = ahead = Calib.turretDeg(v);
        turretVel = 0;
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
                "build 21 kPos=%s kAcc=%s kS=%s MOTOR_DEG_S=%s DELAY_S=%s MOTOR_TAU_S=%s POT_CHECK=%s SOTM=%s FRONT=%s RIGHT=%s BACK=%s",
                kPos, kAcc, kS, MOTOR_DEG_S, DELAY_S, MOTOR_TAU_S, POT_CHECK, SOTM, Calib.V_FRONT, Calib.V_RIGHT, Calib.V_BACK);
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

        // ---------- sensors ----------
        driveModel(now, dt, -(d[0] + d[1]) / 2 * volts / 12, (d[0] - d[1]) / 2 * volts / 12);
        readOdometry(dt);
        readPot(now, dt);
        if (hNew) {                                  // the first pictures are older than the first loop: they need a real pose too, not 0, 0, 0
            hNew = false;
            for (int i = 0; i < H; i++) { hT[i] = -1e6; hX[i] = x; hY[i] = y; hHead[i] = head; hDeg[i] = deg; }
        }
        hT[hI] = now; hX[hI] = x; hY[hI] = y; hHead[hI] = head; hDeg[hI] = deg;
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
        if (gamepad1.share) { haveAim = searching = false; cellBase = -1; nPts = lockSum = 0; tags = 0; turretOff = ""; stalls = 0; wrongLoops = 0; wrongAt = -1; }

        // ---------- turret ----------
        boolean r2 = gamepad1.right_trigger > 0.5, driving = Math.hypot(vx, vy) > SLOW_MM_S || Math.abs(omega) > Math.toRadians(SLOW_DEG_S);
        double pointCm = Math.hypot(fx - x, fy - y) / 10;             // robot -> CELL point
        boolean sameSpot = Math.hypot(x - seenX, y - seenY) < 150, seenHere = sameSpot   // tags were seen from this very spot,
                || pointCm > seenNear + 10 && pointCm < seenFar - 10             // or from closer AND from farther AND from more to the side
                && (rowN < ROW_FRAMES || sideAngle() < seenSide - 5);
        searching &= !fixed && haveAim && !driving && (!r2 || seenHere);        // driving, or R2 where tags are not a must: back to the point
        aim(dt);                                    // STEPS 2-4 -> target, rate, ahead (= target DELAY_S from now)
        double err = target - deg;
        boolean slow = Math.abs(turretVel) <= HOLD_MAX_VEL;
        boolean stands = now - restAt > 100;                                          // the pot has not moved for 0.1 s
        if (Math.abs(rate) <= HOLD_MAX_RATE && (Math.abs(err) <= DEADBAND_DEG && slow || stands && Math.abs(err) <= HOLD_DEG)) holding = true;   // on target and stopped: hold
        else if (Math.abs(rate) > HOLD_MAX_RATE || (Math.abs(err) > HOLD_DEG && (++outLoops >= 3 || !slow && Math.abs(err) > 2 * HOLD_DEG))) holding = false;
        if (Math.abs(err) <= HOLD_DEG) outLoops = 0;                                  // target moves / left it (3 loops, or fast)
        simulate(now, now + DELAY_S * 1000, deg, turretVel);        // the turret when a power sent now starts to work
        double full = MOTOR_DEG_S * motorK, miss = ahead - simDeg;
        double want = Math.max(-full, Math.min(full, rate + kPos * miss));   // turret speed wanted then
        if (!holding && Math.abs(want) > 15 && turretVel * want > 0 && Math.abs(turretVel) > 15 && Math.abs(miss) < 10)   // it moves: late = more friction than we think
            fric = Math.max(kS / 2, Math.min(FRIC_MAX, fric + FRIC_LEARN * dt * Math.max(-4, Math.min(4, miss * Math.signum(want)))));
        double p = holding ? 0 : (want + kAcc * (want - simVel)) / full + fric * Math.max(-1, Math.min(1, want / 25));
        if (!holding && Math.abs(rate) < TAP_RATE && (resting || stands && (tapOn || Math.abs(miss) < TAP_DEG))) {
            if (now >= tapNext) {
                if (tapOn && Math.abs(mid - tapDeg) < 0.8) {        // the last tap did not move it: harder
                    if (tapP >= TAP_MAX) tapFails++;
                    tapP = Math.min(TAP_MAX, tapP + 0.03);
                } else tapFails = 0;
                tapOn = true;
                tapDeg = mid;
                tapEnd = now + Math.max(10, Math.min(70, 1000 * Math.abs(miss) / (Math.max(0.04, tapP - MOTOR_FRIC) * full)));
                tapNext = tapEnd + TAP_WAIT_MS;
            }
            p = now < tapEnd ? Math.signum(miss) * tapP : 0;
        } else {
            if (tapOn && Math.abs(mid - tapDeg) > 4) tapP = Math.max(0.12, tapP - 0.02);   // too hard
            tapOn = false;
            tapNext = 0;
        }
        p *= 12.0 / volts;                                          // same push on a full or a tired battery
        p = -Math.max(-MAX_POWER, Math.min(MAX_POWER, p));         // + deg (left) = lower pot volts
        if ((potV >= Calib.V_LIMIT_MAX && p > 0) || (potV <= Calib.V_LIMIT_MIN && p < 0)) p = 0;   // end stops
        // HARD GUARDS. Blocked -> no power, and no stuck / wrong-way counting (nothing is pushing).
        boolean potDead = deadLoops >= 3;                           // 0 V / 3.3 V for 3 loops: no signal
        // one bad pot loop: keep pushing on the last good angle. 2+ in a row: stop.
        boolean blocked = badLoops >= 2 || potDead || frozen || now < restUntil || !turretOff.isEmpty();
        if (blocked) { p = 0; stuckSince = now; stuckDeg = mid; }
        // jammed: high power but under 2 deg of motion for STUCK_MS -> rest; STUCK_LIMIT times -> OFF
        if (Math.abs(p) < STUCK_POWER || Math.abs(mid - stuckDeg) > 2) { stuckDeg = mid; stuckSince = now; }
        else if (now - stuckSince > STUCK_MS) {
            restUntil = now + STUCK_REST_MS; stuckSince = now;
            if (++stalls >= STUCK_LIMIT) turretOff = "stuck " + stalls + "x";
        }
        // wrong way: motor + must raise the pot volts. Uses the pot alone (middle of the last 5 readings, so spikes do not count) and the
        // NET move since the push started (+120 ms: braking against coasting is normal). 4 loops in a row -> rest, look again, OFF if it is true.
        if (!potDead) {
            double v5 = median(pots, pots.length);
            pushGap = lastP == 0 ? pushGap + dt * 1000 : 0;          // rejected readings stop the push for a loop or two: it still counts as one push
            if (Math.abs(lastP) > 0.3 && Math.signum(lastP) == pushSign) pushMs += dt * 1000;
            else if (lastP != 0 || pushGap > 80) pushMs = 0;
            if (lastP != 0) pushSign = Math.signum(lastP);
            if (pushMs <= 120) { pushStartV = v5; wrongLoops = 0; }
            else if (-pushSign * (v5 - pushStartV) > WRONG_WAY_V) wrongLoops++;
            else wrongLoops = 0;
            if (wrongLoops >= 4 && wrongAt < 0) {                   // looks wrong: stop pushing for 0.13 s, then look where it really is
                wrongAt = now; wrongV = pushStartV; wrongSign = pushSign;
                restUntil = now + 130;
                p = 0;
            }
            if (wrongAt >= 0 && now - wrongAt >= 130) {             // a pot fault is over by now, a backwards motor has really moved it
                if (-wrongSign * (v5 - wrongV) > WRONG_WAY_V) turretOff = String.format("WRONG WAY: power %+.1f, pot %.2f -> %.2f V (motor direction?)", wrongSign, wrongV, v5);
                wrongAt = -1; pushMs = 0; wrongLoops = 0;
                p = 0;
            }
        }
        if (tapFails >= 5) { stalls = STUCK_LIMIT; tapFails = 0; turretOff = "stuck " + STUCK_LIMIT + "x"; p = 0; tapP = TAP_START; }   // hard taps, no motion
        lastP = p;
        turret.setPower(p);
        cT[cI] = now; cP[cI] = -p * volts / 12; cI = (cI + 1) % cT.length;

        // ---------- flywheel ----------
        if (r2) fw.setOn(true);
        if (fw.isOn() && !flyWasOn && fw.getVelocity() < 100) power.learnFromFlywheelStart();
        flyWasOn = fw.isOn();
        double speed = haveAim && ShotTable.size() >= 2 ? ShotTable.speedFor(aimDist) : Calib.SHOT_SPEED;
        if (Math.abs(speed - fw.getTarget()) > SPEED_DEADBAND) fw.setTarget(speed);
        fw.update(volts);

        // ---------- shoot ----------
        boolean onTarget = (fixed || haveAim && lockSum >= LOCK_SUM && otherN == 0) && !searching && !saturated && badLoops < 2 && deadLoops == 0   // 1 spike: still ok; 0 V / 3.3 V: no angle
                && apart < 2 && Math.abs(err) <= Math.max(AIM_TOL_MIN, Math.min(AIM_TOL_MAX, Math.toDegrees(Math.atan2(AIM_SIDE_MM, 10 * Math.max(1, aimDist)))));
        if (!onTarget) onSince = -1; else if (onSince < 0) onSince = now;
        // aimed at an empty spot (point wrong, or the HIVE tipped): search. While the robot drives, the odometry aim stays.
        boolean behind = !fixed && haveAim && rowN >= ROW_FRAMES && sideAngle() > SIDE_MAX_DEG;      // no ball can go in from here
        boolean stare = !fixed && !frozen && onTarget && tags == 0;
        if (!stare || r2 || Math.abs(rate) > HOLD_MAX_RATE) stareSince = now;
        if (!stare || !seenHere || driving || now - lastCam > CAM_DEAD_MS) goneSince = now;
        if (now - stareSince > (seenHere ? SEARCH_MS : SEARCH_FAR_MS) || now - goneSince > GONE_MS) { searching = true; scanMid = deg; scanAmp = SEARCH_DEG; scanEnds = 0; stareSince = goneSince = now; }
        boolean steady = onTarget && now - onSince >= AIM_SETTLE_MS;
        boolean slowEnough = !SOTM || Math.hypot(vx, vy) <= SOTM_MAX_MM_S;
        // we just saw the tags from this very spot, nothing moves, and now they are gone: the HIVE tips. Do not shoot at the old CELL
        boolean tipping = !fixed && sameSpot && !driving && Math.abs(turretVel) < 40 && now - lastSeen > TIP_MS
                && lastCam - lastSeen > TIP_MS;                          // the camera works, it just sees no tags
        String why = !fw.isOn() ? "flywheel OFF (Square)"
                : frozen ? "turret FROZEN (R1): R2 shoots"
                : fixed ? "FIXED " + fixedName + ": R2 shoots"
                : now - lastCam > CAM_DEAD_MS ? "NO CAMERA: Touchpad = FIXED FRONT"
                : searching ? "NO TAGS: HIVE tipped? Other side!  L2 = shoot anyway"
                : !haveAim ? "scanning for tags"
                : behind ? "WRONG SIDE of the HIVE"
                : tipping ? "TAGS GONE: HIVE tips?"
                : tags < FIRE_MIN_TAGS ? "looking for tags"
                : saturated ? "turret at limit - turn robot"
                : !steady ? "aiming"
                : !slowEnough ? "too fast for SOTM"
                : !fw.isAtSpeed() ? "speeding up" : "FIRE";
        boolean auto = autoFire && why.equals("FIRE");
        boolean r2Ready = frozen || steady && !behind && !tipping;                         // no CELL: the turret sweeps, a shot goes anywhere. L2 = shoot anyway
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
        telemetry.addData("Robot", "%.0f mm/s  %.0f deg/s%s", Math.hypot(vx, vy), Math.toDegrees(omega), odoFault ? "  ODOMETRY FAULT" : odoFrozen ? "  ODOMETRY FROZEN (" + (deadH ? "all" : deadX && deadY ? "X Y" : deadX ? "X" : "Y") + "): aims with drive motors + camera. Check the Pinpoint wire" : "");
        telemetry.addData("Turret trim", "%+.1f deg%s", trim, !trimKnown ? "  (learning: drive around)" : Math.abs(trim) > 8 ? "  POT GEAR SLIPPED or bad FRONT: run ROBOT CALIBRATION" : "  OK");
        telemetry.addData("Loop", "%.1f ms   battery %.2f V", loopAvg, volts);
        telemetry.addData("Log", log == null || log.file.isEmpty() ? "NOT WRITING" : log.file);
        telemetry.update();
    }

    // ===================== STEPS 2-4: where to point the turret =====================

    private void aim(double dt) {
        rate = 0;
        saturated = false;
        if (fixed) { target = ahead = clampDeg(Calib.turretDeg(fixedV) - (trimKnown ? trim : 0)); return; }
        if (!haveAim || searching) {                                // no CELL: sweep
            double lo = searching ? Math.max(minDeg, scanMid - scanAmp) : minDeg, hi = searching ? Math.min(maxDeg, scanMid + scanAmp) : maxDeg;
            if (scanDir > 0 ? deg >= hi - 5 : deg <= lo + 5) {      // the TURRET reached the end
                if (searching && ++scanEnds == 2) scanAmp = 360;    // looked at both sides of the point: go on, to the real end
                else scanDir = -scanDir;
            }
            target = clampDeg(target + scanDir * SCAN_DEG_S * dt);
            rate = scanDir * SCAN_DEG_S;
            ahead = clampDeg(target + rate * DELAY_S);
            return;
        }
        double want = bearing(0);
        target = ahead = reachable(want);
        saturated = Math.abs(AngleUnit.normalizeDegrees(want - target)) > 0.5;
        if (saturated) return;
        // STEP 3: the same angle DELAY_S from now, and how fast it changes then
        double a = bearing(DELAY_S - 0.01), b = bearing(DELAY_S + 0.01);
        rate = AngleUnit.normalizeDegrees(b - a) / 0.02;
        ahead = clampDeg(target + AngleUnit.normalizeDegrees((a + AngleUnit.normalizeDegrees(b - a) / 2) - want));
        bearing(0);                                                 // aimDist = now
    }

    /** STEP 2 + 4: turret angle to the virtual CELL (robot frame, deg) t seconds from now. The drive goes toward the speed its motors
     *  were just told; long after the last change (or against a wall) only the measured speed counts. Sets aimDist. */
    private double bearing(double t) {
        double trust = Math.exp(-(clock.milliseconds() - uSince) / 300), k = 1 - Math.exp(-t / DRIVE_TAU_S), way = t - DRIVE_TAU_S * k;
        double dv = trust * (goal(uF, DRIVE_FRIC) * DRIVE_MM_S * driveV - vFwd), dw = trust * (goal(uT, TURN_FRIC) * Math.toRadians(DRIVE_DEG_S) * driveW - omega);
        double v = vFwd + dv * k, w = omega + dw * k, s = vFwd * t + dv * way, turn = omega * t + dw * way, h = head + turn, m = head + turn / 2;
        double cx = Math.cos(h), sx = Math.sin(h), px = x - PIVOT_FWD_MM * Math.cos(head) + s * Math.cos(m) - vSide * t * Math.sin(m) + PIVOT_FWD_MM * cx;
        double py = y - PIVOT_FWD_MM * Math.sin(head) + s * Math.sin(m) + vSide * t * Math.cos(m) + PIVOT_FWD_MM * sx;
        double side = vSide + w * PIVOT_FWD_MM, wx = v * cx - side * sx, wy = v * sx + side * cx;      // speed of the pivot
        double ax = fx, ay = fy;                                    // virtual CELL: flight time depends on the distance and back. 3 rounds
        if (SOTM) for (int i = 0; i < 3; i++) {
            double tof = TOF_S + TOF_S_PER_M * Math.hypot(ax - px, ay - py) / 1000;
            ax = fx - wx * tof;
            ay = fy - wy * tof;
        }
        aimDist = Math.max(1, Math.hypot(ax - px, ay - py)) / 10;
        return AngleUnit.normalizeDegrees(Math.toDegrees(Math.atan2(ay - py, ax - px) - h) - trim);
    }

    /** Drive power -> part of the full speed: nothing under the friction. */
    private static double goal(double u, double friction) { return Math.abs(u) <= friction ? 0 : u - Math.copySign(friction, u); }

    // ===================== sensors =====================

    /** What the drive motors do with their powers (forward, turn left; part of 12 V), and how fast this robot really is. */
    private void driveModel(double now, double dt, double f, double t) {
        uF = f; uT = t;
        if (Math.abs(uF - uF0) > 0.08 || Math.abs(uT - uT0) > 0.08) { uF0 = uF; uT0 = uT; uSince = now; }
        double k = 1 - Math.exp(-dt / DRIVE_TAU_S), gf = goal(uF, DRIVE_FRIC) * DRIVE_MM_S, gt = goal(uT, TURN_FRIC) * Math.toRadians(DRIVE_DEG_S);
        if (jam && Math.abs(uF - jamU) > 0.2) jam = false;
        vModel += ((jam ? 0 : gf * driveV) - vModel) * k;
        wModel += (gt * driveW - wModel) * k;
        if (now - uSince < 500 || odoFrozen || odoBad > 0) return;   // the same power for 0.5 s: compare with the Pinpoint (a wall gives a wrong ratio: out)
        double qv = vFwd / gf, qw = omega / gt;
        if (Math.abs(uF) > 0.4 && Math.abs(uT) < 0.2 && qv > 0.3 && qv < 2) driveV += 0.03 * (qv - driveV);
        if (Math.abs(uT) > 0.45 && Math.abs(uF) < 0.2 && qw > 0.3 && qw < 2) driveW += 0.03 * (qw - driveW);
    }

    /** Pinpoint -> pose (x, y = turret pivot) and speeds. Our pose is the sum of the Pinpoint's MOVES, so a bad read, a stuck number or a
     *  restart of the Pinpoint never makes it jump. */
    private void readOdometry(double dt) {
        odo.update();
        Pose2D pose = odo.getPosition();
        double px = pose.getX(DistanceUnit.MM), py = pose.getY(DistanceUnit.MM), h = pose.getHeading(AngleUnit.RADIANS);
        GoBildaPinpointDriver.DeviceStatus st = odo.getDeviceStatus();
        odoFault = st.name().startsWith("FAULT");
        if (odoFirst) { odoFirst = false; bX = gX = rawX = px; bY = gY = rawY = py; bH = gH = rawH(h); }
        boolean sameX = px == rawX, sameY = py == rawY, sameH = h == rawHead;
        rawX = px; rawY = py; rawHead = h;
        // ---- stuck? The heading of a working Pinpoint always has a little noise. X and Y may only stand still if the robot does ----
        double cr = Math.cos(gH), sr = Math.sin(gH);                 // the Pinpoint's own axes: how far must X and Y have moved?
        wantX = sameX ? wantX + Math.abs(vModel * cr) * dt : 0;
        wantY = sameY ? wantY + Math.abs(vModel * sr) * dt : 0;
        stillH = sameH ? stillH + 1 : 0;
        boolean wasDead = deadX || deadY || deadH;
        deadH = sameH && sameX && sameY && (deadH || stillH >= 3 && (Math.abs(wModel) > 0.4 || Math.abs(vModel) > 200));
        boolean newX = !sameX && deadX, newY = !sameY && deadY;      // it is back: count its moves from here on
        deadX = sameX && (deadX || deadH || wantX > STUCK_MM);
        deadY = sameY && (deadY || deadH || wantY > STUCK_MM);
        odoFrozen = deadX || deadY || deadH;
        if (odoFrozen && !wasDead) jamT = -1e9;
        // ---- the move since the last good read ----
        span += dt;
        double ix = px - gX, iy = py - gY, ih = AngleUnit.normalizeRadians(h - gH);
        boolean flagged = st == GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ, finite = !Double.isNaN(px + py + h) && !Double.isInfinite(px + py + h);
        if (newX) ix = vModel * cr * dt;
        if (newY) iy = vModel * sr * dt;
        boolean good = finite && !flagged && Math.hypot(ix, iy) < MAX_ROBOT_MM_S * span + 5 && Math.abs(ih) < Math.toRadians(MAX_ROBOT_DEG_S) * span + 0.02;
        double k = 1 - Math.exp(-dt / DRIVE_TAU_S), trust = Math.exp(-(clock.milliseconds() - uSince) / 300);
        vFwd += trust * k * (goal(uF, DRIVE_FRIC) * DRIVE_MM_S * driveV - vFwd);      // first what the motors must have done ...
        omega += trust * k * (goal(uT, TURN_FRIC) * Math.toRadians(DRIVE_DEG_S) * driveW - omega);
        if (good) {                                                  // ... then what the Pinpoint saw
            wFix *= !deadH ? 0 : Math.exp(-span / (Math.abs(uT) > TURN_FRIC ? 1 : 0.15));   // no power = no turn
            if (deadH) ih = (wModel + wFix) * span;
            if (deadX) ix = vModel * cr * span;
            if (deadY) iy = vModel * sr * span;
            double turn = bH - gH, c = Math.cos(turn), s = Math.sin(turn), mx = c * ix - s * iy, my = s * ix + c * iy;
            double mid = bH + ih / 2, f = (mx * Math.cos(mid) + my * Math.sin(mid)) / span, l = (-mx * Math.sin(mid) + my * Math.cos(mid)) / span;
            vFwd += (deadX || deadY ? 1 : VEL_ALPHA) * (f - vFwd);
            vSide += 0.3 * ((deadX || deadY ? 0 : l) - vSide);
            omega += (deadH ? 1 : OMEGA_ALPHA) * (ih / span - omega);
            bX += mx; bY += my; bH = AngleUnit.normalizeRadians(bH + ih);
            eX = eY = eH = 0;
            gX = px; gY = py; gH = h;
            span = 0; odoBad = 0;
        } else {                                                     // bad read: move on with the last speeds
            eH += omega * dt;
            eX += (vFwd * Math.cos(bH + eH) - vSide * Math.sin(bH + eH)) * dt;
            eY += (vFwd * Math.sin(bH + eH) + vSide * Math.cos(bH + eH)) * dt;
            if (finite && !flagged && ++odoBad >= 3) {               // 3 in a row: the Pinpoint counts from somewhere else now
                bX += eX; bY += eY; bH = AngleUnit.normalizeRadians(bH + eH);
                eX = eY = eH = 0;
                gX = px; gY = py; gH = h;
                span = 0; odoBad = 0;
            } else if (span > 1) { vFwd *= 0.9; vSide *= 0.9; omega *= 0.9; }   // nothing for a second: slow down to a stop
        }
        head = AngleUnit.normalizeRadians(bH + eH);
        double ch = Math.cos(head), sh = Math.sin(head), side = vSide + omega * PIVOT_FWD_MM;
        x = bX + eX + PIVOT_FWD_MM * ch;                             // tracking point -> turret pivot
        y = bY + eY + PIVOT_FWD_MM * sh;
        vx = vFwd * ch - side * sh;
        vy = vFwd * sh + side * ch;
    }
    private double rawH(double h) { rawHead = h; return h; }

    /** X or Y is stuck, so the pose runs on the drive motors. But maybe the robot pushes against a wall? Then the CELL stays where it is:
     *  qx, qy = pivot -> CELL on the field, seen now. */
    private void checkJam(double t, double px, double py, double qx, double qy) {
        if (!(deadX || deadY) || jam) return;
        if (t - jamT > 1500) { jamT = t; jamX = px; jamY = py; jamQx = qx; jamQy = qy; return; }
        double way = Math.hypot(px - jamX, py - jamY);
        if (way < 250) return;
        if (Math.hypot(qx - jamQx, qy - jamQy) < 0.3 * way) { jam = true; jamU = uF; vModel = vFwd = 0; }
        jamT = -1e9;
    }

    // ===================== turret motor model =====================

    /** Power sent to the turret at time t (ms), + = left, part of 12 V. */
    private double sent(double t) {
        for (int s = 1; s <= cT.length; s++) { int j = (cI - s + cT.length) % cT.length; if (cT[j] <= t) return cP[j]; }
        return 0;
    }

    /** Runs the motor model from t0 to t1 (ms), starting at angle a (deg), speed w (deg/s) -> simDeg, simVel. */
    private void simulate(double t0, double t1, double a, double w) {
        int n = (int) Math.ceil(Math.max(0, Math.min(200, t1 - t0)) / 4);
        double ms = n == 0 ? 0 : Math.min(200, t1 - t0) / n, k = 1 - Math.exp(-ms / 1000 / MOTOR_TAU_S);
        for (int i = 0; i < n && !resting; i++) {
            w += (goal(sent(t0 + (i + 0.5) * ms - DELAY_S * 1000), MOTOR_FRIC) * MOTOR_DEG_S * motorK - w) * k;
            a += w * ms / 1000;
        }
        simDeg = a;
        simVel = w;
    }

    /** Pot + motor model -> turret angle and speed now. A reading the turret can not have reached is ignored (bad contact)
     *  until 4 in a row agree with each other. */
    private void readPot(double now, double dt) {
        double raw = potRaw = pot.getVoltage();
        boolean dead = raw < 0.03 || raw > 3.25;
        deadLoops = dead ? deadLoops + 1 : 0;
        simulate(now - dt * 1000, now, deg, turretVel);
        deg = simDeg; turretVel = simVel;                            // the model alone ...
        double seen = dead ? deg : Calib.turretDeg(raw), off = seen - deg;
        if (!dead) { pots[potI] = raw; potI = (potI + 1) % pots.length; }
        mid = Calib.turretDeg(median(pots, pots.length));     // middle of the last 5 readings: no spikes
        double push = goal(sent(now - DELAY_S * 1000), MOTOR_FRIC);
        if (push == 0) { should = 0; pushAt = now; }
        should += Math.abs(push) * MOTOR_DEG_S * motorK * dt;   // how far the power should have moved it since the pot last moved
        restOut = !dead && Math.abs(seen - restDeg) > 1.5 * REST_DEG ? restOut + 1 : 0;
        if (Math.abs(mid - restDeg) > REST_DEG || restOut >= 2) {
            if (resting && restOut >= 2) { turretVel = (seen - potWas) / dt; deg = seen; off = 0; }     // it broke loose: the pot knows where it is
            restDeg = restOut >= 2 ? seen : mid; should = 0; restAt = now; restOut = 0;
        }
        if (!dead) potWas = seen;
        resting = should > 3 * REST_DEG && now - Math.max(restAt, pushAt) > REST_MS;                             // power, but no motion: friction or a jam. The model is wrong, the pot is right
        if (resting) { deg = mid; turretVel = 0; off = seen - deg; }
        boolean bad = Math.abs(off) > GATE_DEG + GATE_S * Math.abs(turretVel) || POT_CHECK && (dead || Math.abs(raw - goodV) > GLITCH_V);
        if (bad && !dead) {
            badLoops++;
            sameBad = Math.abs(seen - badSeen) < 4 + 1.5 * Math.abs(turretVel) * dt ? sameBad + 1 : 0;
            badSeen = seen;
        }
        if (bad && !dead && (sameBad >= 3 || badLoops >= 12)) {      // 4 in a row that agree: it is real (and no fake speed from the jump)
            potV = raw; deg = seen; off = 0; turretVel = 0; bad = false;
        }
        potOk = !bad;
        if (resting) { if (!bad) { badLoops = 0; goodV = raw; potV += POT_ALPHA * (raw - potV); } return; }
        if (bad) { if (dead && deadLoops >= 3) turretVel = 0; return; }
        badLoops = sameBad = 0;
        goodV = raw;
        potV += POT_ALPHA * (raw - potV);
        double u = sent(now - DELAY_S * 1000);                       // steady push at speed: is this motor faster or slower than the model?
        if (Math.abs(turretVel) > 100 && Math.abs(u) > 0.3 && u * turretVel > 0 && Math.abs(u - sent(now - DELAY_S * 1000 - 50)) < 0.15)
            motorK = Math.max(0.5, Math.min(1.6, motorK * (1 + 0.004 * Math.signum(turretVel) * Math.max(-3, Math.min(3, off)))));
        boolean quiet = Math.abs(u) <= MOTOR_FRIC && Math.abs(turretVel) < 40 && now - restAt > 100;   // it stands and nothing pushes: average the noise away
        deg += (quiet ? 0.2 : 1) * POT_TRUST * off;                  // ... and a part of what the pot says against it
        turretVel = quiet ? 0 : turretVel + POT_TRUST_V * off / dt;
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
        if (haveAim && Math.max(hFast[j], after ? hFast[k] : 0) > (deadH ? 2 : 1) * FAST_DEG_S) return;   // swinging: tags count, the point stays
        // pose + turret AT the picture time: in between the two loops (a loop is ~20 ms: at 100 deg/s that is 2 deg)
        double px = hX[j] + u * (hX[k] - hX[j]), py = hY[j] + u * (hY[k] - hY[j]);
        double a = hHead[j] + u * AngleUnit.normalizeRadians(hHead[k] - hHead[j])
                + Math.toRadians(hDeg[j] + u * (hDeg[k] - hDeg[j]));   // turret direction on the field then
        if (!up.fromLowered) learnTrim(tFrame, base, px, py, c[0] * Math.cos(a) - c[1] * Math.sin(a), c[0] * Math.sin(a) + c[1] * Math.cos(a));
        a += Math.toRadians(trim);
        checkJam(tFrame, px, py, c[0] * Math.cos(a) - c[1] * Math.sin(a), c[0] * Math.sin(a) + c[1] * Math.cos(a));
        double nx = px + c[0] * Math.cos(a) - c[1] * Math.sin(a);
        double ny = py + c[0] * Math.sin(a) + c[1] * Math.cos(a);
        // the newest picture must agree with the point we aim at: 2 pictures more than APART_DEG away = no shot
        if (haveAim && base == cellBase) apart = Math.abs(AngleUnit.normalizeDegrees(Math.toDegrees(Math.atan2(ny - py, nx - px) - Math.atan2(fy - py, fx - px)))) > APART_DEG ? apart + 1 : 0;
        // the heading is stuck: the CELL is the compass. It does not move, so if it is seen elsewhere, OUR heading and distance are wrong
        if (deadH && haveAim && !searching && base == cellBase && lockSum >= LOCK_SUM) {
            double toX = fx - px, toY = fy - py, e = AngleUnit.normalizeRadians(Math.atan2(toY, toX) - Math.atan2(ny - py, nx - px));
            if (Math.abs(e) < 0.6) {
                double far = Math.hypot(toX, toY), off = COMPASS * (Math.hypot(nx - px, ny - py) - far) / Math.max(1, far), sx = -off * toX, sy = -off * toY;
                bH += COMPASS * e; bX += sx; bY += sy;
                for (int i = 0; i < H; i++) { hHead[i] += COMPASS * e; hX[i] += sx; hY[i] += sy; }
                wFix += COMPASS_RATE * e;
                return;
            }
            nPts = 0;                                               // too far off: start with a new point
        }
        if (!haveAim || searching || base != cellBase) nPts = lockSum = 0;         // new CELL: start the list again
        if (base != cellBase) {
            if (cellBase >= 0 && rowN >= ROW_FRAMES) { outX = -outX; outY = -outY; }   // the other CELL of the same HIVE opens the other way
            else rowN = 0;
        }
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
        if (tags >= 2) { double d = Math.hypot(fx - x, fy - y) / 10; seenNear = Math.min(seenNear, d); seenFar = Math.max(seenFar, d); seenX = x; seenY = y; if (rowN >= ROW_FRAMES) seenSide = Math.max(seenSide, sideAngle()); }
    }

    /** How far to the side of the CELL we are: 0 = straight in front of its open side, deg. */
    private double sideAngle() { return Math.abs(AngleUnit.normalizeDegrees(Math.toDegrees(Math.atan2(y - fy, x - fx) - Math.atan2(outY, outX)))); }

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
        double[] s = Arrays.copyOf(a, n);
        Arrays.sort(s);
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
