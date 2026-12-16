package org.firstinspires.ftc.teamcode.teleop.kebab;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Calib;
import org.firstinspires.ftc.teamcode.Flywheel;
import org.firstinspires.ftc.teamcode.PinpointGuard;
import org.firstinspires.ftc.teamcode.Power;
import org.firstinspires.ftc.teamcode.ShotTable;

/*
 * TELEOP PINPOINT BLUE - 100% odometrie Pinpoint (Limelight dezactivat).
 * Turela + flywheel se pozitioneaza automat cu compensare de viteza (Shoot-on-the-Move),
 * iar tragerea in rafala se face 100% manual din L1 + L2.
 *
 * DRIVER (PS5):
 *   Left stick Y + Right stick X   drive tank (prin Power battery limiter)
 *   OPTIONS                        RESET IN COLT (spatele + lateralul cu 17860 lipite de pereti)
 *   SHARE                          reset erori pot/stall (sau comuta celula daca AUTO_SWITCH = false)
 *   L1 hold                        INTAKE
 *   L2 hold                        STAGIU / TRANSFER (rafala manuala, fara blocaje software)
 *   L1 + L2 hold                   RAFALA COMPLETA din mers
 *   Circle hold                    unjam (intake + stagiu reverse)
 *   Square                         flywheel ON/OFF
 *   Touchpad                       AIM <-> FIXED
 *   D-pad                          pozitii fixe: UP=FRONT, DOWN=BACK, LEFT=LEFT, RIGHT=RIGHT
 *   R1                             FREEZE turela ON/OFF
 */
@Config
@TeleOp(name = "TELEOP PINPOINT BLUE", group = "turela")
public class TeleopPinpointBlue extends OpMode {

    // ===================== MASURATORI COLT & COORD. CELULE BLUE (mm) =====================
    public static double D_SPATE_MM = 175.0;          // 17.5 cm (perete spate -> ax turela)
    public static double D_LATERAL_MM = 220.0;        // 22.0 cm (perete lateral -> ax turela)
    public static boolean LATERAL_PE_DREAPTA = false; // false = peretele lateral e pe STANGA (partea cu 17860)

    // Coordonatele celor 2 celule BLUE masurate de la PERETE SPATE (X) si PERETE LATERAL (Y, valoare pozitiva)
    public static double CELL1_X_MM = 1560.0;         // Celula 1 (jumatatea de start)
    public static double CELL1_Y_MM = 1450.0;

    public static double CELL2_X_MM = 2210.0;         // Celula 2 (jumatatea opusa a terenului)
    public static double CELL2_Y_MM = 1300.0;

    // Comutare automata la jumatatea terenului (144 in / 2 = 1828.75 mm)
    public static boolean AUTO_SWITCH_HALF_FIELD = true;
    public static boolean SPLIT_ON_X_AXIS = true;     // true = trece jumatatea pe X; false = trece jumatatea pe Y
    public static double HALF_FIELD_MM = 1828.75;
    public static double HALF_HYSTERESIS_MM = 80.0;

    // ===================== SHOOT-ON-THE-MOVE (COMPENSARE VITEZA) =====================
    public static boolean SHOOT_ON_MOVE = true;       // activeaza tinta virtuala din mers
    public static double TOF_BASE_S = 0.24;           // timpul minim de zbor al bilei (secunde)
    public static double TOF_PER_M_S = 0.14;          // secunde suplimentare per metru distanta
    public static double LEAD_GAIN = 1.0;             // factor ajustare fina din Dashboard (0.8 - 1.2)
    public static double VEL_XY_ALPHA = 0.35;         // filtrare viteza liniara robot

    // ===================== PARAMETRI TURELA (OPTIMIZATI ANTI-STUTTER) =====================
    public static double AIM_SETTLE_MS = 80;
    public static double AIM_TOL_DEG = 3.5;
    public static double BOOST_MAX = 0.35;
    public static double BOOST_RATE = 0.45;
    public static double DEADBAND_DEG = 0.8;
    public static double KS_RAMP_DEG = 4.0;
    public static double FILTER_ALPHA = 0.30;
    public static double VEL_ALPHA = 0.25;
    public static int GLITCH_LOOPS = 3;
    public static double GLITCH_V = 0.8;
    public static double MAX_POWER = 1.0;
    public static boolean MOTOR_REVERSED = false;
    public static double ODO_FROZEN_MS = 1000;
    public static double SPEED_DEADBAND = 10;
    public static double STALL_MIN_V = 0.01;
    public static double STALL_MS = 500;
    public static double STALL_POWER = 0.5;
    public static double STALL_REST_MS = 1000;
    public static double STICK_DEG_S = 4.0;
    public static double kD = 0.00018;
    public static double kP = 0.0065;
    public static double kS = 0.16;
    public static double kV = 0.0015;

    private DcMotor stanga, dreapta, turret, intake, stagiu;
    private AnalogInput pot;
    private GoBildaPinpointDriver odo;
    private PinpointGuard guard;
    private Flywheel fw;
    private Power power;

    private boolean flyWasOn;
    private double onSince = -1;

    // mod turela & tinta
    private boolean fixed = false;
    private double fixedV;
    private String fixedName = "";
    private boolean cornerCalibrated = false;
    private int activeCellSign = 1;                // +1 = CELL 1, -1 = CELL 2
    private double dist = 0;                       // cm, ax turela -> tinta virtuala
    private double realDist = 0;                   // cm, ax turela -> tinta fizica
    private String aimSrc = "";
    private String speedSrc = "";

    // viteza robotului in coordonatele terenului (mm/s)
    private double prevX = 0, prevY = 0;
    private boolean havePrevPose = false;
    private double vx = 0, vy = 0;

    // safety guards
    private boolean frozen = false;                // R1: turela oprita
    private boolean odoBad = false, odoFault = false;
    private int stalls = 0;
    private double stallStartMs = -1, stallStartV, stuckUntil = 0;
    private double frozenSince = -1, fzX, fzY, fzH;

    // stare turela
    private double v, deg, lastDeg, velFilt = 0, target, minDeg, maxDeg;
    private boolean potOk = true, saturated = false;
    private double boost = 0, markDeg = 0, markMs = 0;
    private double goodRaw = -1;
    private int badLoops = 0, glitches = 0, resyncs = 0;

    // edge detect: touchpad, up, down, left, right, square, R1, options, share
    private final boolean[] prev = new boolean[9];

    private final ElapsedTime clock = new ElapsedTime();
    private double lastMs = 0;
    private double loopMs = 0, loopAvg = 0, loopMax = 0, loopMaxShown = 0, loopWinStart = 0;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        Calib.load();
        ShotTable.load();

        stanga = hardwareMap.dcMotor.get("stanga");
        dreapta = hardwareMap.dcMotor.get("dreapta");
        dreapta.setDirection(DcMotorSimple.Direction.REVERSE);
        intake = hardwareMap.dcMotor.get("intake");
        stagiu = hardwareMap.dcMotor.get("stagiu");
        stagiu.setDirection(DcMotorSimple.Direction.REVERSE);

        turret = hardwareMap.dcMotor.get("turret");
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setDirection(MOTOR_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        for (DcMotor m : new DcMotor[]{stanga, dreapta, intake, stagiu, turret}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        pot = hardwareMap.get(AnalogInput.class, "potTurela");

        odo = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        guard = new PinpointGuard(odo, -44.3, -6.6);
        guard.resetToZero();

        fw = new Flywheel(hardwareMap);
        power = new Power(hardwareMap);

        double a = Calib.turretDeg(Calib.V_LIMIT_MIN), b = Calib.turretDeg(Calib.V_LIMIT_MAX);
        minDeg = Math.min(a, b);
        maxDeg = Math.max(a, b);
        v = pot.getVoltage();
        deg = lastDeg = target = Calib.turretDeg(v);
    }

    @Override
    public void init_loop() {
        double volts = power.read();
        telemetry.addData("ALLIANCE", "BLUE (PINPOINT + SHOOT-ON-MOVE | MANUAL L1+L2)");
        telemetry.addData("Turret INIT", "%.1f deg (%.2f V)", Calib.turretDeg(pot.getVoltage()), pot.getVoltage());
        telemetry.addData("Calibration", Calib.fromFile ? "loaded" : "DEFAULTS - run ROBOT CALIBRATION");
        telemetry.addData("ShotTable", ShotTable.size() >= 2 ? ShotTable.size() + " points" : String.format("%.0f fixed", Calib.SHOT_SPEED));
        telemetry.addData("Battery", "%.2f V%s", volts, volts < 12.3 ? "  <- CHANGE IT" : "");
        telemetry.update();
    }

    @Override
    public void start() {
        fw.setOn(true);
        resetInCorner();
        readButtons();
        clock.reset();
        lastMs = 0;
    }

    /** Seteaza coordonata exacta a robotului cand este lipit cu spatele si lateralul in colt. */
    private void resetInCorner() {
        double sideSign = LATERAL_PE_DREAPTA ? 1.0 : -1.0;
        double startX = D_SPATE_MM;
        double startY = sideSign * D_LATERAL_MM;
        guard.setPose(startX, startY, 0.0);
        cornerCalibrated = true;
        activeCellSign = 1;
        prevX = startX;
        prevY = startY;
        havePrevPose = true;
        vx = 0;
        vy = 0;
        frozenSince = -1;
        stuckUntil = 0;
        stallStartMs = -1;
    }

    @Override
    public void loop() {
        double now = clock.milliseconds(), dt = (now - lastMs) / 1000.0;
        lastMs = now;
        if (dt <= 0) return;

        loopMs = dt * 1000;
        loopAvg = loopAvg == 0 ? loopMs : loopAvg + 0.05 * (loopMs - loopAvg);
        loopMax = Math.max(loopMax, loopMs);
        if (now - loopWinStart >= 1000) { loopMaxShown = loopMax; loopMax = 0; loopWinStart = now; }

        double volts = power.read();
        boolean[] pr = readButtons();

        // ---------- drive tank (prin battery limiter) ----------
        double fwd = gamepad1.left_stick_y, turn = -gamepad1.right_stick_x;
        double m = Math.max(1, Math.abs(fwd) + Math.abs(turn));
        double[] d = power.drive((fwd + turn) / m, (fwd - turn) / m, dt);
        stanga.setPower(d[0]);
        dreapta.setPower(d[1]);

        // ---------- butoane reset colt & share ----------
        if (pr[7]) {                               // OPTIONS (PS5): reset in colt
            resetInCorner();
        }
        if (pr[8]) {                               // SHARE (PS5): reset erori pot/stall (+ toggle manual daca auto e OFF)
            if (!AUTO_SWITCH_HALF_FIELD) activeCellSign = -activeCellSign;
            goodRaw = -1; badLoops = 0; boost = 0;
            stuckUntil = 0; stallStartMs = -1;
        }

        // ---------- senzori (Pinpoint + viteza liniara + Potentiometru) ----------
        boolean odoGood = guard.update();
        double x = guard.x(), y = guard.y();
        double head = guard.heading();
        double omega = odoGood ? guard.omega() : 0;

        if (odoGood && havePrevPose) {
            double rawVx = (x - prevX) / dt;
            double rawVy = (y - prevY) / dt;
            vx += VEL_XY_ALPHA * (rawVx - vx);
            vy += VEL_XY_ALPHA * (rawVy - vy);
        } else {
            vx = 0;
            vy = 0;
        }
        if (odoGood) {
            prevX = x;
            prevY = y;
            havePrevPose = true;
        }

        odoFault = guard.isPodFault() || guard.isRestoring();
        boolean driving = Math.abs(d[0]) > 0.3 || Math.abs(d[1]) > 0.3;
        if (!driving) frozenSince = -1;
        else if (frozenSince < 0 || Math.hypot(x - fzX, y - fzY) > 20 || Math.abs(AngleUnit.normalizeRadians(head - fzH)) > 0.035) {
            frozenSince = now; fzX = x; fzY = y; fzH = head;
        }
        odoBad = odoFault || (frozenSince >= 0 && now - frozenSince > ODO_FROZEN_MS);
        if (odoBad) { omega = 0; vx = 0; vy = 0; }

        readTurret();

        // ---------- schimbare automata HIVE la trecerea de jumatatea terenului ----------
        if (AUTO_SWITCH_HALF_FIELD && cornerCalibrated && !odoBad) {
            double posOnAxis = SPLIT_ON_X_AXIS ? x : Math.abs(y);
            if (posOnAxis > HALF_FIELD_MM + HALF_HYSTERESIS_MM) {
                activeCellSign = -1;               // jumatatea opusa -> CELL 2
            } else if (posOnAxis < HALF_FIELD_MM - HALF_HYSTERESIS_MM) {
                activeCellSign = 1;                // jumatatea de start -> CELL 1
            }
        }

        // ---------- mod turela: touchpad AIM <-> FIXED, D-pad = pozitii fixe ----------
        if (pr[0]) { if (fixed) fixed = false; else setFixed("FRONT", Calib.V_FRONT); }
        if (pr[1]) setFixed("FRONT", Calib.V_FRONT);
        if (pr[2]) setFixed("BACK", Calib.V_BACK);
        if (pr[3]) setFixed("LEFT", Calib.V_LEFT);
        if (pr[4]) setFixed("RIGHT", Calib.V_RIGHT);
        if (pr[6]) frozen = !frozen;               // R1: freeze turela

        // ---------- calcul tinta CELULA HIVE + SHOOT-ON-THE-MOVE ----------
        double sideSign = LATERAL_PE_DREAPTA ? 1.0 : -1.0;
        double cellX = (activeCellSign > 0) ? CELL1_X_MM : CELL2_X_MM;
        double cellY = sideSign * ((activeCellSign > 0) ? CELL1_Y_MM : CELL2_Y_MM);

        double realDx = cellX - x;
        double realDy = cellY - y;
        realDist = Math.hypot(realDx, realDy) / 10.0; // cm pana la celula fizica

        // Tinta virtuala (compenseaza deplasarea robotului pe durata zborului bilei)
        double targetX = cellX;
        double targetY = cellY;
        double tof = 0;
        if (SHOOT_ON_MOVE && cornerCalibrated && !odoBad) {
            double estDistM = realDist / 100.0;
            for (int iter = 0; iter < 2; iter++) {
                tof = (TOF_BASE_S + TOF_PER_M_S * estDistM) * LEAD_GAIN;
                targetX = cellX - vx * tof;
                targetY = cellY - vy * tof;
                estDistM = Math.hypot(targetX - x, targetY - y) / 1000.0;
            }
        }

        double dx = targetX - x;
        double dy = targetY - y;
        dist = Math.hypot(dx, dy) / 10.0;          // cm pana la tinta virtuala (folosit de ShotTable)

        double tv = 0;
        if (fixed) {
            target = Math.max(minDeg, Math.min(maxDeg, Calib.turretDeg(fixedV)));
            saturated = false;
            aimSrc = potOk ? "FIXED " + fixedName : "HOLD - pot bad";
        } else if (cornerCalibrated && !odoBad && potOk) {
            double fieldAngle = Math.atan2(dy, dx);
            double want = AngleUnit.normalizeDegrees(Math.toDegrees(fieldAngle - head));
            target = reachable(want);
            saturated = Math.abs(AngleUnit.normalizeDegrees(want - target)) > 0.5;
            if (!saturated) {
                double r2 = Math.max(25000.0, dx * dx + dy * dy);
                double transRateRad = (dy * vx - dx * vy) / r2;
                tv = Math.toDegrees(transRateRad - omega);
            }
            aimSrc = (SHOOT_ON_MOVE ? "MOVE-AIM " : "AIM ") + (activeCellSign > 0 ? "(CELL 1)" : "(CELL 2)");
        } else {
            target = deg;
            saturated = false;
            aimSrc = !cornerCalibrated ? "HOLD - apasa OPTIONS in colt"
                    : odoBad ? "HOLD - odometry bad"
                      : "HOLD - pot bad";
        }

        double err = target - deg;
        driveTurret(dt, tv, err);

        // ---------- flywheel (viteza din ShotTable pe baza distantei virtuale) ----------
        if (pr[5]) fw.setOn(!fw.isOn());
        boolean intakeBtn = gamepad1.left_bumper;            // L1: intake
        boolean manualShoot = gamepad1.left_trigger > 0.5;   // L2: tragere manuala in rafala
        if (manualShoot) fw.setOn(true);                     // asigura flywheel pornit cand tragi cu L2
        if (fw.isOn() && !flyWasOn && fw.getVelocity() < 100) power.learnFromFlywheelStart();
        flyWasOn = fw.isOn();

        double wantSpeed = (cornerCalibrated && !odoBad && ShotTable.size() >= 2)
                ? ShotTable.speedFor(dist) : Double.NaN;
        if (Double.isNaN(wantSpeed)) {
            wantSpeed = Calib.SHOT_SPEED;
            speedSrc = ShotTable.size() < 2 ? "FIXED (no table)" : "FIXED (no pose)";
        } else {
            speedSrc = String.format("TABLE @ %.0f cm (real %.0f)%s", dist, realDist, ShotTable.inRange(dist) ? "" : " OUT");
        }
        if (Math.abs(wantSpeed - fw.getTarget()) > SPEED_DEADBAND) fw.setTarget(wantSpeed);
        fw.update(volts);

        // ---------- indicator vizual pe telemetrie (fara sa blocheze L2) ----------
        boolean onTarget = (fixed || (cornerCalibrated && !odoBad)) && potOk && !saturated && Math.abs(err) <= AIM_TOL_DEG;
        if (!onTarget) onSince = -1;
        else if (onSince < 0) onSince = now;
        boolean steady = onTarget && (now - onSince >= AIM_SETTLE_MS);

        String readyStatus;
        if (!fw.isOn())           readyStatus = "flywheel OFF (Square)";
        else if (frozen)          readyStatus = "TURELA BLOCATA (R1)";
        else if (odoBad)          readyStatus = "ODOMETRY BAD";
        else if (saturated)       readyStatus = "turela la limita - roteste sasiul";
        else if (!steady)         readyStatus = "turela se aliniaza";
        else if (!fw.isAtSpeed()) readyStatus = "flywheel urca in turatie";
        else                      readyStatus = ">>> GATA DE RAFALA (PE TINTA) <<<";

        // ---------- intake + stagiu (100% control manual din L1 + L2) ----------
        if (gamepad1.circle) {
            intake.setPower(-1);
            stagiu.setPower(-1);
        } else if (manualShoot) {
            // L2 trage rafala imediat (fara verificari); L1 controleaza intake-ul
            intake.setPower(intakeBtn ? 1 : 0);
            stagiu.setPower(1);
        } else {
            intake.setPower(intakeBtn ? 1 : 0);
            stagiu.setPower(0);
        }

        // ---------- telemetrie ----------
        telemetry.addData("MODE (Touchpad)", fixed ? "FIXED " + fixedName : (SHOOT_ON_MOVE ? "SHOOT-ON-MOVE" : "STATIC AIM"));
        telemetry.addData("HIVE ACTIV", "%s  (Reset: OPTIONS)", activeCellSign > 0 ? "CELL 1 (start)" : "CELL 2 (opus)");
        telemetry.addData("RAFALA (L1+L2)", manualShoot ? (intakeBtn ? "L1+L2: TRAGE RAFALA" : "L2: STAGIU ON") : readyStatus);
        telemetry.addData("Flywheel", "%.0f / %.0f  [%s]", fw.getVelocity(), fw.getTarget(), speedSrc);
        telemetry.addData("Viteza / ToF", "Vx=%.2f Vy=%.2f m/s | ToF=%.2f s", vx / 1000.0, vy / 1000.0, tof);
        telemetry.addData("Pose Pinpoint", "X=%.0f mm  Y=%.0f mm  H=%.1f deg", x, y, Math.toDegrees(head));
        telemetry.addData("Turret", "%.1f -> %.1f deg (err %.1f)  [%s]", deg, target, err, frozen ? "FROZEN" : aimSrc);
        String safe = (clock.milliseconds() < stuckUntil ? "TURRET STUCK  " : "")
                + (odoBad ? (odoFault ? "ODO " + guard.state() + "  " : "ODO FROZEN  ") : "")
                + (!potOk ? "POT BAD  " : "");
        telemetry.addData("SAFETY", "%s(stalls: %d, reboots: %d)", safe.isEmpty() ? "ALL OK " : safe, stalls, guard.reboots());
        telemetry.addData("Battery / Loop", "%.2f V | %.1f ms (max %.0f)", volts, loopAvg, loopMaxShown);
        telemetry.update();
    }

    private void setFixed(String name, double volts) {
        fixed = true;
        fixedName = name;
        fixedV = volts;
    }

    private boolean[] readButtons() {
        boolean[] now = {
                gamepad1.touchpad,
                gamepad1.dpad_up,
                gamepad1.dpad_down,
                gamepad1.dpad_left,
                gamepad1.dpad_right,
                gamepad1.square,
                gamepad1.right_bumper,
                gamepad1.options || gamepad1.start,
                gamepad1.share || gamepad1.back
        };
        boolean[] e = new boolean[now.length];
        for (int i = 0; i < now.length; i++) { e[i] = now[i] && !prev[i]; prev[i] = now[i]; }
        return e;
    }

    private void readTurret() {
        double raw = pot.getVoltage();
        boolean inRange = raw > 0.03 && raw < 3.25;
        boolean jump = goodRaw >= 0 && Math.abs(raw - goodRaw) > GLITCH_V;
        if (!inRange || jump) {
            badLoops++;
            glitches++;
            if (goodRaw >= 0 && badLoops < GLITCH_LOOPS) {
                potOk = true;
                return;
            }
            if (!inRange) { potOk = false; return; }
            v = raw;
            resyncs++;
        }
        badLoops = 0;
        potOk = true;
        goodRaw = raw;
        v += FILTER_ALPHA * (raw - v);
        deg = Calib.turretDeg(v);
    }

    private void driveTurret(double dt, double tv, double err) {
        double rawVel = potOk ? (deg - lastDeg) / dt : tv;
        if (potOk) lastDeg = deg;
        velFilt += VEL_ALPHA * (rawVel - velFilt);

        double p = kV * tv;

        markMs += dt * 1000;
        if (markMs >= 200) {
            boolean stuck = potOk && Math.abs(err) > 4.0
                    && Math.abs(deg - markDeg) < STICK_DEG_S * markMs / 1000
                    && Math.abs(tv) < 20;
            boost = stuck ? Math.min(BOOST_MAX, boost + BOOST_RATE * markMs / 1000)
                    : Math.max(0, boost - 2.5 * BOOST_RATE * markMs / 1000);
            markDeg = deg;
            markMs = 0;
        }

        if (Math.abs(err) <= DEADBAND_DEG && Math.abs(tv) < 5.0) {
            boost = 0;
            p = 0;
        } else {
            double ksScale = Math.min(1.0, Math.abs(err) / Math.max(0.5, KS_RAMP_DEG));
            double ffStatic = Math.copySign((kS * ksScale) + boost, err);
            p += kP * err + kD * (tv - velFilt) + ffStatic;
        }

        p = -Math.max(-MAX_POWER, Math.min(MAX_POWER, p));   // + deg (left) = lower pot V
        if (potOk && ((v >= Calib.V_LIMIT_MAX && p > 0) || (v <= Calib.V_LIMIT_MIN && p < 0))) p = 0;
        if (!potOk) p = 0;
        setTurret(p);
    }

    private void setTurret(double p) {
        double now = clock.milliseconds();
        boolean blocked = now < stuckUntil || frozen;
        if (!blocked && potOk && Math.abs(p) >= STALL_POWER) {
            if (stallStartMs < 0 || Math.abs(v - stallStartV) >= STALL_MIN_V) { stallStartMs = now; stallStartV = v; }
            else if (now - stallStartMs > STALL_MS) { stuckUntil = now + STALL_REST_MS; stalls++; stallStartMs = -1; }
        } else stallStartMs = -1;
        if (blocked) p = 0;
        turret.setPower(p);
    }

    private double reachable(double want) {
        double best = 0, bestErr = Double.MAX_VALUE;
        for (int k = -1; k <= 1; k++) {
            double a = want + 360.0 * k;
            double e = a < minDeg ? minDeg - a : (a > maxDeg ? a - maxDeg : 0);
            if (e < bestErr) { bestErr = e; best = Math.max(minDeg, Math.min(maxDeg, a)); }
        }
        return best;
    }

    @Override
    public void stop() {
        for (DcMotor mo : new DcMotor[]{stanga, dreapta, intake, stagiu, turret}) if (mo != null) mo.setPower(0);
        if (fw != null) fw.stop();
    }
}