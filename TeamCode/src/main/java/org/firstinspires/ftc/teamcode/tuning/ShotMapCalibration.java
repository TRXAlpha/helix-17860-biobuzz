package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.Calib;
import org.firstinspires.ftc.teamcode.CellVision;
import org.firstinspires.ftc.teamcode.ClusterDistance;
import org.firstinspires.ftc.teamcode.Flywheel;
import org.firstinspires.ftc.teamcode.ShotTable;

import java.util.List;

/*
 * SHOT MAP CALIB - fill the distance -> flywheel speed table. The screen tells you what to do.
 *
 * BEFORE: ROBOT CALIBRATION steps 1-3 (flywheel) and 7 (CAMERA). Good battery (12.5+ V).
 *
 * AT EACH SPOT (the screen shows the next distance to go to):
 *   1. Drive there (sticks, half speed). The turret aims at the CELL by itself.
 *   2. Wait for "DIST ok" and "AIM ok".
 *   3. CROSS = flywheel on. Hold R2 = shoot.
 *   4. Short -> D-pad UP (+5) / R1 (+50).  Long -> D-pad DOWN (-5) / L1 (-50).
 *   5. 3 hits in a row -> CIRCLE = SAVE. Next spot.
 *
 *   TRIANGLE   start speed = table value here (after 2+ points)
 *   SQUARE     hold = unjam
 *   SHARE      delete the saved point near here (within 10 cm)
 *   OPTIONS    alliance BLUE <-> RED
 *   No tags?   D-pad LEFT / RIGHT (hold) turns the turret by hand.
 *
 * DISTANCE = the SAME number the teleop uses (turret pivot -> CELL centre, CellVision).
 * Saved at once to FIRST/settings/shot_table.csv. Teleop loads it at INIT.
 */
@Config
@TeleOp(name = "SHOT MAP CALIB", group = "tuning")
public class ShotMapCalibration extends OpMode {
    public static int PIPELINE = 2;
    public static String GOALS_CM = "100,115,130,145,160,170";   // spots to fill (the screen guides you)
    public static int AVG_FRAMES = 15;
    public static int MIN_TAGS = 2;
    public static double JUMP_RESET_M = 0.10;
    public static double DRIVE_SCALE = 0.5;

    // turret auto-aim (camera only; + bearing = CELL is left = lower pot V = negative power, as in teleop)
    public static double AIM_KP = 0.010, AIM_KS = 0.12, AIM_MAX = 0.35, AIM_TOL_DEG = 1.5, SAVE_AIM_DEG = 3;
    public static double MANUAL_TURRET = 0.3;

    private boolean red = false;                           // start BLUE

    private Flywheel fw;
    private Limelight3A ll;
    private DcMotor stanga, dreapta, turret, stagiu, intake;
    private AnalogInput pot;
    private VoltageSensor bat;

    private final ClusterDistance.Avg avg = new ClusterDistance.Avg();
    private double speed, volts = 12, bear = Double.NaN;
    private boolean wasFeeding;
    private String shots = "", msg = "";

    private boolean cross, circle, triangle, up, down, l1, r1, share, options;
    private final boolean[] prev = new boolean[9];

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        Calib.load();
        ShotTable.load();
        fw = new Flywheel(hardwareMap);

        // same directions as TELEOP SAFE
        stanga = hardwareMap.dcMotor.get("stanga");
        dreapta = hardwareMap.dcMotor.get("dreapta");
        dreapta.setDirection(DcMotorSimple.Direction.REVERSE);
        intake = hardwareMap.dcMotor.get("intake");
        stagiu = hardwareMap.dcMotor.get("stagiu");
        stagiu.setDirection(DcMotorSimple.Direction.REVERSE);
        turret = hardwareMap.dcMotor.get("turret");
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setDirection(DcMotorSimple.Direction.FORWARD);
        for (DcMotor m : new DcMotor[]{stanga, dreapta, intake, stagiu, turret})
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        pot = hardwareMap.get(AnalogInput.class, "potTurela");
        bat = hardwareMap.voltageSensor.iterator().next();

        ll = hardwareMap.get(Limelight3A.class, "limelight");
        ll.setPollRateHz(100);
        ll.pipelineSwitch(PIPELINE);
        ll.start();

        speed = Calib.SHOT_SPEED;
    }

    @Override
    public void init_loop() {
        double v = bat.getVoltage();
        telemetry.addLine("SHOT MAP CALIB - press START.");
        telemetry.addData("Calibration", Calib.fromFile ? "loaded" : "DEFAULTS - run ROBOT CALIBRATION first!");
        telemetry.addData("Camera pitch / scale", "%.1f / %.3f  (from step 7)", Calib.CAM_PITCH_DEG, Calib.DIST_SCALE);
        telemetry.addData("Table points already saved", ShotTable.size());
        telemetry.addData("Battery", "%.2f V%s", v, v < 12.5 ? "  <- use a fuller battery" : "");
        telemetry.update();
    }

    @Override
    public void start() { readButtons(); }

    @Override
    public void loop() {
        readButtons();
        double v = bat.getVoltage();
        if (v > 5) volts = v;

        // ---- drive (half speed, same mixing as teleop) ----
        double fwd = gamepad1.left_stick_y, turn = -gamepad1.right_stick_x;
        double m = Math.max(1, Math.abs(fwd) + Math.abs(turn));
        stanga.setPower(DRIVE_SCALE * (fwd + turn) / m);
        dreapta.setPower(DRIVE_SCALE * (fwd - turn) / m);

        // ---- vision: same tags + same distance as teleop ----
        if (options) { red = !red; avg.clear(); }
        LLResult r = ll.getLatestResult();
        int nTags = 0;
        bear = Double.NaN;
        if (r != null && r.getStaleness() < 150 && r.isValid()) {
            List<CellVision.Tag> t = CellVision.tags(r, red ? new int[]{30, 34} : new int[]{38, 42});
            double[] c = CellVision.center(t, Calib.CAM_PITCH_DEG, Calib.DIST_SCALE);
            nTags = t.size();
            if (c != null) {
                bear = Math.toDegrees(Math.atan2(c[1], c[0]));          // + = left of the turret
                if (nTags >= MIN_TAGS) avg.add(Math.hypot(c[0], c[1]) / 1000.0, AVG_FRAMES, JUMP_RESET_M);
            }
        }
        boolean distOk = avg.full(AVG_FRAMES) && nTags >= MIN_TAGS;
        double dCm = distOk ? avg.mean() * 100 : Double.NaN;
        boolean aimOk = !Double.isNaN(bear) && Math.abs(bear) <= SAVE_AIM_DEG;

        // ---- turret ----
        double potV = pot.getVoltage(), tp = 0;
        if (gamepad1.dpad_left) tp = -MANUAL_TURRET;                    // left = lower pot V
        else if (gamepad1.dpad_right) tp = MANUAL_TURRET;
        else if (!Double.isNaN(bear) && Math.abs(bear) > AIM_TOL_DEG) {
            double p = AIM_KP * bear + Math.copySign(AIM_KS, bear);
            tp = -Math.max(-AIM_MAX, Math.min(AIM_MAX, p));
        }
        if ((potV >= Calib.V_LIMIT_MAX && tp > 0) || (potV <= Calib.V_LIMIT_MIN && tp < 0)) tp = 0;
        turret.setPower(tp);

        // ---- speed ----
        if (up) speed += 5;
        if (down) speed -= 5;
        if (r1) speed += 50;
        if (l1) speed -= 50;
        if (triangle) {
            double s = ShotTable.size() >= 2 ? ShotTable.speedFor(dCm) : Double.NaN;
            if (!Double.isNaN(s)) { speed = Math.round(s); msg = String.format("Start speed from table: %.0f", speed); }
            else msg = "Table needs 2+ points and DIST ok.";
        }
        speed = Math.max(0, speed);

        // ---- save / delete ----
        if (circle) {
            if (!distOk) msg = "NOT saved: wait for DIST ok (hold still, " + MIN_TAGS + "+ tags).";
            else if (!aimOk) msg = "NOT saved: turret not on the CELL (AIM).";
            else { ShotTable.put(dCm, speed); ShotTable.save(); msg = String.format("SAVED  %.0f cm -> %.0f", dCm, speed); }
        }
        if (share) {
            if (distOk && ShotTable.removeNearest(dCm, 10)) { ShotTable.save(); msg = "Deleted the point near " + Math.round(dCm) + " cm."; }
            else msg = "Nothing saved within 10 cm of here.";
        }

        // ---- flywheel + feed ----
        if (cross) { fw.setOn(!fw.isOn()); shots = ""; }
        fw.setTarget(speed);
        fw.update(volts);
        boolean feed = gamepad1.right_trigger > 0.5 && fw.isOn() && fw.isAtSpeed();
        if (gamepad1.square) { intake.setPower(-1); stagiu.setPower(-1); }
        else { intake.setPower(feed ? 1 : 0); stagiu.setPower(feed ? 1 : 0); }
        if (feed && !wasFeeding && speed > 0)
            shots = String.format("%.1f%%  ", fw.getVelocity() / speed * 100) + shots;
        if (shots.length() > 50) shots = shots.substring(0, 50);
        wasFeeding = feed;

        // ---- screen ----
        telemetry.addLine(nextStep(distOk, aimOk, dCm));
        if (!msg.isEmpty()) telemetry.addLine(">> " + msg);
        telemetry.addLine("");
        telemetry.addData("DIST", distOk ? String.format("%.0f cm  ok", dCm)
                : String.format("... (%d tags, %d/%d frames)", nTags, avg.count(), AVG_FRAMES));
        telemetry.addData("AIM", Double.isNaN(bear) ? "no CELL - D-pad L/R to turn" : String.format("%.1f deg  %s", bear, aimOk ? "ok" : "..."));
        telemetry.addData("SPEED", "%.0f   (flywheel %.0f %s)", speed, fw.getVelocity(),
                fw.isOn() ? (fw.isAtSpeed() ? "READY" : "...") : "OFF");
        telemetry.addData("Shots (speed at feed)", shots);
        telemetry.addData("Battery / alliance", "%.2f V / %s", volts, red ? "RED" : "BLUE");
        if (fw.isOn() && speed > fw.maxSpeedNow()) telemetry.addLine("!! TOO FAST for this battery !!");
        telemetry.addLine("--- GOALS ---");
        telemetry.addLine(goals());
        telemetry.addLine("--- TABLE (" + ShotTable.size() + ") ---");
        for (String s : ShotTable.lines()) telemetry.addLine(s);
        telemetry.addLine("");
        telemetry.addLine("CROSS fly | R2 shoot | UP/DOWN +-5 | R1/L1 +-50 | CIRCLE save | TRIANGLE table speed");
        telemetry.addLine("SQUARE unjam | SHARE delete here | OPTIONS alliance");
        telemetry.update();
    }

    /** One line: what to do now. */
    private String nextStep(boolean distOk, boolean aimOk, double dCm) {
        double goal = nextGoal();
        if (Double.isNaN(goal)) return "ALL GOALS DONE. Check 2 spots with another battery, then run the teleop.";
        if (!distOk) return String.format("1. Drive to ~%.0f cm. Wait for DIST ok.", goal);
        if (Math.abs(dCm - goal) > 5) return String.format("1. Go to %.0f cm: you are at %.0f (%s %.0f cm).",
                goal, dCm, dCm > goal ? "closer" : "back", Math.abs(dCm - goal));
        if (!aimOk) return "2. Wait: turret is aiming.";
        if (!fw.isOn()) return "3. CROSS = flywheel on, then hold R2.";
        return "4. Shoot. Adjust speed. 3 hits in a row -> CIRCLE.";
    }

    private double nextGoal() {
        for (String g : GOALS_CM.split(",")) {
            double cm = Double.parseDouble(g.trim());
            if (!done(cm)) return cm;
        }
        return Double.NaN;
    }

    private boolean done(double cm) {
        for (String line : ShotTable.lines()) {
            double saved = Double.parseDouble(line.trim().split(" ")[0]);
            if (Math.abs(saved - cm) <= 5) return true;
        }
        return false;
    }

    private String goals() {
        StringBuilder sb = new StringBuilder();
        for (String g : GOALS_CM.split(",")) {
            double cm = Double.parseDouble(g.trim());
            sb.append(String.format("%.0f%s  ", cm, done(cm) ? " OK" : " --"));
        }
        return sb.toString();
    }

    private void readButtons() {
        boolean[] now = {gamepad1.cross, gamepad1.circle, gamepad1.triangle, gamepad1.dpad_up, gamepad1.dpad_down,
                gamepad1.left_bumper, gamepad1.right_bumper, gamepad1.share, gamepad1.options};
        boolean[] e = new boolean[now.length];
        for (int i = 0; i < now.length; i++) { e[i] = now[i] && !prev[i]; prev[i] = now[i]; }
        cross = e[0]; circle = e[1]; triangle = e[2]; up = e[3]; down = e[4];
        l1 = e[5]; r1 = e[6]; share = e[7]; options = e[8];
    }

    @Override
    public void stop() {
        if (fw != null) fw.stop();
        for (DcMotor mo : new DcMotor[]{stanga, dreapta, intake, stagiu, turret}) if (mo != null) mo.setPower(0);
        if (ll != null) ll.stop();
    }
}
