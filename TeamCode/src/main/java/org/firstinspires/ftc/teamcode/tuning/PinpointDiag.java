package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Calib;
import org.firstinspires.ftc.teamcode.Flywheel;
import org.firstinspires.ftc.teamcode.PinpointGuard;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/*
 * PINPOINT DIAG - why does the Pinpoint die? Run it, do what kills it in a match, read the screen.
 *
 *   CROSS      flywheel on/off (big current at spin-up = battery sag)
 *   Sticks     drive (full power: hard starts / pushing = battery sag)
 *   TRIANGLE   STRESS: flywheel on/off every 1.5 s by itself (repeat the sag again and again)
 *   SQUARE     clear the log
 *
 * Every problem is logged with the battery volts at that moment and the LOWEST volts of the last 0.5 s.
 *   Problems only when the volts dipped  -> POWER: the Pinpoint browns out. Fix: battery / wiring / move the
 *                                           Pinpoint to an I2C port alone, check the hub's power and the switch.
 *   Problems with good volts             -> CABLE / I2C / static: reseat or replace the I2C cable, keep the
 *                                           cable away from motor wires, ground the frame (ESD).
 *   POD FAULT                            -> pod cable or the pod itself.
 */
@TeleOp(name = "PINPOINT DIAG", group = "tuning")
public class PinpointDiag extends OpMode {
    private PinpointGuard guard;
    private Flywheel fw;
    private DcMotor stanga, dreapta;
    private VoltageSensor bat;

    private final List<String> log = new ArrayList<>();
    private final ElapsedTime clock = new ElapsedTime(), stressTimer = new ElapsedTime();
    private final double[] vHist = new double[64], tHist = new double[64];
    private int hI = 0;
    private double vMinAll = 99, lastMs = 0, loopMax = 0;
    private boolean stress = false, wasGood = true, pCross, pTri, pSq;
    private String lastState = "";
    private int loops = 0;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        Calib.load();
        guard = new PinpointGuard(hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint"), -44.3, -6.6);
        guard.resetToZero();
        fw = new Flywheel(hardwareMap);
        stanga = hardwareMap.dcMotor.get("stanga");
        dreapta = hardwareMap.dcMotor.get("dreapta");
        dreapta.setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotor m : new DcMotor[]{stanga, dreapta}) m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        bat = hardwareMap.voltageSensor.iterator().next();
    }

    @Override
    public void init_loop() {
        telemetry.addLine("PINPOINT DIAG - robot still during INIT. START, then do what kills it.");
        telemetry.update();
    }

    @Override
    public void start() { clock.reset(); stressTimer.reset(); }

    @Override
    public void loop() {
        double now = clock.milliseconds();
        double loopMs = now - lastMs;
        lastMs = now;
        if (loops++ > 5) loopMax = Math.max(loopMax, loopMs);
        double v = bat.getVoltage();
        vHist[hI] = v; tHist[hI] = now; hI = (hI + 1) % vHist.length;
        if (v > 3) vMinAll = Math.min(vMinAll, v);

        // ---- controls ----
        if (gamepad1.cross && !pCross) fw.setOn(!fw.isOn());
        if (gamepad1.triangle && !pTri) { stress = !stress; stressTimer.reset(); }
        if (gamepad1.square && !pSq) { log.clear(); vMinAll = 99; loopMax = 0; }
        pCross = gamepad1.cross; pTri = gamepad1.triangle; pSq = gamepad1.square;
        if (stress && stressTimer.seconds() > 1.5) { fw.setOn(!fw.isOn()); stressTimer.reset(); }

        double fwd = gamepad1.left_stick_y, turn = -gamepad1.right_stick_x;
        double m = Math.max(1, Math.abs(fwd) + Math.abs(turn));
        stanga.setPower((fwd + turn) / m);
        dreapta.setPower((fwd - turn) / m);

        fw.setTarget(Calib.SHOT_SPEED);
        fw.update(v);

        // ---- pinpoint ----
        boolean good = guard.update();
        String st = guard.state();
        if ((!good && (wasGood || !st.equals(lastState))) ) {
            double vLow = 99;
            for (int i = 0; i < vHist.length; i++) if (now - tHist[i] <= 500 && vHist[i] > 3) vLow = Math.min(vLow, vHist[i]);
            log.add(0, String.format(Locale.US, "%6.1fs  %-24s  V now %.2f  low(0.5s) %.2f  fly %s",
                    now / 1000, st, v, vLow, fw.isOn() ? "ON" : "off"));
            if (log.size() > 10) log.remove(10);
        }
        wasGood = good;
        lastState = st;

        // ---- screen ----
        telemetry.addLine("CROSS fly | TRIANGLE stress " + (stress ? "ON" : "off") + " | SQUARE clear | sticks drive");
        telemetry.addData("Pinpoint", "%s   status %s", good ? "GOOD" : "BAD", guard.status());
        telemetry.addData("Reboots / bad loops / jumps", "%d / %d / %d", guard.reboots(), guard.badReads(), guard.jumps());
        GoBildaPinpointDriver raw = guard.raw();
        try {
            telemetry.addData("Pinpoint rate / loop", raw.getFrequency() + " Hz / " + raw.getLoopTime() + " us");
        } catch (RuntimeException e) {
            telemetry.addData("Pinpoint rate / loop", "read failed");
        }
        telemetry.addData("Pose", "%.0f / %.0f mm / %.1f deg", guard.x(), guard.y(), Math.toDegrees(guard.heading()));
        telemetry.addData("Battery now / lowest", "%.2f / %.2f V", v, vMinAll);
        telemetry.addData("OpMode loop worst", "%.0f ms", loopMax);
        telemetry.addData("Flywheel", "%.0f / %.0f  %s", fw.getVelocity(), Calib.SHOT_SPEED, fw.isOn() ? "ON" : "off");
        telemetry.addLine("--- PROBLEMS (newest first) ---");
        if (log.isEmpty()) telemetry.addLine("none yet");
        for (String s : log) telemetry.addLine(s);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (fw != null) fw.stop();
        if (stanga != null) { stanga.setPower(0); dreapta.setPower(0); }
    }
}
