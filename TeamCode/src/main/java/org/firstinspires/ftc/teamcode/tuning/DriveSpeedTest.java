package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@TeleOp(name = "Drive Speed Test", group = "Test")
public class DriveSpeedTest extends LinearOpMode {

    // ---- CHANGE THESE ----
    static final String LEFT_NAME     = "stanga";
    static final String RIGHT_NAME    = "dreapta";
    static final String PINPOINT_NAME = "pinpoint";
    static final double WHEEL_DIAMETER_M = 0.100;   // 96 mm goBILDA wheel
    // -----------------------

    // goBILDA 5203 13.7:1 free speed = 435 RPM
    static final double FREE_MS = 435.0 / 60.0 * Math.PI * WHEEL_DIAMETER_M;

    @Override
    public void runOpMode() {
        DcMotorEx left  = hardwareMap.get(DcMotorEx.class, LEFT_NAME);
        DcMotorEx right = hardwareMap.get(DcMotorEx.class, RIGHT_NAME);
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();
        GoBildaPinpointDriver pp = hardwareMap.get(GoBildaPinpointDriver.class, PINPOINT_NAME);

        left.setDirection(DcMotorSimple.Direction.REVERSE); // flip if robot spins
        right.setDirection(DcMotorSimple.Direction.FORWARD);

        for (DcMotorEx m : new DcMotorEx[]{left, right}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        // Change to goBILDA_SWINGARM_POD if you use swingarm pods.
        pp.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pp.resetPosAndIMU(); // robot must be still

        telemetry.addLine("Keep robot still. HOLD A = full forward.");
        telemetry.addLine("X = reset peaks.");
        telemetry.update();
        waitForStart();

        ElapsedTime loop = new ElapsedTime();
        ElapsedTime run  = new ElapsedTime();
        pp.update();
        double lastX = pp.getPosX(DistanceUnit.METER);
        double lastY = pp.getPosY(DistanceUnit.METER);

        double speed = 0, peak = 0;
        double t1ms = -1;              // time to reach 1.0 m/s
        double peakAmps = 0, minVolts = 99;
        boolean wasPressed = false;

        while (opModeIsActive()) {
            boolean pressed = gamepad1.a;
            if (pressed && !wasPressed) { run.reset(); t1ms = -1; }
            wasPressed = pressed;

            double power = pressed ? 1.0 : 0.0;
            left.setPower(power);
            right.setPower(power);

            if (gamepad1.x) { peak = 0; t1ms = -1; peakAmps = 0; minVolts = 99; }

            pp.update();
            double x = pp.getPosX(DistanceUnit.METER);
            double y = pp.getPosY(DistanceUnit.METER);
            double dt = loop.seconds();
            loop.reset();
            if (dt > 0) {
                double raw = Math.hypot(x - lastX, y - lastY) / dt;
                speed = 0.7 * speed + 0.3 * raw; // light smoothing
            }
            lastX = x;
            lastY = y;

            peak = Math.max(peak, speed);
            if (pressed && t1ms < 0 && speed >= 1.0) t1ms = run.milliseconds();

            double aL = left.getCurrent(CurrentUnit.AMPS);
            double aR = right.getCurrent(CurrentUnit.AMPS);
            double v  = battery.getVoltage();
            peakAmps = Math.max(peakAmps, Math.max(aL, aR));
            minVolts = Math.min(minVolts, v);

            telemetry.addData("Speed m/s", "%.2f", speed);
            telemetry.addData("Peak m/s", "%.2f (%.0f%% of free %.2f)",
                    peak, 100 * peak / FREE_MS, FREE_MS);
            telemetry.addData("0 -> 1 m/s", t1ms < 0 ? "-" : String.format("%.0f ms", t1ms));
            telemetry.addData("Heading deg", "%.1f", Math.toDegrees(pp.getHeading(AngleUnit.RADIANS)));
            telemetry.addLine();
            telemetry.addData("L / R amps", "%.1f / %.1f", aL, aR);
            telemetry.addData("Peak amps", "%.1f", peakAmps);
            telemetry.addData("Battery V", "%.2f (min %.2f)", v, minVolts);
            telemetry.addData("Loop ms", "%.0f", dt * 1000);
            telemetry.update();
        }

        left.setPower(0);
        right.setPower(0);
    }
}