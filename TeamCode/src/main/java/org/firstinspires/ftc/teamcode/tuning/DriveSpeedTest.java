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
    static final String LEFT_NAME     = "left";
    static final String RIGHT_NAME    = "right";
    static final String PINPOINT_NAME = "pinpoint";
    static final double WHEEL_DIAMETER_M = 0.096;   // 96 mm goBILDA wheel
    // -----------------------

    static final double TICKS_PER_REV = 384.5;      // goBILDA 5203, 13.7:1
    static final double FREE_TPS = 435.0 / 60.0 * TICKS_PER_REV; // ~2788
    static final double FREE_MS  = 435.0 / 60.0 * Math.PI * WHEEL_DIAMETER_M;

    @Override
    public void runOpMode() {
        DcMotorEx left  = hardwareMap.get(DcMotorEx.class, LEFT_NAME);
        DcMotorEx right = hardwareMap.get(DcMotorEx.class, RIGHT_NAME);
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();
        GoBildaPinpointDriver pp = hardwareMap.get(GoBildaPinpointDriver.class, PINPOINT_NAME);

        left.setDirection(DcMotorSimple.Direction.REVERSE); // flip if robot spins
        right.setDirection(DcMotorSimple.Direction.FORWARD);

        for (DcMotorEx m : new DcMotorEx[]{left, right}) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // no PID cap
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

        double ground = 0;             // filtered ground speed, m/s
        double peakL = 0, peakR = 0, peakGround = 0, peakWheel = 0;
        double t1ms = -1;              // time to reach 1.0 m/s
        boolean wasPressed = false;

        while (opModeIsActive()) {
            boolean pressed = gamepad1.a;
            if (pressed && !wasPressed) { run.reset(); t1ms = -1; }
            wasPressed = pressed;

            double power = pressed ? 1.0 : 0.0;
            left.setPower(power);
            right.setPower(power);

            if (gamepad1.x) { peakL = 0; peakR = 0; peakGround = 0; peakWheel = 0; t1ms = -1; }

            // --- Pinpoint ground speed (from position delta) ---
            pp.update();
            double x = pp.getPosX(DistanceUnit.METER);
            double y = pp.getPosY(DistanceUnit.METER);
            double dt = loop.seconds();
            loop.reset();
            if (dt > 0) {
                double raw = Math.hypot(x - lastX, y - lastY) / dt;
                ground = 0.7 * ground + 0.3 * raw; // light smoothing
            }
            lastX = x;
            lastY = y;

            // --- Wheel speed (from motor encoders) ---
            double vL = Math.abs(left.getVelocity());   // ticks/s
            double vR = Math.abs(right.getVelocity());
            double wheel = (vL + vR) / 2 / TICKS_PER_REV * Math.PI * WHEEL_DIAMETER_M;

            peakL = Math.max(peakL, vL);
            peakR = Math.max(peakR, vR);
            peakWheel  = Math.max(peakWheel, wheel);
            peakGround = Math.max(peakGround, ground);
            if (pressed && t1ms < 0 && ground >= 1.0) t1ms = run.milliseconds();

            double slip = wheel > 0.1 ? 100 * (1 - ground / wheel) : 0;

            telemetry.addData("Battery V", "%.2f", battery.getVoltage());
            telemetry.addData("Loop ms", "%.0f", dt * 1000);
            telemetry.addLine("--- now ---");
            telemetry.addData("Wheel m/s", "%.2f", wheel);
            telemetry.addData("Ground m/s", "%.2f", ground);
            telemetry.addData("Slip", "%.0f%%", slip);
            telemetry.addData("L / R amps", "%.1f / %.1f",
                    left.getCurrent(CurrentUnit.AMPS), right.getCurrent(CurrentUnit.AMPS));
            telemetry.addLine("--- peaks ---");
            telemetry.addData("L ticks/s", "%.0f (%.0f%% free)", peakL, 100 * peakL / FREE_TPS);
            telemetry.addData("R ticks/s", "%.0f (%.0f%% free)", peakR, 100 * peakR / FREE_TPS);
            telemetry.addData("Wheel m/s", "%.2f (free %.2f)", peakWheel, FREE_MS);
            telemetry.addData("Ground m/s", "%.2f", peakGround);
            telemetry.addData("0 -> 1 m/s", t1ms < 0 ? "-" : String.format("%.0f ms", t1ms));
            telemetry.addData("Heading deg", "%.1f", Math.toDegrees(pp.getHeading(AngleUnit.RADIANS)));
            telemetry.update();
        }

        left.setPower(0);
        right.setPower(0);
    }
}
