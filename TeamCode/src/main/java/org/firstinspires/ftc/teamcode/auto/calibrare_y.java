package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@Autonomous(name = "calibrare_y")
public class calibrare_y extends LinearOpMode {

    // Motoare
    private DcMotor left;
    private DcMotor right;

    // Pinpoint
    private GoBildaPinpointDriver odo;

    // Păstrează aici valorile calibrate din codul tău anterior
    private static final double X_POD_OFFSET_MM = 95;
    private static final double Y_POD_OFFSET_MM = 45;

    private static final GoBildaPinpointDriver.EncoderDirection X_DIR =
            GoBildaPinpointDriver.EncoderDirection.REVERSED;
    private static final GoBildaPinpointDriver.EncoderDirection Y_DIR =
            GoBildaPinpointDriver.EncoderDirection.FORWARD;

    // Puteri pentru rotire — le poți regla după test
    private static final double KP_TURN = 0.9;       // putere per radian de eroare
    private static final double MIN_POWER = 0.10;
    private static final double MAX_POWER = 0.30;

    private static final double TOLERANCE_DEG = 1.5;
    private static final double TIMEOUT_S = 6.0;

    // Dacă heading-ul se mișcă în direcția greșită, schimbă 1 în -1
    private static final double TURN_POLARITY = 1.0;

    @Override
    public void runOpMode() {
        left = hardwareMap.get(DcMotor.class, "stanga");
        right = hardwareMap.get(DcMotor.class, "dreapta");
        odo = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        // Aceleași direcții ca în codul tău calibrat
        left.setDirection(DcMotorSimple.Direction.REVERSE);
        right.setDirection(DcMotorSimple.Direction.FORWARD);

        left.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        right.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        odo.setOffsets(X_POD_OFFSET_MM, Y_POD_OFFSET_MM, DistanceUnit.MM);
        odo.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
        );
        odo.setEncoderDirections(X_DIR, Y_DIR);
        odo.resetPosAndIMU();

        telemetry.addLine("Tine robotul nemiscat si apasa START.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        // Pinpoint-ul trebuie să fie nemișcat în timpul resetării.
        odo.resetPosAndIMU();
        sleep(400);
        odo.update();

        double startHeading = odo.getHeading(AngleUnit.RADIANS);
        double target90 = wrap(startHeading + Math.toRadians(90));

        // Rotește 90° într-un sens
        if (!turnTo(target90, "ROTIRE 90 GRADE")) return;

        waitForA("Verifica unghiul robotului. Apasa A pentru rotirea inapoi.");

        // Revine la heading-ul de la început
        turnTo(startHeading, "REVENIRE LA START");
    }

    private boolean turnTo(double targetHeading, String label) {
        ElapsedTime timeout = new ElapsedTime();
        ElapsedTime stable = new ElapsedTime();
        boolean inTolerance = false;

        while (opModeIsActive() && timeout.seconds() < TIMEOUT_S) {
            odo.update();

            double heading = odo.getHeading(AngleUnit.RADIANS);
            double error = wrap(targetHeading - heading);
            double errorDeg = Math.toDegrees(error);

            double leftPower = 0;
            double rightPower = 0;

            if (Math.abs(errorDeg) <= TOLERANCE_DEG) {
                stopMotors();

                if (!inTolerance) {
                    inTolerance = true;
                    stable.reset();
                }

                if (stable.seconds() >= 0.2) {
                    stopMotors();
                    return true;
                }
            } else {
                inTolerance = false;

                double turnPower = KP_TURN * error;
                double magnitude = Math.abs(turnPower);
                magnitude = Math.max(MIN_POWER, Math.min(magnitude, MAX_POWER));
                turnPower = Math.copySign(magnitude, error) * TURN_POLARITY;

                // Motoarele merg în sensuri opuse pentru a roti robotul pe loc
                leftPower = -turnPower;
                rightPower = turnPower;

                left.setPower(leftPower);
                right.setPower(rightPower);
            }

            telemetry.addData("Pas", label);
            telemetry.addData("Heading", "%.1f grade",
                    Math.toDegrees(heading));
            telemetry.addData("Tinta", "%.1f grade",
                    Math.toDegrees(targetHeading));
            telemetry.addData("Eroare", "%.1f grade", errorDeg);
            telemetry.addData("Puteri L/R", "%.2f / %.2f",
                    leftPower, rightPower);
            telemetry.update();
        }

        stopMotors();
        telemetry.addLine("Timeout: nu a ajuns la tinta.");
        telemetry.update();
        return false;
    }

    private void waitForA(String message) {
        while (opModeIsActive() && !gamepad1.a) {
            telemetry.addLine(message);
            telemetry.update();
            sleep(20);
        }

        while (opModeIsActive() && gamepad1.a) {
            sleep(20);
        }
    }

    private void stopMotors() {
        left.setPower(0);
        right.setPower(0);
    }

    private static double wrap(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }
}