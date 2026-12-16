package org.firstinspires.ftc.teamcode.auto;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@Autonomous (name= "AutonomSC")
@Config
public class AutonomSC  extends LinearOpMode {
    private static final double X_POD_OFFSET_MM = 95;  // TODO: masoara
    private static final double Y_POD_OFFSET_MM = 45;  // TODO: masoara

    // Daca podul X da valori NEGATIVE cand robotul merge inainte -> schimba in REVERSED
    private static final GoBildaPinpointDriver.EncoderDirection X_DIR =
            GoBildaPinpointDriver.EncoderDirection.REVERSED;
    private static final GoBildaPinpointDriver.EncoderDirection Y_DIR =
            GoBildaPinpointDriver.EncoderDirection.FORWARD;

    // --- Motoare ---
    // Daca robotul merge inapoi cand ar trebui inainte, inverseaza ambele.
    private static final DcMotorSimple.Direction stanga = DcMotorSimple.Direction.REVERSE;
    private static final DcMotorSimple.Direction dreapta = DcMotorSimple.Direction.FORWARD;

    // --- Control ---
    public static double MAX_POWER = 0.5;     // viteza maxima
    public static double MIN_POWER = 0.12;    // sa nu se blocheze aproape de tinta
    public static double KP_DIST = 0.003;     // putere per mm eroare
    public static double KP_HEADING = 1.5;    // corectie de directie (putere per radian)
    private static final double TOLERANTA_MM = 3.0;  // cat de aproape = "ajuns"
    private static final double TIMEOUT_S = 10.0;    // siguranta per deplasare

    // Apasa A la capat de drum inainte pentru a masura manual cu ruleta
    private static final boolean ASTEAPTA_MASURARE = true;

    // ===================================================================

    private DcMotor left, right;
    private GoBildaPinpointDriver odo;

    @Override
    public void runOpMode() {
        left = hardwareMap.get(DcMotor.class, "stanga");
        right = hardwareMap.get(DcMotor.class, "dreapta");
        odo = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        left.setDirection(stanga);
        right.setDirection(dreapta);
        left.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        right.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        left.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        right.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        odo.setOffsets(X_POD_OFFSET_MM, Y_POD_OFFSET_MM, DistanceUnit.MM);
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(X_DIR, Y_DIR);
        odo.resetPosAndIMU();   // robotul trebuie sa stea nemiscat ~0.25 s

        telemetry.addLine("Pune robotul la start si NU-L misca.");
        telemetry.addLine("Apasa START cand e gata.");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // Reset pozitie: 0,0 si heading 0 la start
        odo.resetPosAndIMU();
        sleep(400);
        odo.update();
        double startX = odo.getPosX(DistanceUnit.MM);
        double startHeading = odo.getHeading(AngleUnit.RADIANS);
    }
}