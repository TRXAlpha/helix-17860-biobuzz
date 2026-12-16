package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

/*
 * PINPOINT GUARD - keeps the pose alive when the Pinpoint glitches or reboots.
 *
 *   Bad read / I2C error / NaN   -> this loop is ignored, the last good pose is kept.
 *   Pose jump (> JUMP_MM in 1 loop) -> ignored up to JUMP_LOOPS loops, then accepted (it was real).
 *   REBOOT (status NOT_READY / CALIBRATING, or pose snapped back to 0,0)
 *                                -> wait until READY, send the setup again, put the LAST GOOD pose back.
 *   Pod fault (X / Y / no pods)  -> reported. This is hardware (cable / pod); code cannot fix it.
 *
 * A reboot almost always = the Pinpoint lost power for a moment: battery sag (flywheel + drive start),
 * a loose I2C cable, or static. PINPOINT DIAG shows which.
 *
 * Usage:
 *   guard = new PinpointGuard(hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint"), -44.3, -6.6);
 *   guard.resetToZero();               // INIT, robot still
 *   boolean ok = guard.update();       // every loop, instead of odo.update()
 *   guard.x(), guard.y(), guard.heading(), guard.omega()   // last GOOD values (mm, rad, rad/s)
 */
@Config
public class PinpointGuard {
    public static double JUMP_MM = 250;         // more than this in ONE loop = not real motion
    public static int JUMP_LOOPS = 4;           // the same jump this many loops in a row = real, accept it
    public static double READY_WAIT_MS = 50;    // after a reboot: READY this long before the pose is put back

    private final GoBildaPinpointDriver odo;
    private final double offX, offY;

    private double x, y, h, w;                  // last good pose (mm, rad) and turn rate (rad/s)
    private boolean haveGood = false, good = false, restoring = false, podFault = false;
    private int jumpLoops = 0;
    private int badReads = 0, jumps = 0, reboots = 0;
    private String state = "starting";
    private GoBildaPinpointDriver.DeviceStatus status = GoBildaPinpointDriver.DeviceStatus.NOT_READY;
    private final ElapsedTime readyTimer = new ElapsedTime();
    private final ElapsedTime sinceProblem = new ElapsedTime();

    public PinpointGuard(GoBildaPinpointDriver odo, double offXmm, double offYmm) {
        this.odo = odo;
        this.offX = offXmm;
        this.offY = offYmm;
        configure();
        sinceProblem.reset();
    }

    /** Same setup as before; sent again after every reboot (a rebooted Pinpoint forgets it). */
    private void configure() {
        odo.setOffsets(offX, offY, DistanceUnit.MM);
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.REVERSED,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
    }

    /** INIT only, robot still: pose 0,0,0 and IMU calibration. */
    public void resetToZero() {
        odo.resetPosAndIMU();
        x = y = h = w = 0;
        haveGood = false;
        restoring = false;
    }

    /** Put a known pose (mm, rad). Also the new "last good" pose. */
    public void setPose(double xMm, double yMm, double hRad) {
        odo.setPosition(new Pose2D(DistanceUnit.MM, xMm, yMm, AngleUnit.RADIANS, hRad));
        x = xMm; y = yMm; h = hRad;
        haveGood = true;
        jumpLoops = 0;
    }

    /** Call once per loop. true = the pose of THIS loop is good. */
    public boolean update() {
        try {
            odo.update();
            status = odo.getDeviceStatus();
        } catch (RuntimeException e) {                       // I2C error
            return bad("I2C ERROR");
        }

        // ---- reboot: wait for READY, then put the last good pose back ----
        boolean booting = status == GoBildaPinpointDriver.DeviceStatus.NOT_READY
                || status == GoBildaPinpointDriver.DeviceStatus.CALIBRATING;
        if (restoring || (booting && haveGood)) {
            if (!restoring) { restoring = true; reboots++; readyTimer.reset(); }
            if (booting) { readyTimer.reset(); return bad("REBOOT - waiting"); }
            if (readyTimer.milliseconds() < READY_WAIT_MS) return bad("REBOOT - settling");
            configure();
            odo.setPosition(new Pose2D(DistanceUnit.MM, x, y, AngleUnit.RADIANS, h));
            restoring = false;
            jumpLoops = 0;
            return bad("REBOOT - pose restored");                // first loop after: still use the old pose
        }

        podFault = status == GoBildaPinpointDriver.DeviceStatus.FAULT_X_POD_NOT_DETECTED
                || status == GoBildaPinpointDriver.DeviceStatus.FAULT_Y_POD_NOT_DETECTED
                || status == GoBildaPinpointDriver.DeviceStatus.FAULT_NO_PODS_DETECTED;
        if (podFault) return bad("POD FAULT (cable / pod)");
        if (status == GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ) return bad("BAD READ");
        if (status == GoBildaPinpointDriver.DeviceStatus.FAULT_IMU_RUNAWAY) return bad("IMU RUNAWAY");

        Pose2D p = odo.getPosition();
        double nx = p.getX(DistanceUnit.MM), ny = p.getY(DistanceUnit.MM), nh = p.getHeading(AngleUnit.RADIANS);
        double nw = odo.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
        if (Double.isNaN(nx) || Double.isNaN(ny) || Double.isNaN(nh) || Double.isNaN(nw)) return bad("NaN");

        if (haveGood) {
            // a reboot that we missed: pose snapped back to ~0 while we were far away
            if (Math.hypot(nx, ny) < 5 && Math.abs(nh) < 0.01 && Math.hypot(x, y) > 150) {
                restoring = true; reboots++; readyTimer.reset();
                return bad("REBOOT - pose was zeroed");
            }
            if (Math.hypot(nx - x, ny - y) > JUMP_MM) {
                if (++jumpLoops < JUMP_LOOPS) { jumps++; return bad("JUMP ignored"); }
            }
        }
        jumpLoops = 0;
        x = nx; y = ny; h = nh; w = nw;
        haveGood = true;
        good = true;
        state = "OK";
        return true;
    }

    private boolean bad(String why) {
        good = false;
        state = why;
        if (!why.startsWith("JUMP")) badReads++;
        sinceProblem.reset();
        return false;
    }

    public double x() { return x; }
    public double y() { return y; }
    public double heading() { return h; }
    /** Turn rate of the last good loop; 0 while the pose is not good. */
    public double omega() { return good ? w : 0; }
    public boolean isGood() { return good; }
    public boolean isPodFault() { return podFault; }
    public boolean isRestoring() { return restoring; }
    public String state() { return state; }
    public GoBildaPinpointDriver.DeviceStatus status() { return status; }
    public int badReads() { return badReads; }
    public int jumps() { return jumps; }
    public int reboots() { return reboots; }
    public double secondsSinceProblem() { return sinceProblem.seconds(); }
    public GoBildaPinpointDriver raw() { return odo; }
}
