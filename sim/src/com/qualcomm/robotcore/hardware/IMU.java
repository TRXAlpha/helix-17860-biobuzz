package com.qualcomm.robotcore.hardware; import org.firstinspires.ftc.robotcore.external.navigation.Quaternion;
/** The Control Hub's gyro. The hub is mounted in a crooked way on purpose: the code must not care. */
public class IMU { public static boolean MISSING = Boolean.getBoolean("nohub");
    public static class Parameters { public Parameters(Object o) { } }
    public boolean initialize(Parameters p) { return true; }
    public Quaternion getRobotOrientationAsQuaternion() { if (MISSING) return new Quaternion(1, 0, 0, 0, 0); double a = sim.World.hubYaw() / 2, c = Math.cos(a), s = Math.sin(a), w = 0.5, x = 0.5, y = -0.5, z = 0.5;   // yaw * mounting
        return new Quaternion((float) (c * w - s * z), (float) (c * x - s * y), (float) (c * y + s * x), (float) (c * z + s * w), 1); } }
