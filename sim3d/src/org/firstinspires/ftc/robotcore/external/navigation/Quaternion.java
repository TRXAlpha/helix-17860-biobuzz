package org.firstinspires.ftc.robotcore.external.navigation;
public class Quaternion { public float w, x, y, z; public long acquisitionTime;
    public Quaternion(float w, float x, float y, float z, long t) { this.w = w; this.x = x; this.y = y; this.z = z; acquisitionTime = t; } }
