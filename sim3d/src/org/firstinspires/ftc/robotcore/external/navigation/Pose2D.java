package org.firstinspires.ftc.robotcore.external.navigation;
public class Pose2D { final double x, y, h; /** mm, rad */ public Pose2D(double x, double y, double h) { this.x = x; this.y = y; this.h = h; }
    public Pose2D(DistanceUnit d, double x, double y, AngleUnit a, double h) { this.x = d.toMm(x); this.y = d.toMm(y); this.h = a == AngleUnit.DEGREES ? Math.toRadians(h) : h; }
    public double getX(DistanceUnit u) { return u.fromMm(x); } public double getY(DistanceUnit u) { return u.fromMm(y); } public double getHeading(AngleUnit u) { return u == AngleUnit.DEGREES ? Math.toDegrees(h) : h; } }
