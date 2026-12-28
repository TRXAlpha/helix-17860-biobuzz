package org.firstinspires.ftc.robotcore.external.navigation;
public enum DistanceUnit { METER(1000), CM(10), MM(1), INCH(25.4); final double mm; DistanceUnit(double m) { mm = m; }
    public double fromUnit(DistanceUnit u, double v) { return v * u.mm / mm; } public double toMm(double v) { return v * mm; } public double toCm(double v) { return v * mm / 10; } public double toMeters(double v) { return v * mm / 1000; } public double toInches(double v) { return v * mm / 25.4; }
    public double fromMm(double v) { return v / mm; } public double fromCm(double v) { return v * 10 / mm; } public double fromMeters(double v) { return v * 1000 / mm; } public double fromInches(double v) { return v * 25.4 / mm; } }
