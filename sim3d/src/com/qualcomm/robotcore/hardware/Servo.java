package com.qualcomm.robotcore.hardware; /** This robot has no servos: asking for one gives the same error as a wrong name on the hub. */
public interface Servo { enum Direction { FORWARD, REVERSE } void setPosition(double p); double getPosition(); void setDirection(Direction d); void scaleRange(double a, double b); }
