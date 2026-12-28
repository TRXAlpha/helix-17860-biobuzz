package com.qualcomm.robotcore.eventloop.opmode; import com.qualcomm.robotcore.hardware.*; import org.firstinspires.ftc.robotcore.external.Telemetry;
public abstract class OpMode { public Gamepad gamepad1 = sim.World.pad, gamepad2 = sim.World.pad2; public HardwareMap hardwareMap = new HardwareMap(); public Telemetry telemetry = sim.World.tele; public double time;
    private final double t0 = sim.World.t; public boolean stopRequested;
    public double getRuntime() { return sim.World.t - t0; } public void resetRuntime() { } public final void requestOpModeStop() { stopRequested = true; }
    public abstract void init(); public void init_loop() { } public void start() { } public abstract void loop(); public void stop() { } }
