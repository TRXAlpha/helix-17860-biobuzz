package com.qualcomm.robotcore.eventloop.opmode;
import java.util.concurrent.SynchronousQueue; import java.util.concurrent.TimeUnit;
/**
 * runOpMode() runs in its own thread, but only while the simulator waits for it: the two take turns, one hub loop each time the code calls
 * opModeIsActive(), opModeInInit(), idle(), sleep() or waitForStart(). So a run is the same every time.
 */
public abstract class LinearOpMode extends OpMode {
    private final SynchronousQueue<Object> toCode = new SynchronousQueue<>(), toSim = new SynchronousQueue<>(); private Thread th; private volatile boolean started, stop, ended; private Throwable failed;
    public abstract void runOpMode() throws InterruptedException;
    private static class Stop extends RuntimeException { Stop() { super(null, null, false, false); } }
    private void yield_() { if (Thread.currentThread() != th) return; try { toSim.put(this); toCode.take(); } catch (InterruptedException e) { throw new Stop(); } }
    private void turn() { if (ended) return; try { toCode.put(this); Object o; do o = toSim.poll(3, TimeUnit.SECONDS); while (o == null && !ended && spin()); } catch (InterruptedException e) { Thread.currentThread().interrupt(); }
        if (failed != null) { Throwable f = failed; failed = null; if (f instanceof RuntimeException) throw (RuntimeException) f; if (f instanceof Error) throw (Error) f; throw new RuntimeException(f); } }
    private boolean spin() { failed = new RuntimeException("this OpMode runs without ever calling opModeIsActive(), sleep() or idle(): it would block the robot"); th.interrupt(); ended = true; return false; }
    @Override public final void init() { th = new Thread(() -> { try { toCode.take(); runOpMode(); } catch (Stop | InterruptedException e) { } catch (Throwable e) { failed = e; } ended = true; try { toSim.offer(this, 200, TimeUnit.MILLISECONDS); } catch (InterruptedException e) { } }, "runOpMode"); th.setDaemon(true); th.start(); turn(); }
    @Override public final void init_loop() { turn(); }
    @Override public final void start() { started = true; }
    @Override public final void loop() { if (ended) requestOpModeStop(); else turn(); }
    @Override public final void stop() { stop = true; if (th == null) return; for (int i = 0; i < 50 && !ended; i++) turn(); if (!ended) th.interrupt(); }
    public void waitForStart() { while (!started && !stop) yield_(); }
    public final boolean opModeIsActive() { yield_(); return started && !stop; }
    public final boolean opModeInInit() { yield_(); return !started && !stop; }
    public final boolean isStarted() { return started || stop; } public final boolean isStopRequested() { return stop; }
    public final void idle() { yield_(); }
    public final void sleep(long ms) { double t = sim.World.t + ms / 1000.0; while (sim.World.t < t && !stop) yield_(); }
}
