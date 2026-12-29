package sim3d;

import java.lang.management.ManagementFactory;
import java.util.*;
import org.firstinspires.ftc.teamcode.teleop.lite.*;

/** How much CPU does one simulated second cost? ./check.sh cpu     Measured on the physics thread only, after a warm-up. */
public class Cpu {
    @SuppressWarnings("deprecation") public static void main(String[] a) {
        com.sun.management.ThreadMXBean mx = (com.sun.management.ThreadMXBean) ManagementFactory.getThreadMXBean(); long me = Thread.currentThread().getId();
        for (int run = 0; run < 4; run++) {
            Sim.rnd = new Random(3); sim.World.rnd = new Random(4); Sim.init(); if (run % 2 == 1) Sim.play("free", TeleopLiteRed.class, "", null, ""); int s = 20; double[] pad = new double[8]; long t = mx.getThreadCpuTime(me), m = mx.getThreadAllocatedBytes(me);
            for (int i = 0; i < s * 1000; i++) { if (i % 20 == 0 && run % 2 == 1) { pad[1] = -0.6 * Math.sin(i / 1500.0); pad[2] = 0.5 * Math.sin(i / 900.0); pad[5] = i / 4000 % 2; pad[6] = 16; Sim.pad(pad); } if (run % 2 == 1) Sim.tick(); else Sim.ph.step(); }
            if (run > 1) System.out.printf(Locale.US, "%s: %.1f ms of CPU and %.2f MB of garbage per simulated second%n", run % 2 == 1 ? "whole sim, robot drives and shoots" : "physics only, match start (56 balls)", (mx.getThreadCpuTime(me) - t) / 1e6 / s, (mx.getThreadAllocatedBytes(me) - m) / 1048576.0 / s);
        }
        Sim.stopAll();
    }
}
