package org.firstinspires.ftc.teamcode.teleop.lite;
import sim.World;
/** AUTO POINTS on the simulated robot: right numbers, refuses a dead Pinpoint, the drive test stops when Triangle is let go. */
public class PointsCheck {
    static AutoPoints o; static double t0; static double far;
    static void go(double s) { double e = World.t + s; while (World.t < e) { o.loop(); for (int i = 0; i < 20; i++) World.step(0.001); far = Math.max(far, Math.hypot(World.x - x0, World.y - y0)); } }
    static double x0, y0, h0;
    static void begin() { World.reset(); World.x = x0 = -500; World.y = y0 = -1200; World.h = h0 = Math.toRadians(90); World.potV = 1.1; far = 0; o = new AutoPoints(); o.init(); for (int i = 0; i < 20; i++) { o.init_loop(); for (int j = 0; j < 20; j++) World.step(0.001); } o.start(); }
    static void press(int b) { World.pad.cross = b == 0; World.pad.dpad_down = b == 1; go(0.1); World.pad.cross = World.pad.dpad_down = false; go(0.1); }
    static void ok(String n, boolean b) { System.out.println((b ? "PASS " : "FAIL ") + n); }
    public static void main(String[] a) {
        begin(); double fwd0 = World.y;
        World.pad.left_stick_y = -1; go(1.5); World.pad.cross = true; go(0.1); World.pad.cross = false;
        ok("no save while driving: " + o.note, o.saved[0] == null);
        World.pad.left_stick_y = 0; go(1); World.pad.right_stick_x = -1; go(0.8); World.pad.right_stick_x = 0; go(1); press(0);
        double dx = World.x - x0, dy = World.y - y0, X = dx * Math.cos(h0) + dy * Math.sin(h0), Y = -dx * Math.sin(h0) + dy * Math.cos(h0), H = Math.toDegrees(World.h - h0);
        double[] s = o.saved[0];
        ok(String.format("saved %.0f %.0f %.1f, true %.0f %.0f %.1f", s[0], s[1], s[2], X, Y, H), X > 200 && H > 20 && Math.hypot(s[0] - X, s[1] - Y) < 25 && Math.abs(s[2] - H) < 2);
        press(0); ok("next point", o.saved[1] != null);
        World.ODO_FAULT = true; go(0.3); press(0); ok("FAULT refused: " + o.note, o.saved[2] == null); World.ODO_FAULT = false;
        o.stop(); begin(); World.pad.triangle = true; go(17.5);
        ok(String.format("drive test: farthest %.0f mm, ends %.0f mm from the start", far, Math.hypot(World.x - x0, World.y - y0)), far > 300 && far < 1500);
        o.stop(); begin(); World.pad.triangle = true; go(4.3); World.pad.triangle = false; go(0.1);
        ok("Triangle let go = stop", World.m("stanga").power == 0 && World.m("dreapta").power == 0); o.stop();
    }
}
