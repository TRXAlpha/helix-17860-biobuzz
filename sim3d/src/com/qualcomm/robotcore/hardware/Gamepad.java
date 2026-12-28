package com.qualcomm.robotcore.hardware;
public class Gamepad {
    public boolean triangle, cross, circle, square, share, options, ps, touchpad, dpad_up, dpad_down, dpad_left, dpad_right, left_bumper, right_bumper, left_stick_button, right_stick_button;
    public boolean a, b, x, y, back, start, guide;                 // the same buttons with their Xbox names
    public float right_trigger, left_trigger, left_stick_y, left_stick_x, right_stick_x, right_stick_y;
    public void rumble(int ms) { } public void rumble(double l, double r, int ms) { } public void rumbleBlips(int n) { }
    /** lx ly rx ry lt rt, then the buttons as bits in the order of the browser's "standard" controller. */
    public void set(double lx, double ly, double rx, double ry, double lt, double rt, int k) {
        left_stick_x = dead(lx); left_stick_y = dead(ly); right_stick_x = dead(rx); right_stick_y = dead(ry); left_trigger = (float) lt; right_trigger = (float) rt;
        a = cross = bit(k, 0); b = circle = bit(k, 1); x = square = bit(k, 2); y = triangle = bit(k, 3); left_bumper = bit(k, 4); right_bumper = bit(k, 5);
        back = share = bit(k, 8); start = options = bit(k, 9); left_stick_button = bit(k, 10); right_stick_button = bit(k, 11);
        dpad_up = bit(k, 12); dpad_down = bit(k, 13); dpad_left = bit(k, 14); dpad_right = bit(k, 15); guide = ps = bit(k, 16); touchpad = bit(k, 17); }
    private static boolean bit(int k, int i) { return (k >> i & 1) != 0; }
    private static float dead(double v) { return Math.abs(v) < 0.05 ? 0 : (float) Math.max(-1, Math.min(1, v)); }
}
