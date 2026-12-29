package sim3d;

import java.util.*;

/*
 * THE PHYSICS. 1000 steps a second. Units m, kg, s, rad. Field frame: +x to the blue wall, +y away from the audience, +z up, 0 = middle.
 *
 * BALLS   every ball is a hollow rigid sphere with spin: gravity, air drag, lift from the spin, bounce, sliding and rolling friction, ball on ball.
 * HIVES   a real seesaw: the center of mass is above the pivot, so it holds one side until the balls in the raised CELL weigh enough.
 *         Nothing counts balls. The number to tip (8 POLLEN, or 3 NECTAR + 3 POLLEN) comes out of the weights, see Check.
 * ROBOT   a rigid body on 4 wheels (rear grip, front omni, both sides driven). The motors turn the wheels, the grip moves the robot: it can slip,
 *         push, get stuck on a ball and slide along a wall.
 * HITS    one after the other, as in a real pile: ball on ball, that ball on the skin of the CELL, back again. Every hit costs speed, so a pile swallows a ball.
 * RESTING contacts are solved together (sequential impulses). Balls that lie still sleep: they cost nothing until something comes near.
 * Field numbers: Competition Manual section 9 (figures 9-7 to 9-12) + the season file of leelening/ftc-sim (MIT licence).
 */
public class Phys {
    public static final double DT = 0.001, G = 9.81, AIR = 1.2, HALF = 1.8288, WALL_H = 0.305;
    public static final double POLLEN_R = 0.0355, NECTAR_R = 0.0455;

    // ======================= balls =======================
    public static final int FREE = 0, HELD = 1, WAITING = 2;       // on the field / in the robot / with the human player
    public static final int YELLOW = 0, RED = 1, BLUE = 2;
    public static class Ball {
        public int id, color, state = FREE;
        public double r, m, x, y, z, vx, vy, vz, wx, wy, wz, qw = 1, qx, qy, qz;
        public double noRobot;                                     // s: does not touch the robot yet (just shot)
        boolean onFloor, onSkin;
        double rollOut, rollDir;                                   // leaving a FLOWER
        // the last shot of this ball (stats)
        public boolean shot; public double shotT, shotDist, shotTps, inT;
        double px, py, pz;                                         // one step ago
        boolean asleep, up; double quiet, lx = 1e9, ly, lz; int was; final Ball[] near = new Ball[80]; int nNear; Box[] boxes = new Box[24]; int nBoxes; boolean atWall;      // broad phase: what was near at (lx, ly, lz)
        public void still() { vx = vy = vz = wx = wy = wz = 0; }
        public void at(double a, double b, double c) { x = px = a; y = py = b; z = pz = c; still(); state = FREE; noRobot = 0; shot = false; rollOut = 0; asleep = false; quiet = 0; lx = 1e9; }
    }
    public final List<Ball> balls = new ArrayList<>();

    // ======================= shapes =======================
    /** A box: center, half sizes, turned by the axes u, v, w. frame: -1 field, 0/1 red/blue HIVE, 2 robot. */
    public static class Box {
        public String name, look; public int frame = -1; public boolean hit = true, show = true;
        public double cx, cy, cz, hx, hy, hz, mu = 0.3, e;
        public double[] u = {1, 0, 0}, v = {0, 1, 0}, w = {0, 0, 1};
        double bx, by, bz;                                         // half size of the upright box around it
        Box fin() { bx = Math.abs(u[0]) * hx + Math.abs(v[0]) * hy + Math.abs(w[0]) * hz; by = Math.abs(u[1]) * hx + Math.abs(v[1]) * hy + Math.abs(w[1]) * hz; bz = Math.abs(u[2]) * hx + Math.abs(v[2]) * hy + Math.abs(w[2]) * hz; return this; }
    }
    public final List<Box> all = new ArrayList<>();                // everything, for the picture
    Box[] fieldBoxes, hiveBoxes, robotBoxes;
    /** A FLOWER, manual figure 9-12. Its own frame: +x into the field, 0 = the axis. */
    public static class Flower { public String name; public double x, y, yaw; }
    public final Flower[] flowers = new Flower[4];
    /** Flat plates with a round hole: r of the hole, r outside, z low, z high. Bottom (hole 7.1 cm), middle (hole: my guess, POLLEN fall through, NECTAR stay), top (hole 10.15 cm). */
    static final double[][] PLATES = {{0.0355, 0.066, 0, 0.011}, {0.044, 0.064, 0.101, 0.1085}, {0.05075, 0.066, 0.537, 0.546}};
    /** 4 upright pipes: place, and {r, z low, z high} of the pipe and its two sockets. */
    static final double PIPE_X = 0.0438, PIPE_Y = 0.047; static final double[][] PIPE = {{0.013, 0.108, 0.54}, {0.0165, 0.1085, 0.135}, {0.0165, 0.517, 0.537}};

    double eTile, eHard, eCell, eRib, eBall, cRoll;

    Box box(String name, String look, int frame, double cx, double cy, double cz, double sx, double sy, double sz, double mu) {
        Box b = new Box(); b.name = name; b.look = look; b.frame = frame; b.cx = cx; b.cy = cy; b.cz = cz; b.hx = sx / 2; b.hy = sy / 2; b.hz = sz / 2; b.mu = mu; b.e = eHard; all.add(b); return b.fin(); }
    /** A square bar from a to b. */
    Box bar(String name, String look, double[] a, double[] b, double w) {
        double dx = b[0] - a[0], dy = b[1] - a[1], dz = b[2] - a[2], l = Math.sqrt(dx * dx + dy * dy + dz * dz);
        Box q = box(name, look, -1, (a[0] + b[0]) / 2, (a[1] + b[1]) / 2, (a[2] + b[2]) / 2, w, l, w, 0.3);
        q.v = new double[]{dx / l, dy / l, dz / l}; double uy = -dx * dy / (l * l), uz = -dx * dz / (l * l), ux = 1 - dx * dx / (l * l), n = Math.sqrt(ux * ux + uy * uy + uz * uz);   // u = x axis, made square to the bar (no bar runs along x)
        q.u = new double[]{ux / n, uy / n, uz / n};
        q.w = new double[]{q.u[1] * q.v[2] - q.u[2] * q.v[1], q.u[2] * q.v[0] - q.u[0] * q.v[2], q.u[0] * q.v[1] - q.u[1] * q.v[0]};
        return q.fin(); }

    // CELL shape in the hive frame (origin = pivot, turned by phi about x; +y = far CELL)
    public static final double PIVOT_Z = 1.1165, HIVE_X = 0.32375, C_IN = 0.2393, C_OUT = 0.5451, C_HW = 0.254, C_FLOOR = -0.035, C_WALL = 0.1935, C_PEAK = 0.3555, SHELL = 0.012, RIB = 0.0508, TILT = Math.toRadians(30);

    void buildField() {
        all.clear();
        double t = 0.05, L = 2 * HALF + 2 * t;
        box("wall", "wall", -1, HALF + t / 2, 0, WALL_H / 2, t, L, WALL_H, 0.3); box("wall", "wall", -1, -HALF - t / 2, 0, WALL_H / 2, t, L, WALL_H, 0.3);
        box("wall", "wall", -1, 0, HALF + t / 2, WALL_H / 2, L, t, WALL_H, 0.3); box("wall", "wall", -1, 0, -HALF - t / 2, WALL_H / 2, L, t, WALL_H, 0.3);
        for (int s = -1; s <= 1; s += 2) {                         // the frame: 2 triangles that lean in, manual figure 9-8: 125.65 cm wide and 98.95 cm deep on the floor
            for (int k = -1; k <= 1; k += 2) bar("leg", "frame", new double[]{s * LEG_X, k * LEG_Y, 0.03}, new double[]{s * TOP_X, k * 0.02, TOP_Z}, 0.035);
            box("base", "frame", -1, s * LEG_X, 0, 0.026, 0.026, 2 * LEG_Y + 0.035, 0.05, 0.3);
            box("sign", "sign", -1, 0, s * 0.090, 0.94, 0.66, 0.006, 0.18, 0.25);      // figure 9-10: hangs under the crossbar, one on each side
        }
        box("axle", "frame", -1, 0, 0, PIVOT_Z - 0.035, 2 * TOP_X + 0.03, 0.04, 0.04, 0.25);
        double[][] f = {{-1.7388, -0.6096, 0}, {-0.6096, 1.7388, -Math.PI / 2}, {1.7388, 0.6096, Math.PI}, {0.6096, -1.7388, Math.PI / 2}};
        String[] n = {"flower red", "flower far", "flower blue", "flower audience"};
        for (int i = 0; i < 4; i++) {
            flowers[i] = new Flower(); flowers[i].name = n[i]; flowers[i].x = f[i][0]; flowers[i].y = f[i][1]; flowers[i].yaw = f[i][2];
            for (int k = -1; k <= 1; k += 2) { inFlower(i, "post", -0.046, k * 0.031, 0.056, 0.0254, 0.0254, 0.090, 0); inFlower(i, "backstop", -0.035, k * 0.0443, 0.5745, 0.012, 0.0527, 0.007, -k * Math.toRadians(46.4)); }
            inFlower(i, "backstop", -0.054, 0, 0.5745, 0.012, 0.052, 0.007, 0);
        }
        for (int h = 0; h < 2; h++) for (int side = -1; side <= 1; side += 2) {
            // C_* = the opening = the inside of the ribs. The skins sit in a groove of the ribs, LIP further out: a ball that rolls out must climb over the rib
            double y = side * (C_IN + C_OUT) / 2, dep = C_OUT - C_IN, rise = C_PEAK - C_WALL, sl = Math.hypot(C_HW, rise), lip = P.CELL_LIP;
            box("cell floor", "cell", h, 0, y, C_FLOOR - lip - SHELL / 2, 2 * C_HW + 2 * SHELL, dep, SHELL, 0.25);
            for (int sx = -1; sx <= 1; sx += 2) {
                box("cell side", "cell", h, sx * (C_HW + lip + SHELL / 2), y, C_FLOOR + C_WALL / 2, SHELL, dep, C_WALL, 0.25);
                double nx = sx * rise / sl, nz = C_HW / sl;
                Box r = box("cell roof", "cell", h, sx * C_HW / 2 + nx * (lip + SHELL / 2), y, C_FLOOR + (C_WALL + C_PEAK) / 2 + nz * (lip + SHELL / 2), sl + SHELL, dep, SHELL, 0.25);
                r.u = new double[]{nz, 0, -nx}; r.w = new double[]{nx, 0, nz}; r.fin();
                if (lip > 0) rib(box("cell rib", "rib", h, sx * (C_HW + lip / 2 + 0.002), side * (C_OUT - RIB / 2), C_FLOOR + C_WALL / 2, lip + 0.004, RIB, C_WALL, P.MU_CELL));
            }
            if (lip > 0) rib(box("cell rib", "rib", h, 0, side * (C_OUT - RIB / 2), C_FLOOR - lip / 2 - 0.002, 2 * C_HW, RIB, lip + 0.004, P.MU_CELL));
            Box in = box("cell back", "cellback", h, 0, side * (C_IN - SHELL / 2), C_FLOOR + C_PEAK / 2, 2 * C_HW + 2 * SHELL, SHELL, C_PEAK + SHELL, 0.25); in.show = false;
        }
        for (int h = 0; h < 2; h++) box("arm", "alu", h, 0, 0, C_FLOOR - SHELL - 0.015, 0.05, 2 * C_OUT, 0.03, 0.25);
        // robot (frame: Pinpoint point = middle of the rear axle, +x front, +y left)
        double x0 = -P.REAR, x1 = P.LENGTH - P.REAR, mw = Math.max(0.03, P.TRACK / 2 - 0.05), wm = P.WIDTH / 2 - mw;   // mw = half of the free width inside
        double bx = P.ROLLER_X - 0.062, thin = 0.010;
        for (int s = -1; s <= 1; s += 2) {                         // photos of 29 Dec: in front of the roller there are only two thin side plates, round at the end. They scoop a ball in, so for the balls they end at the roller
            box("module", "panel", 2, (x0 + bx) / 2, s * (mw + wm / 2), 0.111, bx - x0, wm, 0.198, 0.3);
            box("plate", "panel", 2, (bx + P.ROLLER_X) / 2, s * (P.WIDTH / 2 - thin / 2), 0.111, P.ROLLER_X - bx, thin, 0.198, 0.3);
            box("plate end", "panel", 2, (P.ROLLER_X + x1) / 2, s * (P.WIDTH / 2 - thin / 2), 0.111, x1 - P.ROLLER_X, thin, 0.198, 0.3).hit = false; }
        belly = box("belly", "belly", 2, (x0 + bx) / 2, 0, 0.115, bx - x0, 2 * mw, 0.19, 0.3);
        box("deck", "deck", 2, 0.09, 0, 0.225, 0.30, 0.40, 0.03, 0.2);
        box("intake beam", "beam", 2, P.ROLLER_X + 0.012, 0, 0.185, 0.05, 2 * mw, 0.045, 0.3);
        turretBox = box("turret", "turret", 2, P.PIVOT_FWD, 0, 0.335, 0.19, 0.19, 0.19, 0.2);
        List<Box> a = new ArrayList<>(), b = new ArrayList<>(), c = new ArrayList<>();
        for (Box q : all) if (q.hit) (q.frame < 0 ? a : q.frame < 2 ? b : c).add(q);
        fieldBoxes = a.toArray(new Box[0]); hiveBoxes = b.toArray(new Box[0]); robotBoxes = c.toArray(new Box[0]);
        for (Box q : fieldBoxes) if (q.name.equals("wall")) q.e = eHard * 0.9;
        for (Box q : hiveBoxes) if (q.look.startsWith("cell")) { q.e = eCell; q.mu = P.MU_CELL; }
    }
    private void rib(Box b) { b.show = false; b.e = eRib; }
    Box belly, turretBox;
    static final double AXLE_R = 0.004;                             // 8 mm hex
    static final double LEG_X = 0.615, LEG_Y = 0.480, TOP_X = 0.27, TOP_Z = 1.10;    // figure 9-8 / 9-10; TOP_X is read off the drawing
    /** A box in the frame of FLOWER i, turned by a. Collides only: the page draws the FLOWER itself. */
    private void inFlower(int i, String name, double x, double y, double z, double sx, double sy, double sz, double a) {
        Flower f = flowers[i]; double c = Math.cos(f.yaw), s = Math.sin(f.yaw), c2 = Math.cos(f.yaw + a), s2 = Math.sin(f.yaw + a);
        Box b = box(name, "flower", -1, f.x + x * c - y * s, f.y + x * s + y * c, z, sx, sy, sz, 0.3); b.u = new double[]{c2, s2, 0}; b.v = new double[]{-s2, c2, 0}; b.show = false; b.fin(); }

    // ======================= hives =======================
    public final double[] phi = new double[2], phiV = new double[2];       // 0 = red, 1 = blue. < 0: audience CELL up, > 0: far CELL up
    public final int[] up = new int[2], tips = new int[2];
    /** Mass, how far its middle is above the pivot (sets the balls needed to tip, see Check), damper, inertia. */
    static final double H_M = 2.5; static double H_DAMP = 0.35, H_I = 0.4;
    public static double H_COM = 0.0372;

    // ======================= robot body =======================
    public double rx, ry, rh, rvx, rvy, rw;                        // Pinpoint point (rear axle middle), speed OF THE CENTER OF MASS, turn rate
    double accX;                                                   // forward acceleration, smoothed (weight shift)
    public double wL, wR, angL, angR;                              // wheel speeds rad/s, wheel angles (picture)
    public double pwrL, pwrR, vbat = 12.8; public boolean brakeL = true, brakeR = true;
    public double ampsL, ampsR, slip;
    final double[] extF = new double[3];                           // push on the robot from jammed balls: fx, fy, torque
    public double bumps;                                           // strongest hit this step (sound)
    double iz, jW, ke, kt, ohm, rollRes = 0.02, gearFr, drag, scrub, spin;   // wheels sinking into the foam (part of the weight); gears: dry friction (part of the stall torque), drag that grows with speed (N m s); what fights a turn: dry (N m), growing with the turn rate (N m s)
    double side = P.MU_OMNI_SIDE, grip = P.MU_GRIP, creep = P.SLIP_SIDE, pull = P.DRIVE_PULL;       // see robot.properties
    double stick = P.DRIVE_STICK;                                  // break-away friction, part of the stall torque
    boolean noWalls; public double topSpeed, topTurn; public String driveNote = "", driveBad = "";

    public void setup() {
        H_I = P.HIVE_I; H_DAMP = P.HIVE_DAMP;
        eTile = P.bounce(P.BOUNCE_TILE_CM); eHard = P.bounce(P.BOUNCE_HARD_CM); eCell = P.bounce(P.BOUNCE_CELL_CM); eRib = eCell; eBall = P.bounce(P.BOUNCE_BALL_CM);
        cRoll = 1.0 / (2 * G * Math.max(0.1, P.ROLL_M));           // v^2 = 2 c g s with v = 1
        motor(P.DRIVE_EFF); gearFr = P.DRIVE_FRIC; stick = P.DRIVE_STICK; side = P.MU_OMNI_SIDE; grip = P.MU_GRIP; creep = P.SLIP_SIDE; pull = P.DRIVE_PULL; solveDrive();
        buildField();
    }
    double eff;
    void motor(double e) {
        eff = e; iz = P.MASS * (P.LENGTH * P.LENGTH + P.WIDTH * P.WIDTH) / 12;
        ohm = 12 / P.DRIVE_STALL_A; ke = 12 * 0.97 / (P.DRIVE_RPM * 2 * Math.PI / 60); kt = P.DRIVE_STALL_NM / P.DRIVE_STALL_A;
        jW = 0.0024;                                               // rotor x gear^2 + 2 wheels + shaft, one side
    }

    // ---- the drive must be as fast as the real robot: DRIVE_T and TURN_T come from a stopwatch (or a match log), drag and spin follow from them ----
    private static double[] solved = {}; static final double TILES4 = 2.4384;
    private void solveDrive() {
        double[] key = {P.MASS, P.LENGTH, P.WIDTH, P.DRIVE_RPM, P.DRIVE_STALL_NM, P.DRIVE_STALL_A, P.DRIVE_EFF, P.DRIVE_FRIC, P.WHEEL_D, P.TRACK, P.WHEELBASE, P.CG_X, P.CG_H, P.MU_GRIP, P.MU_OMNI, P.DRIVE_STICK, P.MU_OMNI_SIDE, P.SLIP_SIDE, P.DRIVE_PULL, P.VOC, P.RBAT, P.DRIVE_T, P.TURN_T, P.TURN_SCRUB};
        if (solved.length > 0 && Arrays.equals(key, Arrays.copyOf(solved, key.length))) { int n = key.length; scrub = P.TURN_SCRUB; drag = solved[n]; spin = solved[n + 1]; topSpeed = solved[n + 2]; topTurn = solved[n + 3]; note(solved[n + 4], solved[n + 5]); return; }
        Phys q = new Phys(); q.motor(eff); q.gearFr = gearFr; q.noWalls = true; q.side = side; q.grip = grip; q.creep = creep; q.pull = pull;
        double lo = 0, hi = 0.5; for (int i = 0; i < 18; i++) { q.drag = (lo + hi) / 2; if (q.time(false) < P.DRIVE_T) lo = q.drag; else hi = q.drag; } q.drag = drag = lo < 1e-4 ? 0 : (lo + hi) / 2;
        q.scrub = scrub = P.TURN_SCRUB; lo = 0; hi = 12; for (int i = 0; i < 18; i++) { q.spin = (lo + hi) / 2; if (q.time(true) < P.TURN_T) lo = q.spin; else hi = q.spin; } q.spin = spin = lo < 1e-3 ? 0 : (lo + hi) / 2;
        double a = q.time(false), b = q.time(true); q.pwrL = q.pwrR = 1; q.rest(); for (int i = 0; i < 6000; i++) q.lap(); topSpeed = Math.hypot(q.rvx, q.rvy); q.rest(); q.pwrL = -1; q.pwrR = 1; for (int i = 0; i < 4000; i++) q.lap(); topTurn = Math.toDegrees(Math.abs(q.rw));
        solved = Arrays.copyOf(key, key.length + 6); int n = key.length; solved[n] = drag; solved[n + 1] = spin; solved[n + 2] = topSpeed; solved[n + 3] = topTurn; solved[n + 4] = a; solved[n + 5] = b; note(a, b);
    }
    private void note(double a, double b) {
        driveNote = String.format(Locale.US, "4 tiles in %.2f s, 5 turns in %.1f s, top speed %.2f m/s, %.0f deg/s", a, b, topSpeed, topTurn);
        driveBad = (Math.abs(a - P.DRIVE_T) > 0.06 ? String.format(Locale.US, "DRIVE_T: this motor and weight need %.2f s for 4 tiles. ", a) : "") + (Math.abs(b - P.TURN_T) > 0.25 ? String.format(Locale.US, "TURN_T: this motor and weight need %.1f s for 5 turns. ", b) : "");
    }
    void rest() { rx = ry = rh = rvx = rvy = rw = wL = wR = accX = 0; Arrays.fill(jl, 0); Arrays.fill(jt, 0); brakeL = brakeR = true; vbat = 12.4; }
    /** 1 ms of the robot alone, on an endless floor, with the battery sag of its own drive motors. */
    void lap() { vbat = 12.5 - P.RBAT * (1.2 + Math.max(0, ampsL * pwrL) + Math.max(0, ampsR * pwrR)); robotStep(); }
    void alone() { robotStep(); }
    /** Seconds for 4 tiles from a stop, or for 5 turns on the spot, at full stick. */
    double time(boolean turn) {
        rest(); pwrL = turn ? -1 : 1; pwrR = 1; double a = 0;
        for (int i = 1; i < 30000; i++) { lap(); if (turn) a += Math.abs(rw) * DT; if (turn ? a >= 10 * Math.PI : Math.hypot(rx, ry) >= TILES4) return i * DT; }
        return 30;
    }

    // ======================= one step =======================
    public double t;
    public void step() {
        robotStep();
        hiveForces();
        nearby();
        ballForces();
        nc = 0;
        contacts();
        hits();
        solve();
        move();
        t += DT;
    }

    // ---- robot: motors -> wheels -> grip -> body ----
    private final double[] jl = new double[4], jt = new double[4], wx = new double[4], wy = new double[4], wn = new double[4];
    private void robotStep() {
        double c = Math.cos(rh), s = Math.sin(rh), m = P.MASS, h = DT, rad = P.WHEEL_D / 2;
        // motors (implicit: stable at any gain)
        for (int k = 0; k < 2; k++) {
            double p = k == 0 ? pwrL : pwrR, w = k == 0 ? wL : wR; boolean br = k == 0 ? brakeL : brakeR;
            double v = p * vbat, i = 0;
            if (p != 0 || br) { double a = kt * eff * (k == 0 ? 1 - pull : 1 + pull) / ohm; double wn1 = (w + h / jW * a * v) / (1 + h / jW * a * ke); i = (v - ke * wn1) / ohm; w = wn1; }
            w /= 1 + drag / jW * h; double fr = (gearFr + Math.max(0.25 * gearFr, stick - gearFr) * Math.exp(-Math.abs(w) / 0.6)) * P.DRIVE_STALL_NM / jW * h; w = Math.abs(w) <= fr ? 0 : w - Math.copySign(fr, w);      // gears: they stick more when they stand still
            if (k == 0) { wL = w; ampsL = i; } else { wR = w; ampsR = i; }
        }
        rvx += extF[0] / m * h; rvy += extF[1] / m * h; rw += extF[2] / iz * h; extF[0] = extF[1] = extF[2] = 0;
        double vfx = rvx * c + rvy * s;
        // weight on the wheels, moved back when it accelerates
        double front = m * G * P.CG_X / P.WHEELBASE - m * accX * P.CG_H / P.WHEELBASE; front = Math.max(0, Math.min(m * G, front));
        double rear = m * G - front;
        for (int i = 0; i < 4; i++) { wx[i] = (i < 2 ? 0 : P.WHEELBASE) - P.CG_X; wy[i] = (i % 2 == 0 ? 1 : -1) * P.TRACK / 2; wn[i] = (i < 2 ? rear : front) / 2; }
        double maxSlip = 0;
        double fxB = rvx * c + rvy * s, fyB = -rvx * s + rvy * c, w = rw;                                  // body frame
        for (int i = 0; i < 4; i++) {                              // start from the forces of the last step: converges much better
            fxB += jl[i] / m; fyB += jt[i] / m; w += (-wy[i] * jl[i] + wx[i] * jt[i]) / iz; if (i % 2 == 0) wL -= jl[i] * rad / jW; else wR -= jl[i] * rad / jW; }
        for (int it = 0; it < 12; it++) { double most = 0; for (int i = 0; i < 4; i++) {
            double ww = i % 2 == 0 ? wL : wR, vl = fxB - w * wy[i] - ww * rad, vt = fyB + w * wx[i];
            double kl = 1 / m + wy[i] * wy[i] / iz + rad * rad / jW, kt2 = 1 / m + wx[i] * wx[i] / iz;
            double oL = jl[i], oT = jt[i], nL = oL - vl / kl, nT = oT - vt / kt2;
            // a rolling wheel does not hold the side like a rail: it creeps, more with more slip angle (SLIP_SIDE = the slip where all of the grip is used)
            double lim = (i < 2 ? grip : P.MU_OMNI) * wn[i] * h, g = Math.min(1, Math.abs(vt) / (creep * (Math.abs(ww) * rad + 0.02))), lt; nL = clamp(nL, lim);
            if (i < 2) lt = g * Math.sqrt(Math.max(0, lim * lim - nL * nL)); else lt = g * side * wn[i] * h; nT = clamp(nT, lt);
            jl[i] = nL; jt[i] = nT; double dl = nL - oL, dt = nT - oT; most = Math.max(most, Math.abs(dl) + Math.abs(dt));
            fxB += dl / m; fyB += dt / m; w += (-wy[i] * dl + wx[i] * dt) / iz;
            if (i % 2 == 0) wL -= dl * rad / jW; else wR -= dl * rad / jW;
        } if (most < 1e-10) break; }
        for (int i = 0; i < 4; i++) maxSlip = Math.max(maxSlip, Math.abs(fxB - w * wy[i] - (i % 2 == 0 ? wL : wR) * rad));
        slip = maxSlip;
        double roll = rollRes * G * h; fxB = Math.abs(fxB) <= roll ? 0 : fxB - Math.copySign(roll, fxB);
        w /= 1 + spin / iz * h; double sc = scrub / iz * h; w = Math.abs(w) <= sc ? 0 : w - Math.copySign(sc, w);
        accX += ((fxB - vfx) / h - accX) * 0.02;
        rvx = fxB * c - fyB * s; rvy = fxB * s + fyB * c; rw = w;
        if (!noWalls) robotWalls(c, s);
        // move the center of mass, then find the rear axle point again
        double gx = rx + P.CG_X * c + rvx * h, gy = ry + P.CG_X * s + rvy * h;
        rh = Math.atan2(Math.sin(rh + rw * h), Math.cos(rh + rw * h));
        rx = gx - P.CG_X * Math.cos(rh); ry = gy - P.CG_X * Math.sin(rh);
        angL += wL * h; angR += wR * h;
    }
    static double clamp(double v, double l) { return v > l ? l : v < -l ? -l : v; }

    // ---- robot against walls, A-frames, FLOWERS ----
    /** Things that stop the robot, as upright boxes: x, y, half x, half y, height (m). The legs lean: one piece for every 7 cm of height. */
    private static final double[][] STOPS = stops();
    private static double[][] stops() {
        List<double[]> l = new ArrayList<>(); double[][] f = {{-1.7388, -0.6096, 0.061, 0.074}, {-0.6096, 1.7388, 0.074, 0.061}, {1.7388, 0.6096, 0.061, 0.074}, {0.6096, -1.7388, 0.074, 0.061}};
        for (double[] q : f) l.add(new double[]{q[0], q[1], q[2], q[3], 0.05});
        for (int s = -1; s <= 1; s += 2) { l.add(new double[]{s * LEG_X, 0, 0.013, LEG_Y + 0.017, 0.03});
            for (double z = 0.07; z < 0.45; z += 0.07) for (int k = -1; k <= 1; k += 2) { double u = (z - 0.03) / (TOP_Z - 0.03); l.add(new double[]{s * (LEG_X + u * (TOP_X - LEG_X)), k * (LEG_Y + u * (0.02 - LEG_Y)), 0.018, 0.018, z}); } }
        return l.toArray(new double[0][]);
    }
    private double[][] parts() {                                   // robot outline from above: x low, x high, y low, y high, up to which height, from which height
        double x0 = -P.REAR, x1 = P.LENGTH - P.REAR, mw = P.TRACK / 2 - 0.05;
        double t = 0.095, xm = Math.min(x1, P.ROLLER_X - 0.06), in = P.WIDTH / 2 - 0.010;     // photos of 29 Dec: in front of the roller there are only two thin side plates
        return new double[][]{{x0, xm, mw, P.WIDTH / 2, 0.21, 0}, {x0, xm, -P.WIDTH / 2, -mw, 0.21, 0}, {xm, x1, in, P.WIDTH / 2, 0.21, 0}, {xm, x1, -P.WIDTH / 2, -in, 0.21, 0}, {x0, Math.max(x1 - 0.02, P.ROLLER_X), -mw, mw, 0.24, 0}, {P.PIVOT_FWD - t, P.PIVOT_FWD + t, -t, t, 0.43, 0.24}};
    }
    private double[][] partsC; private double far; private int nStop; private final double[][] near = new double[STOPS.length][]; private final double[] ov = new double[4];
    private void robotWalls(double c, double s) {
        if (partsC == null) { partsC = parts(); far = 0; for (double[] q : partsC) far = Math.max(far, Math.hypot(Math.max(Math.abs(q[0]), q[1]), Math.max(Math.abs(q[2]), q[3]))); far += 0.005; }
        boolean wall = Math.abs(rx) > HALF - far || Math.abs(ry) > HALF - far; nStop = 0; for (double[] o : STOPS) if (Math.abs(rx - o[0]) < far + o[2] && Math.abs(ry - o[1]) < far + o[3]) near[nStop++] = o;
        if (!wall && nStop == 0) return;
        for (int it = 0; it < 3; it++) for (double[] q : partsC) {
            if (wall) for (int k = 0; k < 4; k++) {                // corners against the 4 walls
                double lx = q[k < 2 ? 0 : 1], ly = q[2 + k % 2], X = rx + lx * c - ly * s, Y = ry + lx * s + ly * c;
                if (X > HALF) hitRobot(X, Y, -1, 0, X - HALF, it); if (X < -HALF) hitRobot(X, Y, 1, 0, -HALF - X, it);
                if (Y > HALF) hitRobot(X, Y, 0, -1, Y - HALF, it); if (Y < -HALF) hitRobot(X, Y, 0, 1, -HALF - Y, it);
            }
            for (int k = 0; k < nStop; k++) if (near[k][4] <= q[4] && near[k][4] >= q[5]) boxBox(q, near[k], c, s, it);
        }
    }
    /** Two boxes from above (separating axes). The contact points are the corners that are inside the other box. */
    private void boxBox(double[] q, double[] o, double c, double s, int it) {
        double qx = (q[0] + q[1]) / 2, qy = (q[2] + q[3]) / 2, hx = (q[1] - q[0]) / 2, hy = (q[3] - q[2]) / 2;
        double X = rx + qx * c - qy * s, Y = ry + qx * s + qy * c, dx = X - o[0], dy = Y - o[1];
        double ac = Math.abs(c), as = Math.abs(s);
        if (Math.abs(dx) > hx + hy + o[2] || Math.abs(dy) > hx + hy + o[3]) return;
        ov[0] = hx * ac + hy * as + o[2] - Math.abs(dx); ov[1] = hx * as + hy * ac + o[3] - Math.abs(dy); ov[2] = o[2] * ac + o[3] * as + hx - Math.abs(dx * c + dy * s); ov[3] = o[2] * as + o[3] * ac + hy - Math.abs(-dx * s + dy * c);
        int b = 0; for (int i = 0; i < 4; i++) { if (ov[i] <= 0) return; if (ov[i] < ov[b] - 1e-6) b = i; }
        double nx = b == 0 ? Math.signum(dx) : b == 1 ? 0 : b == 2 ? c * Math.signum(dx * c + dy * s) : -s * Math.signum(-dx * s + dy * c);
        double ny = b == 0 ? 0 : b == 1 ? Math.signum(dy) : b == 2 ? s * Math.signum(dx * c + dy * s) : c * Math.signum(-dx * s + dy * c);
        boolean any = false;
        for (int k = 0; k < 4; k++) {                              // robot corners inside the stop
            double lx = q[k < 2 ? 0 : 1], ly = q[2 + k % 2], cx = rx + lx * c - ly * s, cy = ry + lx * s + ly * c;
            if (Math.abs(cx - o[0]) <= o[2] + 1e-4 && Math.abs(cy - o[1]) <= o[3] + 1e-4) { hitRobot(cx, cy, nx, ny, ov[b], it); any = true; }
        }
        for (int k = 0; k < 4; k++) {                              // stop corners inside the robot
            double cx = o[0] + (k < 2 ? -1 : 1) * o[2], cy = o[1] + (k % 2 == 0 ? -1 : 1) * o[3], ax = cx - rx, ay = cy - ry, lx = ax * c + ay * s, ly = -ax * s + ay * c;
            if (lx >= q[0] - 1e-4 && lx <= q[1] + 1e-4 && ly >= q[2] - 1e-4 && ly <= q[3] + 1e-4) { hitRobot(cx, cy, nx, ny, ov[b], it); any = true; }
        }
        if (!any) hitRobot(o[0] + clamp(dx, o[2]), o[1] + clamp(dy, o[3]), nx, ny, ov[b], it);
    }
    private void hitRobot(double X, double Y, double nx, double ny, double depth, int it) {
        double c = Math.cos(rh), s = Math.sin(rh), ax = X - (rx + P.CG_X * c), ay = Y - (ry + P.CG_X * s);
        double vx = rvx - rw * ay, vy = rvy + rw * ax, vn = vx * nx + vy * ny, rn = ax * ny - ay * nx;
        double j = 0, k = 1 / P.MASS + rn * rn / iz;
        if (vn < 0) {
            if (it == 0) bumps = Math.max(bumps, -vn);
            j = -(vn < -0.3 ? 1.15 : 1) * vn / k; rvx += j * nx / P.MASS; rvy += j * ny / P.MASS; rw += rn * j / iz;
            double tx = -ny, ty = nx, vt = (rvx - rw * ay) * tx + (rvy + rw * ax) * ty, rt = ax * ty - ay * tx, jt = clamp(-vt / (1 / P.MASS + rt * rt / iz), 0.25 * j);
            rvx += jt * tx / P.MASS; rvy += jt * ty / P.MASS; rw += rt * jt / iz;
        }
        if (it == 0) { double push = 0.2 * Math.max(0, depth - 0.0005); rx += nx * push; ry += ny * push; }
    }

    // ---- hives ----
    /** How strongly the HIVE holds its side, 1 = as heavy as in the Field Setup Guide (8 POLLEN). New after every TIP: friction and the way it lands are never the same. */
    public final double[] hold = {1, 1};
    /** Balls that hit it hard shake it: for a moment it holds less (TIP_KICK, part of the hold per N s). 0.4 s later it is quiet again. */
    final double[] shake = new double[2];
    private void newHold(int h) { hold[h] = P.TIP_POLLEN / 8 * (1 + P.TIP_SPREAD * Math.max(-2, Math.min(2, rnd.nextGaussian()))); }
    private void hiveForces() {
        for (int h = 0; h < 2; h++) { shake[h] *= 1 - DT / 0.4; phiV[h] = (phiV[h] + DT * H_M * G * H_COM * hold[h] * (1 - Math.min(0.25, shake[h])) * Math.sin(phi[h]) / H_I) / (1 + DT * H_DAMP / H_I); }
    }

    // ---- balls ----
    private void ballForces() {
        for (Ball b : balls) {
            if (b.state != FREE || b.asleep) continue;
            b.px = b.x; b.py = b.y; b.pz = b.z;
            double v = Math.sqrt(b.vx * b.vx + b.vy * b.vy + b.vz * b.vz), k = 0.5 * AIR * Math.PI * b.r * b.r / b.m * v;
            double ax = -k * P.DRAG_CD * b.vx, ay = -k * P.DRAG_CD * b.vy, az = -G - k * P.DRAG_CD * b.vz;
            double w = Math.sqrt(b.wx * b.wx + b.wy * b.wy + b.wz * b.wz);
            if (v > 0.5 && w > 5 && !b.onFloor) {                  // lift: across the flight, toward where the front side turns
                double cl = P.LIFT_CL * Math.min(1, w * b.r / v), q = k * cl / w;
                ax += q * (b.wy * b.vz - b.wz * b.vy); ay += q * (b.wz * b.vx - b.wx * b.vz); az += q * (b.wx * b.vy - b.wy * b.vx);
            }
            b.vx += ax * DT; b.vy += ay * DT; b.vz += az * DT;
            if (b.noRobot > 0) b.noRobot -= DT;
            b.onFloor = b.onSkin = false;
        }
    }

    // ---- contacts ----
    static final int MAXC = 2000;
    private int nc;
    private final Ball[] ca = new Ball[MAXC], cb = new Ball[MAXC];
    private final int[] cf = new int[MAXC];                        // -1 field, 0/1 HIVE, 2 robot, 3 ball
    private final double[] nx = new double[MAXC], ny = new double[MAXC], nz = new double[MAXC], dep = new double[MAXC], mu = new double[MAXC], en = new double[MAXC], mn = new double[MAXC], mt = new double[MAXC],
            jn = new double[MAXC], jx = new double[MAXC], jy = new double[MAXC], jz = new double[MAXC], X = new double[MAXC], Y = new double[MAXC], Z = new double[MAXC];
    private final double[] pv = new double[3];

    /** Speed of the thing the ball touches, at the contact point. */
    private void bodyV(int i) {
        int f = cf[i];
        if (f == 0 || f == 1) { double w = phiV[f]; pv[0] = 0; pv[1] = -w * (Z[i] - PIVOT_Z); pv[2] = w * Y[i]; }
        else if (f == 2) { double ax = X[i] - rx - P.CG_X * Math.cos(rh), ay = Y[i] - ry - P.CG_X * Math.sin(rh); pv[0] = rvx - rw * ay; pv[1] = rvy + rw * ax; pv[2] = 0; }
        else if (f == 3) { Ball b = cb[i]; double ax = nx[i] * b.r, ay = ny[i] * b.r, az = nz[i] * b.r;
            pv[0] = b.vx + b.wy * az - b.wz * ay; pv[1] = b.vy + b.wz * ax - b.wx * az; pv[2] = b.vz + b.wx * ay - b.wy * ax; }
        else pv[0] = pv[1] = pv[2] = 0;
    }
    private void add(Ball a, Ball b, int f, double x, double y, double z, double d, double m, double e) {
        if (nc >= MAXC) return;
        int i = nc++; ca[i] = a; cb[i] = b; cf[i] = f; nx[i] = x; ny[i] = y; nz[i] = z; dep[i] = d; mu[i] = m; jn[i] = jx[i] = jy[i] = jz[i] = 0;
        X[i] = a.x - x * a.r; Y[i] = a.y - y * a.r; Z[i] = a.z - z * a.r;
        double k = 1 / a.m, kt = 2.5 / a.m;                        // hollow ball: I = 2/3 m r^2
        if (f == 0 || f == 1) { double l = Y[i] * z - (Z[i] - PIVOT_Z) * y; k += l * l / H_I; double q = Y[i] * Y[i] + (Z[i] - PIVOT_Z) * (Z[i] - PIVOT_Z); kt += q / H_I; }
        else if (f == 3) { k += 1 / b.m; kt += 2.5 / b.m; }
        mn[i] = 1 / k; mt[i] = 1 / kt;
        en[i] = e;
    }

    // ---- what is near what? Looked up again only after a ball has moved 2 cm ----
    static final double SKIN = 0.04; private int lastN; private final Ball[] todo = new Ball[80];
    private void nearby() {
        boolean again = balls.size() != lastN, all = false; lastN = balls.size();
        for (int i = 0; i < lastN; i++) {
            Ball b = balls.get(i); if (b.state != b.was) { b.was = b.state; again = all = true; } if (b.state != FREE || b.asleep) continue;
            double dx = b.x - b.lx, dy = b.y - b.ly, dz = b.z - b.lz; if (dx * dx + dy * dy + dz * dz > SKIN * SKIN / 4) { again = true; lookAround(b); }
        }
        if (again) for (int i = 0; i < lastN; i++) {
            Ball b = balls.get(i); b.nNear = 0; if (all) wake(b); if (b.state != FREE) continue;
            for (int k = i + 1; k < lastN; k++) { Ball o = balls.get(k); if (o.state != FREE) continue; double R = b.r + o.r + SKIN, dx = b.lx - o.lx; if (dx > R || dx < -R) continue; double dy = b.ly - o.ly; if (dy > R || dy < -R) continue; double dz = b.lz - o.lz; if (dx * dx + dy * dy + dz * dz < R * R && b.nNear < 80) b.near[b.nNear++] = o; }
        }
        // sleep and wake: a pile falls asleep together (all of it quiet for 0.3 s) and wakes up together (something awake, or the robot, comes near)
        boolean tired = false;
        for (int i = 0; i < lastN; i++) { Ball b = balls.get(i); if (b.state != FREE) continue; double ax = b.x - rx, ay = b.y - ry; if (ax * ax + ay * ay < 0.3) { wake(b); b.quiet = 0; } b.up = !b.asleep && b.quiet <= 0.3; tired |= !b.asleep && !b.up; }
        for (boolean more = true; more; ) { more = false; for (int i = 0; i < lastN; i++) { Ball b = balls.get(i); if (b.state == FREE) for (int k = 0; k < b.nNear; k++) { Ball o = b.near[k]; if (b.up != o.up) { b.up = o.up = more = true; wake(b); wake(o); } } } }
        if (tired) for (int i = 0; i < lastN; i++) { Ball b = balls.get(i); if (b.state == FREE && !b.up && !b.asleep) { b.asleep = true; b.vx = b.vy = b.vz = b.wx = b.wy = b.wz = 0; } }
    }
    private static void wake(Ball b) { if (b.asleep) { b.asleep = false; b.quiet = 0; } }
    /** The field boxes this ball could touch before it is looked up again. */
    private void lookAround(Ball b) {
        b.lx = b.x; b.ly = b.y; b.lz = b.z; b.nBoxes = 0; double R = b.r + SKIN;
        for (Box q : fieldBoxes) if (Math.abs(b.x - q.cx) < q.bx + R && Math.abs(b.y - q.cy) < q.by + R && Math.abs(b.z - q.cz) < q.bz + R && b.nBoxes < 24) b.boxes[b.nBoxes++] = q;
        b.atWall = Math.abs(b.x) > 1.5 || Math.abs(b.y) > 1.5; }

    /** Ball against a box. Position (x, y, z) and the result are in the frame of the box list. out: normal, depth. */
    private final double[] hit = new double[4];
    private boolean ballBox(Box q, double x, double y, double z, double r) {
        double dx = x - q.cx, dy = y - q.cy, dz = z - q.cz;
        if (Math.abs(dx) > q.bx + r || Math.abs(dy) > q.by + r || Math.abs(dz) > q.bz + r) return false;
        double a = dx * q.u[0] + dy * q.u[1] + dz * q.u[2], b = dx * q.v[0] + dy * q.v[1] + dz * q.v[2], c = dx * q.w[0] + dy * q.w[1] + dz * q.w[2];
        double ka = clamp(a, q.hx), kb = clamp(b, q.hy), kc = clamp(c, q.hz), na = a - ka, nb = b - kb, n2 = c - kc, d2 = na * na + nb * nb + n2 * n2;
        if (d2 >= r * r) return false;
        double d;
        if (d2 > 1e-12) { d = Math.sqrt(d2); na /= d; nb /= d; n2 /= d; d = r - d; }
        else {                                                     // the middle of the ball is inside the box: out through the nearest side
            double ea = q.hx - Math.abs(a), eb = q.hy - Math.abs(b), ec = q.hz - Math.abs(c); na = nb = n2 = 0;
            if (ea <= eb && ea <= ec) { na = Math.signum(a); d = ea + r; } else if (eb <= ec) { nb = Math.signum(b); d = eb + r; } else { n2 = Math.signum(c); d = ec + r; }
        }
        hit[0] = na * q.u[0] + nb * q.v[0] + n2 * q.w[0]; hit[1] = na * q.u[1] + nb * q.v[1] + n2 * q.w[1]; hit[2] = na * q.u[2] + nb * q.v[2] + n2 * q.w[2]; hit[3] = d;
        return true;
    }

    private void contacts() {
        double cr = Math.cos(rh), sr = Math.sin(rh), c0 = Math.cos(phi[0]), c1 = Math.cos(phi[1]), s0 = Math.sin(phi[0]), s1 = Math.sin(phi[1]);
        int n = balls.size();
        for (int i = 0; i < n; i++) {
            Ball b = balls.get(i); if (b.state != FREE || b.asleep) continue;
            if (b.z < b.r) { add(b, null, -1, 0, 0, 1, b.r - b.z, 0.55, eTile); b.onFloor = true; }
            // the field (balls in the open middle at low height touch nothing: skip fast)
            for (int k = 0; k < b.nBoxes; k++) { Box q = b.boxes[k]; if (ballBox(q, b.x, b.y, b.z, b.r)) add(b, null, -1, hit[0], hit[1], hit[2], hit[3], q.mu, q.e); }
            if (b.atWall) for (Flower f : flowers) flowerContact(b, f);
            // hives, in the hive frame
            if (b.z > 0.6 && Math.abs(b.y) < 0.75 && Math.abs(b.x) < 0.7) for (int h = 0; h < 2; h++) {
                double hx = b.x - (h == 0 ? -HIVE_X : HIVE_X), dz = b.z - PIVOT_Z, c = h == 0 ? c0 : c1, s = h == 0 ? s0 : s1, hy = b.y * c + dz * s, hz = -b.y * s + dz * c;
                if (Math.abs(hx) > 0.35 || Math.abs(hy) > 0.65) continue;
                for (Box q : hiveBoxes) if (q.frame == h && ballBox(q, hx, hy, hz, b.r)) { b.onSkin = true; add(b, null, h, hit[0], hit[1] * c - hit[2] * s, hit[1] * s + hit[2] * c, hit[3], q.mu, Math.abs(hy) > C_OUT && hit[1] * hy > 0.1 * Math.abs(hy) ? eRib : q.e); }   // the rim is the stiff rib
            }
            // robot, in the robot frame
            double ax = b.x - rx, ay = b.y - ry;
            if (b.noRobot <= 0 && b.z < 0.55 && ax * ax + ay * ay < 0.25) {
                double lx = ax * cr + ay * sr, ly = -ax * sr + ay * cr;
                for (Box q : robotBoxes) if (ballBox(q, lx, ly, b.z, b.r)) add(b, null, 2, hit[0] * cr - hit[1] * sr, hit[0] * sr + hit[1] * cr, hit[2], hit[3], q.mu, eHard * 0.8);
                // the steel axle of the roller: the elastics give way, the axle does not. A NECTAR (91 mm) is taller than the axle (85 mm) and stops here
                if ((b.color == YELLOW || P.TAKES_NECTAR <= 0) && Math.abs(ly) < P.TRACK / 2 - 0.05) {
                    double ex = lx - P.ROLLER_X, ez = b.z - P.ROLLER_Z, e = Math.sqrt(ex * ex + ez * ez), pen = b.r + AXLE_R - e;
                    double gap = P.ROLLER_Z - AXLE_R - 2 * b.r, reach = gap < 0 ? Math.sqrt(Math.max(0, (b.r + AXLE_R) * (b.r + AXLE_R) - (P.ROLLER_Z - b.r) * (P.ROLLER_Z - b.r))) : 0;
                    if (gap < 0 && b.z < b.r + 0.02 && ex > -0.06) { if (ex < reach) add(b, null, 2, cr, sr, 0, reach - ex, 0.2, eHard * 0.8); }   // on the floor and too tall: pushed straight ahead (floor + axle would wedge it)
                    else if (pen > 0 && e > 1e-6) add(b, null, 2, ex / e * cr, ex / e * sr, ez / e, pen, 0.2, eHard * 0.8);
                }
            }
            for (int k = 0; k < b.nNear; k++) {
                Ball o = b.near[k]; if (o.asleep) continue;
                double dx = b.x - o.x, R = b.r + o.r; if (dx > R || dx < -R) continue;
                double dy = b.y - o.y; if (dy > R || dy < -R) continue;
                double dz = b.z - o.z, d2 = dx * dx + dy * dy + dz * dz; if (d2 >= R * R || d2 < 1e-12) continue;
                double d = Math.sqrt(d2); add(b, o, 3, dx / d, dy / d, dz / d, R - d, P.MU_BALL, eBall);
            }
        }
    }
    private void flowerContact(Ball b, Flower f) {
        double dx = b.x - f.x, dy = b.y - f.y, d = Math.sqrt(dx * dx + dy * dy);
        if (d > 0.15 || b.z > 0.62) { b.rollOut = 0; return; }
        double ux = d > 1e-9 ? dx / d : 1, uy = d > 1e-9 ? dy / d : 0;
        for (double[] q : PLATES) {
            double a = Math.max(q[0], Math.min(q[1], d)), z = Math.max(q[2], Math.min(q[3], b.z)), na = d - a, n2 = b.z - z, l = Math.sqrt(na * na + n2 * n2);
            if (l < b.r && l > 1e-9) add(b, null, -1, ux * na / l, uy * na / l, n2 / l, b.r - l, 0.2, eHard * 0.6);
        }
        double c = Math.cos(f.yaw), s = Math.sin(f.yaw);
        for (int k = 0; k < 4; k++) {                              // the 4 pipes, open between them
            double px = k < 2 ? -PIPE_X : PIPE_X, py = k % 2 == 0 ? -PIPE_Y : PIPE_Y, ex = b.x - f.x - px * c + py * s, ey = b.y - f.y - px * s - py * c, e = Math.sqrt(ex * ex + ey * ey); if (e > 0.075 || e < 1e-9) continue;
            for (double[] q : PIPE) { double z = Math.max(q[1], Math.min(q[2], b.z)), na = Math.max(0, e - q[0]), n2 = b.z - z, l = Math.sqrt(na * na + n2 * n2); if (l < b.r && l > 1e-9) add(b, null, -1, ex / e * na / l, ey / e * na / l, n2 / l, b.r - l, 0.25, eHard * 0.7); }
        }
        // a real ball is not quite round: when the stack drops, the lowest one rolls out of the front (manual 9.7 / 9.8)
        if (d < 0.04 && b.z < 0.06 && b.vz < -0.25 && b.rollOut <= 0) { b.rollOut = 0.5; b.rollDir = f.yaw + (rnd.nextDouble() - 0.5) * 2; }
        if (b.rollOut > 0) { b.rollOut -= DT; double cx = Math.cos(b.rollDir), cy = Math.sin(b.rollDir), al = b.vx * cx + b.vy * cy; if (al < 0.5) { b.vx += (0.5 - al) * cx; b.vy += (0.5 - al) * cy; } }
    }
    public Random rnd = new Random(1);

    static final double SLOW = 0.1;                                // m/s: a slower hit does not bounce
    /** The hits of this millisecond, one contact after the other, each with its own loss of speed, until nothing comes together any more. A real pile works like that:
     *  the first ball stops, the one behind it runs into the skin, comes back slower and meets the first one again. (Solved all at once, the pile would act as one hard block.) */
    private void hits() {
        for (int it = 0; it < 24; it++) { boolean any = false;
            for (int k = 0; k < nc; k++) { int i = (it & 1) == 0 ? k : nc - 1 - k; Ball a = ca[i]; double x = nx[i], y = ny[i], z = nz[i]; bodyV(i);
                double vn = (a.vx - pv[0]) * x + (a.vy - pv[1]) * y + (a.vz - pv[2]) * z; if (vn >= -SLOW) continue; any = true;
                double ax = -x * a.r, ay = -y * a.r, az = -z * a.r, j = -(1 + en[i] * (1 - SLOW * SLOW / (vn * vn))) * vn * mn[i];
                double tx = a.vx + a.wy * az - a.wz * ay - pv[0] - vn * x, ty = a.vy + a.wz * ax - a.wx * az - pv[1] - vn * y, tz = a.vz + a.wx * ay - a.wy * ax - pv[2] - vn * z, l = Math.sqrt(tx * tx + ty * ty + tz * tz), f = l < 1e-12 ? 0 : -Math.min(mt[i], mu[i] * j / l);
                if (cf[i] == 0 || cf[i] == 1) shake[cf[i]] += P.TIP_KICK * j; give(i, j * x + f * tx, j * y + f * ty, j * z + f * tz, ax, ay, az); }
            if (!any) return; }
    }
    private void give(int i, double px, double py, double pz, double ax, double ay, double az) {
        push(ca[i], px, py, pz, ax, ay, az, 1); int f = cf[i];
        if (f == 3) { Ball b = cb[i]; push(b, px, py, pz, nx[i] * b.r, ny[i] * b.r, nz[i] * b.r, -1); }
        else if (f == 0 || f == 1) phiV[f] -= (Y[i] * pz - (Z[i] - PIVOT_Z) * py) / H_I; }

    private void solve() {
        for (int it = 0; it < 10; it++) { double most = 0; for (int i = 0; i < nc; i++) {
            Ball a = ca[i]; double x = nx[i], y = ny[i], z = nz[i]; bodyV(i);
            // speed of the ball's skin at the contact, relative
            double ax = -x * a.r, ay = -y * a.r, az = -z * a.r;
            double ux = a.vx + a.wy * az - a.wz * ay - pv[0], uy = a.vy + a.wz * ax - a.wx * az - pv[1], uz = a.vz + a.wx * ay - a.wy * ax - pv[2];
            double vn = ux * x + uy * y + uz * z, o = jn[i], q = Math.max(0, o - vn * mn[i]), d = q - o; jn[i] = q;
            // friction: stop the sliding, at most mu x the pressing force
            double tx = ux - vn * x, ty = uy - vn * y, tz = uz - vn * z;
            double fx = jx[i] - tx * mt[i], fy = jy[i] - ty * mt[i], fz = jz[i] - tz * mt[i], l = Math.sqrt(fx * fx + fy * fy + fz * fz), lim = mu[i] * q;
            if (l > lim) { double k = l > 1e-15 ? lim / l : 0; fx *= k; fy *= k; fz *= k; }
            double px = d * x + fx - jx[i], py = d * y + fy - jy[i], pz = d * z + fz - jz[i]; jx[i] = fx; jy[i] = fy; jz[i] = fz;
            give(i, px, py, pz, ax, ay, az); most = Math.max(most, Math.abs(px) + Math.abs(py) + Math.abs(pz));
        } if (most < 3e-8) break; }
    }
    private static void push(Ball a, double px, double py, double pz, double ax, double ay, double az, int s) {
        double k = s / a.m, i = s * 1.5 / (a.m * a.r * a.r);
        a.vx += px * k; a.vy += py * k; a.vz += pz * k; a.wx += (ay * pz - az * py) * i; a.wy += (az * px - ax * pz) * i; a.wz += (ax * py - ay * px) * i;
    }

    private void move() {
        for (int i = 0; i < nc; i++) {                             // push out what is still inside (slowly: no fake bounce)
            Ball a = ca[i]; double d = dep[i] - 0.0003; if (d <= 0) continue;
            double k = 0.2 * d;
            if (cf[i] == 3) { Ball b = cb[i]; double s = a.m + b.m, ka = k * b.m / s, kb = k * a.m / s; a.x += nx[i] * ka; a.y += ny[i] * ka; a.z += nz[i] * ka; b.x -= nx[i] * kb; b.y -= ny[i] * kb; b.z -= nz[i] * kb; }
            else {
                a.x += nx[i] * k; a.y += ny[i] * k; a.z += nz[i] * k;
                if (cf[i] == 2 && dep[i] > 0.0015) {               // a ball jammed between the robot and something: it pushes the robot back
                    double f = Math.min(400, 25000 * (dep[i] - 0.0015)), fx = -f * nx[i], fy = -f * ny[i], ax = X[i] - rx - P.CG_X * Math.cos(rh), ay = Y[i] - ry - P.CG_X * Math.sin(rh);
                    extF[0] += fx; extF[1] += fy; extF[2] += ax * fy - ay * fx;
                }
            }
        }
        for (Ball b : balls) {
            if (b.state != FREE || b.asleep) continue;
            if (b.onFloor) {                                       // rolling resistance: the foam takes speed and spin together
                double v = Math.hypot(b.vx, b.vy), d = cRoll * G * DT;
                if (v <= d) { b.vx = b.vy = 0; b.wx = b.wy = 0; } else { double k = 1 - d / v; b.vx *= k; b.vy *= k; b.wx *= k; b.wy *= k; }
                b.wz *= 0.997;
            }
            else if (b.onSkin) { double k = Math.sqrt(b.vx * b.vx + b.vy * b.vy + b.vz * b.vz), d = cRoll * G * DT; k = k <= d ? 0 : 1 - d / k; b.vx *= k; b.vy *= k; b.vz *= k; b.wx *= k; b.wy *= k; b.wz *= k; }      // it rolls on the skins of the CELL no better than on a tile
            b.x += b.vx * DT; b.y += b.vy * DT; b.z += b.vz * DT;
            double w = Math.sqrt(b.wx * b.wx + b.wy * b.wy + b.wz * b.wz);
            if (b.z < 0.6 && b.vx * b.vx + b.vy * b.vy + b.vz * b.vz < 1e-5 && w < 0.05 && b.rollOut <= 0) b.quiet += DT; else b.quiet = 0;      // not in a CELL: there its weight counts
            if (w > 1e-6) {
                double a = w * DT / 2, sn = Math.sin(a) / w, cw = Math.cos(a), x = b.wx * sn, y = b.wy * sn, z = b.wz * sn, qw = b.qw, qx = b.qx, qy = b.qy, qz = b.qz;
                b.qw = cw * qw - x * qx - y * qy - z * qz; b.qx = cw * qx + x * qw + y * qz - z * qy; b.qy = cw * qy - x * qz + y * qw + z * qx; b.qz = cw * qz + x * qy - y * qx + z * qw;
                double l = 1 / Math.sqrt(b.qw * b.qw + b.qx * b.qx + b.qy * b.qy + b.qz * b.qz); b.qw *= l; b.qx *= l; b.qy *= l; b.qz *= l;
            }
        }
        for (int h = 0; h < 2; h++) {
            phi[h] += phiV[h] * DT;
            if (phi[h] > TILT) { phi[h] = TILT; phiV[h] = -0.1 * Math.max(0, phiV[h]); if (Math.abs(phiV[h]) < 0.02) phiV[h] = 0; if (up[h] < 0) { up[h] = 1; tips[h]++; newHold(h); } }
            if (phi[h] < -TILT) { phi[h] = -TILT; phiV[h] = -0.1 * Math.min(0, phiV[h]); if (Math.abs(phiV[h]) < 0.02) phiV[h] = 0; if (up[h] > 0) { up[h] = -1; tips[h]++; newHold(h); } }
        }
    }

    // ======================= questions =======================
    /** Is this point inside a CELL of HIVE h? 0 no, 1 far CELL, -1 audience CELL. */
    public int cellOf(int h, double x, double y, double z) {
        double c = Math.cos(phi[h]), s = Math.sin(phi[h]), dz = z - PIVOT_Z, hy = y * c + dz * s, hz = -y * s + dz * c, hx = Math.abs(x - (h == 0 ? -HIVE_X : HIVE_X)), a = Math.abs(hy);
        if (hx >= C_HW || a <= C_IN || a >= C_OUT || hz <= C_FLOOR || hz >= C_FLOOR + C_WALL + (C_PEAK - C_WALL) * (1 - hx / C_HW)) return 0;
        return hy > 0 ? 1 : -1;
    }
    public int inCell(int h) { int n = 0; for (Ball b : balls) if (b.state == FREE && cellOf(h, b.x, b.y, b.z) == up[h]) n++; return n; }
    /** Middle of the opening of the raised CELL: {y, z}. */
    public static double[] mouth(int up) { double a = C_OUT, z = C_FLOOR + 0.165; return new double[]{up * (a * Math.cos(TILT) - z * Math.sin(TILT)), PIVOT_Z + a * Math.sin(TILT) + z * Math.cos(TILT)}; }
    /** y of the middle of the raised CELL's tag row (what the code aims at). */
    public static double tagRowY() { return 0.3626 * Math.cos(TILT) + 0.056 * Math.sin(TILT); }

    public void resetHives() { for (int h = 0; h < 2; h++) { up[h] = h == 0 ? -1 : 1; phi[h] = up[h] * TILT; phiV[h] = 0; tips[h] = 0; newHold(h); } }
    public void placeRobot(double x, double y, double h) { rx = x; ry = y; rh = h; rvx = rvy = rw = wL = wR = accX = 0; extF[0] = extF[1] = extF[2] = 0; partsC = null; Arrays.fill(jl, 0); Arrays.fill(jt, 0); }
    /** Speed of the Pinpoint point. */
    public double vxAxle() { return rvx + rw * P.CG_X * Math.sin(rh); }
    public double vyAxle() { return rvy - rw * P.CG_X * Math.cos(rh); }
}
