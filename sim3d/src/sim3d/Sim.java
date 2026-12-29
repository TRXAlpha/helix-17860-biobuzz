package sim3d;

import com.qualcomm.hardware.limelightvision.*;
import com.qualcomm.robotcore.eventloop.opmode.*;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import sim.World;
import java.io.*;
import java.util.*;

/*
 * THE HELIX ROBOT + THE MATCH around the physics (Phys). Runs one real OpMode of TeamCode, not changed, with the timing of the hub.
 * tick() = 1 ms. Nothing here knows about the screen (Web) or about real time (Main): the tests run it as fast as they can.
 */
public class Sim {
    public static File HOME = new File(System.getProperty("sim3d.home", "sim3d"));
    public static final Phys ph = new Phys();
    static Random rnd = new Random(1);

    // ======================= turret + flywheel + battery =======================
    static double V_FRONT = 0.750, V_RIGHT = 1.146, V_BACK = 1.648; static final double STOP_LO = 0.53, STOP_HI = 2.00;   // the robot's truth (RobotCalib), whatever Calib says
    static double potW; static final double[] turCmd = new double[256]; static int turK;
    public static double amps;
    static double potAngle(double v) { double b = 270 * v + 445.5, c = 120285 - 36450 * v; return (b - Math.sqrt(b * b - 4 * v * c)) / (2 * v); }
    /** Pot volts -> turret angle, deg, + = left of front. */
    public static double turretDeg(double v) { double p = potAngle(v), r = potAngle(V_RIGHT); return (p <= r ? (p - r) / (r - potAngle(V_BACK)) : (p - r) / (potAngle(V_FRONT) - r)) * 90 - 90; }
    /** The turret turns equally fast everywhere, but the pot is not linear: the logs show 2.0 V/s in front and 2.9 V/s at the back at full power. */
    static double shape(double v) { double k = 0.8 + (v - V_FRONT) / (V_BACK - V_FRONT) * 0.36; return Math.max(0.7, Math.min(1.25, k)); }
    /** Where the turret really points on the field, rad. */
    public static double turretField() { return ph.rh + Math.toRadians(turretDeg(World.potV) + slip); }
    /** Deg the turret points left of what the pot says. The pot gear slips a little more when the turret is thrown around hard. */
    public static double slip = 0; static double slipT, slipped; static final Random slipR = new Random(5);
    static void slipStart() { slip = slipped = P.REAL_FAULTS > 0 ? P.TURRET_SLIP : 0; }
    static void slipStep() {
        if (P.REAL_FAULTS <= 0 || P.SLIP_MIN <= 0) { slip = P.REAL_FAULTS > 0 ? P.TURRET_SLIP : 0; return; }
        if (Math.abs(potW) > 1.2) slipT += Phys.DT; if (slipT > 0 && slipR.nextDouble() < Phys.DT / (P.SLIP_MIN * 60)) { slipT = 0; slip = Math.max(-40, Math.min(40, slip + P.SLIP_STEP * slipR.nextGaussian())); }
    }
    public static double pivotX() { return ph.rx + P.PIVOT_FWD * Math.cos(ph.rh); }
    public static double pivotY() { return ph.ry + P.PIVOT_FWD * Math.sin(ph.rh); }
    static double feedV, rollV;                                    // part of 12 V that has reached the feeder and the roller: they need a moment to turn
    static double pw(String n) { World.Motor m = World.m(n); return m.dir == Direction.REVERSE ? -m.power : m.power; }
    static boolean brake(String n) { return World.m(n).zpb == DcMotor.ZeroPowerBehavior.BRAKE; }

    static void powerStep() {
        double h = Phys.DT;
        ph.pwrL = -pw("stanga"); ph.pwrR = pw("dreapta"); ph.brakeL = brake("stanga"); ph.brakeR = brake("dreapta"); ph.vbat = World.vbat;
        World.m("stanga").amps = Math.abs(ph.ampsL); World.m("dreapta").amps = Math.abs(ph.ampsR);
        // turret: dead time, stiction, friction, lag, hard stops (all fitted to the match logs)
        turCmd[turK++ & 255] = pw("turret");
        double p = turCmd[(turK - 1 - (int) Math.min(250, Math.round(P.TURRET_DELAY / h))) & 255], e = Math.abs(p) < P.TURRET_FRIC ? 0 : p - Math.copySign(P.TURRET_FRIC, p);
        if (Math.abs(potW) < 0.01 && Math.abs(p) < P.TURRET_STATIC) { e = 0; potW = 0; }
        potW += (e * P.TURRET_GAIN * shape(World.potV) * World.vbat / 12 - potW) * h / P.TURRET_TAU;
        World.potV += potW * h; slipStep();
        if (World.potV < STOP_LO) { World.potV = STOP_LO; potW = 0; } if (World.potV > STOP_HI) { World.potV = STOP_HI; potW = 0; }
        // flywheel: 2 motors on one wheel, mounted as mirror images
        double f = (pw("turelaD") - pw("turelaS")) / 2, v = f * World.vbat, fly = World.fly;
        if (f == 0 && !brake("turelaD")) fly -= Math.signum(fly) * P.FLY_FRIC_V * P.FLY_VPV / P.FLY_TAU * h;
        else fly += ((v - P.FLY_FRIC_V * Math.signum(fly)) * P.FLY_VPV - fly) * h / P.FLY_TAU;
        World.fly = Math.max(0, fly); World.flyMove(h);
        double iF = f == 0 ? 0 : 2 * Math.max(0, v - World.fly / P.FLY_VPV) / P.FLY_OHM; World.m("turelaD").amps = World.m("turelaS").amps = iF / 2;
        // the battery gives power x motor current (PWM)
        double iD = Math.max(0, ph.ampsL * ph.pwrL) + Math.max(0, ph.ampsR * ph.pwrR), iI = (Math.abs(roller()) + Math.abs(feeder())) * 1.5;
        World.m("stagiu").amps = Math.abs(feeder()) * 1.5; World.m("intake").amps = Math.abs(roller()) * 1.5;
        amps = 1.2 + iD + Math.abs(p) * 4 + iF * Math.abs(f) + iI;
        used += amps * h;
        World.vbat = P.VOC - 0.5 * used / 10800 - P.RBAT * amps;   // a 3 Ah pack loses about half a volt while it is used up
        double lag = h / P.FEED_TAU; rollV += (roller() * World.vbat / 12 - rollV) * lag; feedV += (feeder() * World.vbat / 12 - feedV) * lag;
        angRoller += rollV * P.ROLLER_V / P.ROLLER_R * h; angFly += World.fly / 28 * 2 * Math.PI * h;
    }
    static double used, angRoller, angFly;
    // the names are swapped in the robot configuration (TeleopLite: SWAP_INTAKE_STAGIU)
    static double roller() { return pw("intake"); }
    static double feeder() { return -pw("stagiu"); }

    // ======================= intake -> 4 balls in a row -> flywheel =======================
    static final double GATE = 0.262, WHEEL = 0.280;               // m along the path from the roller
    static class Held { Phys.Ball b; double s, u, grip = 1; }        // u: m/s along the hood, once the wheel has it
    public static final List<Held> mag = new ArrayList<>();        // first = next to the flywheel
    static double shotK = 0.005, wheelK = 0.0054, shotAngle = 60;   // m/s per tick/s: of the speed BEFORE the ball comes (what the code sets), of the speed the wheel has when the ball leaves
    public static String shotNote = "";

    static void rollerStep() {
        double c = Math.cos(ph.rh), s = Math.sin(ph.rh), w = rollV, reach = P.ROLLER_R + 0.05;
        for (Phys.Ball b : ph.balls) {
            if (b.state != Phys.FREE || b.noRobot > 0 || b.z > 0.2) continue;
            double ax = b.x - ph.rx, ay = b.y - ph.ry, lx = ax * c + ay * s, ly = -ax * s + ay * c;
            if (Math.abs(ly) > P.ROLLER_W / 2 + 0.01) continue;
            double dx = lx - P.ROLLER_X, dz = b.z - P.ROLLER_Z, d = Math.hypot(dx, dz);
            boolean fl = P.FLOWER_INTAKE > 0 && w > 0.2 && inFlower(b) && dx < reach + 0.03 && b.z < 0.06;
            if (d > reach && !fl) continue;
            double pen = P.ROLLER_R + b.r - d;
            if (pen > 0 && d > 1e-6) {                             // elastics: a soft push + grip toward the speed of the elastics
                double n = Math.min(6, P.ROLLER_K * pen), nx = dx / d, nz = dz / d, tx = nz, tz = -nx, v = w * P.ROLLER_V;
                double rvx = ph.vxAxle() * c + ph.vyAxle() * s, wy = -b.wx * s + b.wy * c;                // robot speed, ball spin about the robot's y axis
                double bvx = b.vx * c + b.vy * s, skX = bvx + wy * (-nz * b.r), skZ = b.vz - wy * (-nx * b.r);
                double rel = (skX - rvx) * tx + skZ * tz - v, j = Phys.clamp(-rel * b.m / 2.5, P.ROLLER_MU * n * Phys.DT), nv = (bvx - rvx) * nx + b.vz * nz;
                double jn = Math.max(0, n - 0.6 * nv) * Phys.DT, px = jn * nx + j * tx, pz = jn * nz + j * tz;
                b.vx += px * c / b.m; b.vy += px * s / b.m; b.vz += pz / b.m;
                double tq = (-nz * b.r * px + nx * b.r * pz) * 1.5 / (b.m * b.r * b.r); b.wx -= tq * s; b.wy += tq * c;
            }
            if (w > 0.1 && (dx < -0.012 && b.z < 0.12 || fl) && mag.size() < P.CAPACITY && (b.color == Phys.YELLOW || P.TAKES_NECTAR > 0)
                    && (mag.isEmpty() || mag.get(mag.size() - 1).s >= mag.get(mag.size() - 1).b.r + b.r)) take(b, 0);
        }
        // the balls inside: roller side moves them to the gate, stagiu from the gate into the flywheel
        double per = 2 * Phys.POLLEN_R / P.FEED_S, h = Phys.DT;
        for (int i = 0; i < mag.size(); i++) {
            Held q = mag.get(i); if (q.u > 0) continue; double v1 = w * per * q.grip, v2 = feedV * per * q.grip, v = q.s >= GATE - 1e-9 ? v2 : v1, max = i == 0 ? 1 : mag.get(i - 1).s - mag.get(i - 1).b.r - q.b.r;
            double n = q.s + v * h; if (q.s < GATE && n >= GATE && v2 <= 0) n = GATE - 1e-9;
            if (v2 < 0 && q.s >= GATE - 1e-6) n = q.s + v2 * h;
            q.s = v > 0 ? Math.max(q.s, Math.min(max, n)) : n;
        }
        for (int i = mag.size() - 1; i > 0; i--) { double need = mag.get(i).s + mag.get(i).b.r + mag.get(i - 1).b.r; if (mag.get(i - 1).s < need) mag.get(i - 1).s = need; }
        if (!mag.isEmpty() && mag.get(0).s >= WHEEL) { Held q = mag.get(0); if (q.u > 0 || World.fly > 250) { if (wheelStep(q)) launch(); } else q.s = WHEEL; }
        if (!mag.isEmpty() && mag.get(mag.size() - 1).s < -0.02) {  // Circle: out at the front
            Phys.Ball b = mag.remove(mag.size() - 1).b; double X = P.ROLLER_X + P.ROLLER_R + b.r + 0.01, y = (rnd.nextDouble() - 0.5) * 0.12;
            b.at(ph.rx + X * c - y * s, ph.ry + X * s + y * c, b.r + 0.005); b.vx = ph.vxAxle() + 0.9 * c; b.vy = ph.vyAxle() + 0.9 * s; spat++;
        }
    }
    /** 1 ms of a ball between the wheel and the hood. The wheel rubs the ball up to its own speed and loses that energy (and the heat of the rubbing). true = the ball leaves. */
    static boolean wheelStep(Held q) {
        double m = ballM(q.b.m), up = wheelK * World.fly, F = q.u < up ? P.FLY_GRIP : 0, u = Math.min(up, q.u + F * q.grip / m * Phys.DT), f = (u - q.u) * m / Phys.DT;
        q.u = Math.max(1e-6, u); World.fly = Math.max(0, World.fly - f * wheelK / P.FLY_J * TICK * TICK * Phys.DT); q.s += u * Phys.DT;      // torque on the wheel = force x (m/s of the ball per rad/s)
        if (q.u > wheelK * World.fly) q.u = Math.max(1e-6, wheelK * World.fly);
        return q.s - WHEEL > P.FLY_ARC; }
    static final double TICK = 28 / (2 * Math.PI);                 // ticks per rad of the flywheel
    /** A ball that also spins feels heavier: hollow ball, I = 2/3 m r^2. */
    static double ballM(double m) { return m * (1 + P.SHOT_SPIN * P.SHOT_SPIN * 2 / 3); }
    /** Speed (ticks/s) that the wheel still has when a POLLEN leaves, for a wheel that is held at tps. */
    static double after(double tps, double k, boolean motor) {
        double fly = World.fly; double w = wheelK; wheelK = k; World.fly = tps; Held q = new Held(); q.b = new Phys.Ball(); q.b.m = P.POLLEN_KG; q.s = WHEEL; for (int i = 0; i < 300 && !wheelStep(q); i++) if (motor) World.fly += (tps - World.fly) * Phys.DT / P.FLY_TAU;
        double a = motor ? q.u / k : World.fly; World.fly = fly; wheelK = w; return a; }
    static void solveWheel() { wheelK = shotK; for (int i = 0; i < 12; i++) wheelK = shotK * P.SHOT_TPS / after(P.SHOT_TPS, wheelK, true); }
    static boolean inFlower(Phys.Ball b) { for (Phys.Flower f : ph.flowers) if (Math.hypot(b.x - f.x, b.y - f.y) < 0.04) return true; return false; }
    static void take(Phys.Ball b, double s) { b.state = Phys.HELD; b.still(); b.shot = false; Held q = new Held(); q.b = b; q.s = s; q.grip = 1 + Math.max(-0.2, Math.min(0.2, 0.06 * rnd.nextGaussian())); mag.add(q); if (s == 0) { picked++; event(1, 0.5); } }

    static void launch() {
        Held q = mag.remove(0); Phys.Ball b = q.b;
        double a = turretField(), v = q.u * (1 + rnd.nextGaussian() * P.SCATTER_SPEED), el = Math.toRadians(shotAngle + rnd.nextGaussian() * P.SCATTER_DEG);
        a += Math.toRadians(rnd.nextGaussian() * P.SCATTER_DEG * 0.7);
        double c = Math.cos(a), s = Math.sin(a), X = pivotX() + P.EXIT_FWD * c, Y = pivotY() + P.EXIT_FWD * s, ax = X - ph.rx - P.CG_X * Math.cos(ph.rh), ay = Y - ph.ry - P.CG_X * Math.sin(ph.rh);
        b.at(X, Y, P.EXIT_H); b.noRobot = 0.12; b.shot = true; b.shotT = World.t; b.shotTps = World.fly; b.inT = 0;
        b.vx = v * Math.cos(el) * c + ph.rvx - ph.rw * ay; b.vy = v * Math.cos(el) * s + ph.rvy + ph.rw * ax; b.vz = v * Math.sin(el);
        double sp = P.SHOT_SPIN * v / b.r; b.wx = sp * s; b.wy = -sp * c;   // the ball rolls along the hood: backspin
        int me = blue ? 1 : 0; double hx = blue ? Phys.HIVE_X : -Phys.HIVE_X;
        b.shotDist = Math.hypot(hx - pivotX(), ph.up[me] * Phys.tagRowY() - pivotY());
        shots++; inAir.add(b); event(2, 1);
    }

    // ---- how fast must the ball leave to go through the middle of the CELL? ----
    /** Height of the ball (m) when it is d ahead of the exit, with the same drag and lift as in Phys. -1 = it does not get there. */
    static double heightAt(double v, double angle, double d) {
        double a = Math.toRadians(angle), x = 0, z = P.EXIT_H, vx = v * Math.cos(a), vz = v * Math.sin(a), r = Phys.POLLEN_R, k0 = 0.5 * Phys.AIR * Math.PI * r * r / P.POLLEN_KG, h = Phys.DT, w = P.SHOT_SPIN * v / r;
        while (z > 0) {
            double s = Math.hypot(vx, vz), cl = P.LIFT_CL * Math.min(1, w * r / s), k = k0 * s;
            double ax = -k * P.DRAG_CD * vx - k * cl * vz, az = -Phys.G - k * P.DRAG_CD * vz + k * cl * vx;
            vx += ax * h; vz += az * h; if (vx <= 0.01) return -1;
            x += vx * h; z += vz * h; if (x >= d) return z;
        }
        return -1;
    }
    /** Exit speed (m/s) for a CELL cm away (pivot -> middle of the tags). NaN = not possible at this angle. */
    static double speedFor(double cm, double angle) {
        double[] m = Phys.mouth(1); double d = cm / 100 - P.EXIT_FWD - (m[0] - Phys.tagRowY()), lo = 1, hi = 20;
        if (d < 0.05 || heightAt(hi, angle, d) < m[1]) return Double.NaN;
        for (int i = 0; i < 40; i++) { double q = (lo + hi) / 2; if (heightAt(q, angle, d) < m[1]) lo = q; else hi = q; }
        return hi;
    }
    /** Sets shotK (m/s per tick/s) and the angle: from the robot's own shot_table.csv if there is one, else from robot.properties. */
    static void solveShot() { shotFromTable(); solveWheel(); }
    private static void shotFromTable() {
        shotAngle = P.SHOT_ANGLE; double v = speedFor(P.SHOT_HOME_CM, shotAngle);
        shotK = (Double.isNaN(v) ? 6 : v) / P.SHOT_TPS;
        shotNote = String.format(Locale.US, "%.0f deg, middle at %.0f cm with %.0f ticks/s (robot.properties)", shotAngle, P.SHOT_HOME_CM, P.SHOT_TPS);
        simTable = isSim(table()); File mine = simTable ? kept() : table();    // the table of the real robot, if there is one
        List<double[]> t = new ArrayList<>();
        if (mine.exists()) try (BufferedReader r = new BufferedReader(new FileReader(mine))) {
            for (String l; (l = r.readLine()) != null; ) { if (l.trim().isEmpty() || l.startsWith("#")) continue; String[] q = l.split(","); t.add(new double[]{Double.parseDouble(q[0].trim()), Double.parseDouble(q[1].trim())}); }
        } catch (Exception e) { shotNote += " - shot_table.csv not read: " + e.getMessage(); return; }
        if (t.size() < 2) return;
        double min = 1e9, max = 0, best = 1e18, bestA = shotAngle, bestK = shotK; for (double[] q : t) { min = Math.min(min, q[0]); max = Math.max(max, q[0]); }
        boolean angle = t.size() >= 3 && max - min >= 60;          // too few or too close together: they say nothing about the angle
        for (double a = angle ? 35 : shotAngle; a <= (angle ? 80 : shotAngle); a += 0.5) {
            double sv = 0, ss = 0, e = 0; boolean ok = true; double[] need = new double[t.size()];
            for (int i = 0; i < need.length; i++) { need[i] = speedFor(t.get(i)[0], a); ok &= !Double.isNaN(need[i]); sv += need[i] * t.get(i)[1]; ss += t.get(i)[1] * t.get(i)[1]; }
            if (!ok) continue; double k = sv / ss; for (int i = 0; i < need.length; i++) e += Math.pow(need[i] / (k * t.get(i)[1]) - 1, 2);
            if (e < best) { best = e; bestA = a; bestK = k; }
        }
        if (best < 1e18) { shotAngle = bestA; shotK = bestK; shotNote = String.format(Locale.US, "fitted to YOUR shot_table.csv (%d points): %.0f deg%s, error %.1f %%", t.size(), bestA, angle ? "" : " (angle not fitted)", 100 * Math.sqrt(best / t.size())); }
    }
    static final String SIM_TABLE = "made by the 3D sim"; static boolean simTable;
    static File table() { return new File(HOME, "settings/shot_table.csv"); } static File kept() { return new File(HOME, "settings/shot_table_robot.csv"); }
    static boolean isSim(File f) { try (BufferedReader r = new BufferedReader(new FileReader(f))) { String l = r.readLine(); return l != null && l.contains(SIM_TABLE); } catch (IOException e) { return false; } }
    /** A perfect shot table for THIS sim robot, so the code shoots from every distance. The real robot's table is kept aside and comes back with noTable(). */
    public static void makeTable() {
        if (table().exists() && !isSim(table())) { kept().delete(); if (!table().renameTo(kept())) { System.out.println("could not keep the robot's shot_table.csv: nothing changed"); return; } }
        solveShot(); StringBuilder sb = new StringBuilder("# " + SIM_TABLE + ": do NOT copy it to the robot\n");
        for (int d = 60; d <= 320; d += 10) { double v = speedFor(d, shotAngle); if (!Double.isNaN(v) && v / shotK < 2000) sb.append(String.format(Locale.US, "%d,%.0f\n", d, v / shotK)); }
        com.qualcomm.robotcore.util.ReadWriteFile.writeFile(table(), sb.toString()); simTable = true;
    }
    public static void noTable() { if (isSim(table())) table().delete(); if (!table().exists() && kept().exists() && !kept().renameTo(table())) System.out.println("could not put shot_table_robot.csv back"); solveShot(); }
    public static boolean simTable() { return simTable; }

    // ======================= Limelight =======================
    static double nextFrame; static final Deque<Object[]> pend = new ArrayDeque<>();
    static final double[] OFF = {-0.1651, -0.06985, 0.06985, 0.1651}; public static int tagsSeen;
    static double[] tag(int h, int side, int i) {
        double y = side * 0.3626, z = -0.056, c = Math.cos(ph.phi[h]), s = Math.sin(ph.phi[h]); return new double[]{(h == 0 ? -Phys.HIVE_X : Phys.HIVE_X) - side * OFF[i], y * c - z * s, Phys.PIVOT_Z + y * s + z * c}; }
    static double lastCamA, camRate;
    static void camera() {
        double t = World.t;
        if (t >= nextFrame) {
            nextFrame = t + 1 / P.CAM_FPS;
            LLResult r = new LLResult(); r.tFrame = t;
            double a = turretField(), c = Math.cos(a), s = Math.sin(a), X = pivotX() + P.CAM_FWD * c, Y = pivotY() + P.CAM_FWD * s, pr = Math.toRadians(P.CAM_PITCH);
            double sh = 0.0003 * Math.hypot(ph.vxAxle(), ph.vyAxle());                                   // small shake while driving
            double blur = Math.toDegrees(Math.abs(World.wrap(a - lastCamA))) * P.CAM_FPS * 0.003 * 640 / 54.5; lastCamA = a;   // 3 ms exposure
            for (int h = 0; h < 2; h++) for (int side = -1; side <= 1; side += 2) for (int i = 0; i < 4; i++) {
                double[] q = tag(h, side, i); double dx = q[0] - X, dy = q[1] - Y, dz = q[2] - P.CAM_H, f = dx * c + dy * s, l = -dx * s + dy * c;
                double zc = f * Math.cos(pr) + dz * Math.sin(pr), up = -f * Math.sin(pr) + dz * Math.cos(pr); if (zc <= 0.05) continue;
                double tx = Math.toDegrees(Math.atan2(-l, zc)), ty = Math.toDegrees(Math.atan2(up, zc)), d = Math.sqrt(dx * dx + dy * dy + dz * dz);
                double face = -(dy * Math.sin(ph.phi[h]) - dz * Math.cos(ph.phi[h])) / d, px = 0.08255 * face / zc * 640 / (2 * Math.tan(Math.toRadians(27.25)));
                if (Math.abs(tx) > 25.75 || Math.abs(ty) > 19.5 || d > 3.5 || face < Math.cos(Math.toRadians(65)) || px * (1 + 0.12 * rnd.nextGaussian()) < P.MIN_TAG_PX || blur > px / 9 || hidden(X, Y, P.CAM_H, q)) continue;
                double k = 1000 * (1 + rnd.nextGaussian() * 0.01); LLResultTypes.FiducialResult fr = new LLResultTypes.FiducialResult();
                fr.id = (h == 0 ? side < 0 ? 34 : 30 : side < 0 ? 38 : 42) + i; fr.tx = tx + rnd.nextGaussian() * (0.1 + sh * 100); fr.ty = ty + rnd.nextGaussian() * 0.1; fr.p = new Position(-l * k, -up * k, zc * k); r.fid.add(fr);
            }
            if (P.REAL_FAULTS > 0 && !r.fid.isEmpty() && World.trouble.nextDouble() < 1 / (P.CAM_FPS * P.BAD_FRAME_S)) { double k = World.trouble.nextBoolean() ? 1.25 : 0.75, o = World.trouble.nextBoolean() ? 6 : -6, co = Math.cos(Math.toRadians(o)), si = Math.sin(Math.toRadians(o));   // a wrong picture: distance 25 % off, 6 deg to the side
                for (LLResultTypes.FiducialResult f : r.fid) { f.tx += o; Position q = f.p; f.p = new Position(k * (q.x * co + q.z * si), k * q.y, k * (-q.x * si + q.z * co)); } }
            tagsSeen = r.fid.size(); pend.add(new Object[]{t, r});
        }
        if (t - World.pollT >= 0.010) { World.pollT = t; while (!pend.isEmpty() && t - (Double) pend.peek()[0] >= 0.020) World.llLatest = (LLResult) pend.poll()[1]; }
    }
    /** Is something solid between the camera and the tag? The CELLS are clear plastic. */
    static boolean hidden(double x, double y, double z, double[] q) {
        for (Phys.Box b : ph.all) {
            if (b.frame >= 0 && !b.look.equals("alu") || b.look.equals("wall") || b.look.equals("flower") || b.frame == 2) continue;
            double ax = x, ay = y, az = z, bx = q[0], by = q[1], bz = q[2];
            if (b.frame >= 0) { double c = Math.cos(ph.phi[b.frame]), s = Math.sin(ph.phi[b.frame]), o = b.frame == 0 ? -Phys.HIVE_X : Phys.HIVE_X, z1 = az - Phys.PIVOT_Z, z2 = bz - Phys.PIVOT_Z, y1 = ay, y2 = by;
                ax -= o; bx -= o; ay = y1 * c + z1 * s; az = -y1 * s + z1 * c; by = y2 * c + z2 * s; bz = -y2 * s + z2 * c; }
            double lo = 0, hi = 0.97; double[] p = {ax - b.cx, ay - b.cy, az - b.cz}, d = {bx - ax, by - ay, bz - az}, H = {b.hx, b.hy, b.hz}; double[][] A = {b.u, b.v, b.w};
            for (int k = 0; k < 3 && lo <= hi; k++) { double o = p[0] * A[k][0] + p[1] * A[k][1] + p[2] * A[k][2], e = d[0] * A[k][0] + d[1] * A[k][1] + d[2] * A[k][2];
                if (Math.abs(e) < 1e-12) { if (Math.abs(o) > H[k]) lo = 2; } else { double t1 = (-H[k] - o) / e, t2 = (H[k] - o) / e; lo = Math.max(lo, Math.min(t1, t2)); hi = Math.min(hi, Math.max(t1, t2)); } }
            if (lo <= hi) return true;
        }
        return false;
    }

    // ======================= field set-up (manual 10.3.1) =======================
    public static boolean blue = false; public static int spot = 0;    // our ALLIANCE, start place: 0 audience half, 1 far half
    public static void resetField() {
        ph.resetHives(); ph.balls.clear(); mag.clear(); inAir.clear();
        for (int i = 0; i < 56; i++) { Phys.Ball b = new Phys.Ball(); b.id = i; b.color = i < 40 ? Phys.YELLOW : i < 48 ? Phys.RED : Phys.BLUE; b.r = i < 40 ? Phys.POLLEN_R : Phys.NECTAR_R; b.m = i < 40 ? P.POLLEN_KG : P.NECTAR_KG; ph.balls.add(b); }
        int n = 0; double r = Phys.POLLEN_R, H = Phys.HALF;
        for (Phys.Flower f : ph.flowers) for (int i = 0; i < 4; i++) ph.balls.get(n++).at(f.x, f.y, r + i * (2 * r + 0.0005));
        for (int k = 0; k < 2; k++) for (int i = 0; i < 4; i++) { double s = k == 0 ? -1 : 1; ph.balls.get(n++).at(s * (H - r - 0.003 - i * (2 * r + 0.003)), s * (H - r - 0.002), r); }   // GARDENS: a line from the corner
        for (int i = 0; i < 4; i++) take(ph.balls.get(n++), GATE - 1e-9 - i * 2 * r);                 // our 4 pre-loaded POLLEN
        for (int k = 0; k < 2; k++) {                              // robots that are not here: their POLLEN lie in the LOADING ZONE
            int m = (k == 1) == blue ? 4 : 8; double s = k == 0 ? -1 : 1;
            for (int i = 0; i < m; i++) ph.balls.get(n++).at(s * (H - r - 0.002 - (i % 2) * (2 * r + 0.002)), -s * 0.0 + (k == 0 ? 0.9144 : -0.9144) + (i / 2 - (m / 2 - 1) / 2.0) * (2 * r + 0.002), r);
        }
        for (int k = 0; k < 2; k++) for (int i = 0; i < 8; i++) {
            Phys.Ball b = ph.balls.get(40 + 8 * k + i); double q = Phys.NECTAR_R;
            if (i < 3) { double hy = ph.up[k] * (Phys.C_IN + q + 0.001), hz = Phys.C_FLOOR + q + 0.0005, c = Math.cos(ph.phi[k]), s = Math.sin(ph.phi[k]); b.at((k == 0 ? -Phys.HIVE_X : Phys.HIVE_X) + (k == 0 ? -1 : 1) * (Phys.C_HW - q - 0.002 - i * (2 * q + 0.002)), hy * c - hz * s, Phys.PIVOT_Z + hy * s + hz * c); }
            else { b.at((k == 0 ? -1 : 1) * (H + 0.35), (k == 0 ? -1 : 1) * (-0.4 + (i - 3) * 0.13), q); b.state = Phys.WAITING; }
        }
        double sx = blue ? 1 : -1, y = (spot == 0 ? -1 : 1) * 0.30;
        double[] at = phase == AUTO ? startOf(autoC) : null;       // an auto that knows its start place (START_X, START_Y, START_H: mm from the corner, deg)
        if (at != null) ph.placeRobot(sx * (H - at[0]), sx * (H - at[1]), at[2] + (blue ? Math.PI : 0)); else ph.placeRobot(sx * (H - P.REAR - 0.004), y, blue ? Math.PI : 0);
        World.odoLift();
        World.potV = V_FRONT; potW = 0; World.fly = 0; used = 0; World.vbat = P.VOC; Arrays.fill(turCmd, 0); feedV = rollV = 0; World.llLatest = null; pend.clear();
        shots = hits = picked = spat = 0; tipT.clear(); lastTips[0] = lastTips[1] = 0; unlocked = 0; hpWait = 0; lastShot = ""; travel = 0; autoTips = 0; left = false; autoPark = false; missShort = missLong = missSide = missOther = missOut = 0;
    }
    static double[] startOf(Class<?> k) { try { return new double[]{k.getField("START_X").getDouble(null) / 1000, k.getField("START_Y").getDouble(null) / 1000, Math.toRadians(k.getField("START_H").getDouble(null))}; } catch (Exception | NoClassDefFoundError e) { return null; } }
    public static void init() { P.load(new File(HOME, "robot.properties")); RobotCalib.pot(); slipStart(); ph.setup(); solveShot(); resetField(); }

    /** Practice: 4 POLLEN from the floor go into the robot. */
    public static void refill() {
        while (mag.size() < P.CAPACITY) {
            Phys.Ball best = null; double d = -1;
            for (Phys.Ball b : ph.balls) if (b.state == Phys.FREE && b.color == Phys.YELLOW && b.z < 0.05 && !inFlower(b)) { double q = Math.hypot(b.x - ph.rx, b.y - ph.ry); if (q > d) { d = q; best = b; } }
            if (best == null) return;
            double s = mag.isEmpty() ? GATE - 1e-9 : mag.get(mag.size() - 1).s - 2 * Phys.POLLEN_R; if (s < 0) return; take(best, Math.max(1e-6, s));
        }
    }
    // ---- human player: 1 NECTAR after every TIP, all of them in the last minute ----
    static int unlocked; static double hpWait; public static boolean humanAuto = true;
    static void human() {
        if (phase == TELEOP && left() < 60) unlocked = 8;
        int c = blue ? Phys.BLUE : Phys.RED; hpWait -= Phys.DT;
        if (unlocked <= 0 || !humanAuto || hpWait > 0 || P.TAKES_NECTAR <= 0) return;    // no use for NECTAR: it would only fill the PARK zone. Key N still puts one in
        nectar();
    }
    public static boolean nectar() {
        int c = blue ? Phys.BLUE : Phys.RED; double s = blue ? 1 : -1, q = Phys.NECTAR_R;
        for (Phys.Ball b : ph.balls) if (b.color == c && b.state == Phys.WAITING) {
            for (int k = 0; k < 6; k++) { double X = s * (Phys.HALF - q - 0.01), Y = (blue ? -1 : 1) * (0.70 + k * 0.1); boolean free = Math.hypot(ph.rx + 0.14 * Math.cos(ph.rh) - X, ph.ry + 0.14 * Math.sin(ph.rh) - Y) > 0.36;
                for (Phys.Ball o : ph.balls) if (o.state == Phys.FREE && Math.hypot(o.x - X, o.y - Y) < q + o.r + 0.005 && o.z < 0.2) free = false;
                if (free) { b.at(X, Y, q); unlocked--; hpWait = 2.5; return true; } }
            hpWait = 0.5; return false; }
        return false;
    }

    // ======================= stats + score =======================
    public static int shots, hits, picked, spat, autoTips, missShort, missLong, missSide, missOther, missOut; static boolean left, autoPark; public static double travel; public static String lastShot = "";
    static final List<Phys.Ball> inAir = new ArrayList<>(); public static final List<Double> tipT = new ArrayList<>(); static final int[] lastTips = new int[2];
    static void stats() {
        int me = blue ? 1 : 0, u = ph.up[me]; double hx = me == 0 ? -Phys.HIVE_X : Phys.HIVE_X; double[] m = Phys.mouth(u);
        for (Iterator<Phys.Ball> it = inAir.iterator(); it.hasNext(); ) {
            Phys.Ball b = it.next(); if (!b.shot || b.state != Phys.FREE) { it.remove(); continue; }
            boolean inside = ph.cellOf(me, b.x, b.y, b.z) != 0;    // IN = still inside after 0.6 s. A ball can go in and bounce out again
            if (inside && b.inT == 0) b.inT = World.t;
            if (b.inT > 0 && (World.t - b.inT > 0.6 && inside || Math.abs(ph.phi[me]) < Phys.TILT - 0.1)) { hits++; lastShot = String.format(Locale.US, "IN from %.0f cm", b.shotDist * 100); event(3, 1); b.shot = false; it.remove(); continue; }
            if (b.inT > 0 && !inside && b.z < 1.3) { missOut++; lastShot = String.format(Locale.US, "MISS from %.0f cm: went in, bounced out", b.shotDist * 100); b.shot = false; it.remove(); continue; }
            boolean cross = (b.py - m[0]) * u > 0 && (b.y - m[0]) * u <= 0 && b.vz < 3; if (cross && !Double.isNaN(b.shotTps)) { b.shotTps = Double.NaN; missX = (b.x - hx) * 100; missZ = (b.z - m[1]) * 100; missSeen = b.id; }
            if (b.z < b.r + 0.02 || World.t - b.shotT > 2.5 && b.inT == 0) {
                String how; boolean x = missSeen == b.id;
                if (x && Math.abs(missX) > 25) { how = String.format(Locale.US, "%.0f cm %s", Math.abs(missX) - 25, (missX > 0) == (u < 0) ? "right" : "left"); missSide++; }
                else if (x && missZ < -10) { how = String.format(Locale.US, "%.0f cm too low", -missZ - 10); missShort++; } else if (x && missZ > 8) { how = String.format(Locale.US, "%.0f cm too high", missZ - 8); missLong++; }
                else { how = x ? "hit the edge" : "short / wrong side"; if (x) missOther++; else missShort++; }
                lastShot = String.format(Locale.US, "MISS from %.0f cm: %s", b.shotDist * 100, how); missSeen = -1; b.shot = false; it.remove(); }
        }
        for (int h = 0; h < 2; h++) if (ph.tips[h] != lastTips[h]) { lastTips[h] = ph.tips[h]; event(4, 1); if (h == me) { tipT.add(clockRun()); unlocked++; hpWait = 2 + rnd.nextDouble() * 2; if (phase == AUTO || phase == PAUSE) autoTips++; } }
        travel += Math.hypot(ph.vxAxle(), ph.vyAxle()) * Phys.DT;
        if (phase == AUTO && Math.abs(ph.rx) < Phys.HALF - 0.45) left = true;
    }
    static double missX, missZ; static int missSeen = -1;
    static boolean parked() {                                      // at least partly inside our LOADING ZONE
        double c = Math.cos(ph.rh), s = Math.sin(ph.rh), sx = blue ? -1 : 1;
        for (double a = -P.REAR; a <= P.LENGTH - P.REAR + 1e-9; a += P.LENGTH / 8) for (double b = -P.WIDTH / 2; b <= P.WIDTH / 2 + 1e-9; b += P.WIDTH / 8) { double X = (ph.rx + a * c - b * s) * sx, Y = (ph.ry + a * s + b * c) * sx; if (X < -1.5493 && Y > 0.6224 && Y < 1.2064) return true; }
        return false;
    }
    /** Our score as if the match ended now: {total, tips, in the raised CELL, FLOWERS, GARDEN, PARK, LEAVE}. Table 10-2. */
    public static int[] score() {
        int me = blue ? 1 : 0, col = blue ? Phys.BLUE : Phys.RED, fl = 0, ga = 0;
        for (Phys.Flower f : ph.flowers) {
            Phys.Ball hi = null, lo = null; int n = 0;
            for (Phys.Ball b : ph.balls) if (b.state == Phys.FREE && Math.hypot(b.x - f.x, b.y - f.y) < 0.05 && b.z + b.r > 0.116 && b.z - b.r < 0.546) { n++; if (b.color != Phys.YELLOW) { if (hi == null || b.z > hi.z) hi = b; if (lo == null || b.z < lo.z) lo = b; } }
            if (hi != null && hi.color == col) fl += 2 * n; if (lo != null && lo.color == col) fl += 5;
        }
        for (Phys.Ball b : ph.balls) if (b.state == Phys.FREE && b.z < 0.1) { double s = blue ? -1 : 1, X = b.x * s, Y = b.y * s; if (X < -1.2448 + b.r && Y < -1.7778 + b.r) ga++; }
        int t = 20 * ph.tips[me], c = 2 * ph.inCell(me), p = (parked() ? 5 : 0) + (autoPark ? 5 : 0), l = left ? 3 : 0;
        return new int[]{t + c + fl + ga + p + l, t, c, fl, ga, p, l};
    }

    // ======================= running an OpMode =======================
    public static final int IDLE = 0, AUTO = 1, PAUSE = 2, TELEOP = 3, DONE = 4, FREEPLAY = 5;
    public static int phase = IDLE; public static double phaseT0; public static String error = "", opName = "";
    public static OpMode op; static boolean started; static double nextLoop, initUntil; public static double loopMs;
    static final double[] LEN = {0, 30, 8, 120, 0, 0};
    public static double left() { return LEN[phase] > 0 ? Math.max(0, LEN[phase] - (World.t - phaseT0)) : 0; }
    static double clockRun() { return World.t - runT0; } static double runT0;
    static Class<?> teleC, autoC; static String teleN = "", autoN = "";

    static final Deque<double[]> padQ = new ArrayDeque<>();
    /** The controller now. The code sees it PAD_DELAY_MS later (USB -> Driver Station -> Wi-Fi -> hub). */
    public static synchronized void pad(double[] v) { double[] q = Arrays.copyOf(v, 8); q[7] = World.t + P.PAD_DELAY_MS / 1000; padQ.add(q); if (padQ.size() > 200) padQ.poll(); }
    static synchronized void padStep() { while (!padQ.isEmpty() && padQ.peek()[7] <= World.t) { double[] v = padQ.poll(); World.pad.set(v[0], v[1], v[2], v[3], v[4], v[5], (int) v[6]); } }

    static void startOp(Class<?> c, String name) {
        endOp(); error = ""; opName = name; if (c == null) { opName = "(nothing)"; return; }
        World.newOpMode(); RobotCalib.opStarts(); started = false; initUntil = World.t + 1.2;
        try { op = (OpMode) c.getDeclaredConstructor().newInstance(); op.init(); nextLoop = World.t + 0.02; } catch (Throwable e) { crash(e); }
    }
    static void endOp() { if (op != null) { try { op.stop(); } catch (Throwable e) { crash(e); } RobotCalib.opEnds(); } op = null; started = false; World.motorsOff(); }
    static void crash(Throwable e) {
        if (e instanceof java.lang.reflect.InvocationTargetException && e.getCause() != null) e = e.getCause();
        StringBuilder s = new StringBuilder(e.toString()); int n = 0; for (StackTraceElement x : e.getStackTrace()) if (x.getClassName().contains("teamcode") && n++ < 3) s.append("\n  at ").append(x.getFileName()).append(":").append(x.getLineNumber());
        error = s.toString(); System.out.println("OpMode crashed: " + error); op = null; World.motorsOff(); }

    /** mode: "free" = no clock, "teleop" = 2:00, "match" = 0:30 auto + 0:08 + 2:00. */
    public static void play(String mode, Class<?> tele, String teleName, Class<?> auto, String autoName) {
        endOp(); teleC = tele; teleN = teleName; autoC = auto; autoN = autoName; phase = mode.equals("match") ? AUTO : IDLE; resetField(); runT0 = World.t + 1.2; next = 0; World.pad.set(0, 0, 0, 0, 0, 0, 0);
        if (mode.equals("match")) { go(AUTO, 1.2); startOp(auto, autoName); } else { go(mode.equals("free") ? FREEPLAY : TELEOP, 1.2); startOp(tele, teleName); }
    }
    static double next; static void go(int p, double in) { phase = p; phaseT0 = World.t + in; next = LEN[p] > 0 ? phaseT0 + LEN[p] : 0; }
    public static void stopAll() { endOp(); if (phase != DONE) phase = IDLE; next = 0; }
    static void phases() {
        if (next == 0 || World.t < next) return;
        if (phase == AUTO) { autoPark = parked(); endOp(); go(PAUSE, 0); startOp(teleC, teleN); initUntil = next; event(5, 1); }
        else if (phase == PAUSE) { go(TELEOP, 0); event(6, 1); }
        else if (phase == TELEOP) { endOp(); phase = DONE; next = 0; event(5, 1); doneT = World.t; }
    }
    static double doneT = -1; static boolean saved = true;

    static void code() {
        if (op == null || World.t < nextLoop) return;
        double ms = P.LOOP_MS * (0.85 + 0.35 * rnd.nextDouble()) + (rnd.nextDouble() < 0.004 ? 25 : 0); nextLoop = World.t + ms / 1000; loopMs += 0.05 * (ms - loopMs);
        try {
            World.omega = ph.rw;
            World.running = op; World.sdkPads();
            if (World.t < initUntil && !started) op.init_loop(); else { if (!started) { started = true; op.start(); } op.loop(); }
            World.tele.flush(); if (op != null && op.stopRequested) endOp();
        } catch (Throwable e) { crash(e); }
    }

    // ---- sounds / flashes for the screen: 1 ball taken, 2 shot, 3 in the CELL, 4 TIP, 5 end buzzer, 6 start ----
    static final List<double[]> events = new ArrayList<>();
    static void event(int k, double v) { synchronized (events) { if (events.size() < 100) events.add(new double[]{k, v}); } }

    // ---- the pods on a robot that pushes with its motors: the frame hums, now and then by a step of the pods. At rest nothing moves ----
    private static final double[] shX = new double[2]; private static final Random shR = new Random(8);
    private static double shake(int k) { double p = P.REAL_FAULTS > 0 ? P.ODO_SHAKE_MM * Math.min(1, (Math.abs(ph.pwrL) + Math.abs(ph.pwrR)) / 2 + Math.min(1, ph.slip)) : 0; shX[k] += -shX[k] * Phys.DT / 0.03 + p * Math.sqrt(2 * Phys.DT / 0.03) * shR.nextGaussian(); return shX[k]; }

    /** One millisecond. */
    public static void tick() {
        padStep(); phases(); code(); powerStep(); rollerStep();
        ph.step();
        World.odoMove(ph.rx * 1000 + shake(0), ph.ry * 1000 + shake(1), ph.rh);
        camera(); stats(); human();
        World.t += Phys.DT;
        for (Phys.Ball b : ph.balls) if (b.state == Phys.FREE && (Math.abs(b.x) > Phys.HALF + 0.06 || Math.abs(b.y) > Phys.HALF + 0.06 || !(b.z > -0.2)))   // out of the field: people put it back at the wall
            if (b.z < 0.1 || !(b.z > -0.2)) { double L = Phys.HALF - b.r - 0.02; b.at(Double.isNaN(b.x) ? 0 : Phys.clamp(b.x, L), Double.isNaN(b.y) ? 1.6 : Phys.clamp(b.y, L), b.r + 0.01); }
    }
}
