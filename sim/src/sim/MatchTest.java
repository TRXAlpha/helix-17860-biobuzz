package sim;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.firstinspires.ftc.teamcode.Calib;
import org.firstinspires.ftc.teamcode.ShotTable;
import org.firstinspires.ftc.teamcode.teleop.lite.*;

import java.lang.reflect.Field;
import java.util.*;

/*
 * WHOLE MATCHES on RANDOM ROBOTS.   ./match.sh [matches] [first seed]
 * Every match: 2 minutes of TELEOP LITE, a driver that collects, drives to a spot, shoots (standing and moving), and a real
 * HIVE that tips, so the driver must go to the other half. Every robot is different: friction, stiction, gear slip, pot noise,
 * camera height and angle, odometry errors, battery, loop time ... all drawn from what the 21 Dec logs show, and a bit wider.
 * LiteTest checks one thing at a time on one robot. This one finds what breaks when everything happens at once.
 * Bad cases:  -Doff=lowered (never sees the lowered CELL's tags)  -Dlowres=true (sees tags only from close)  -Dsaved=stale (wrong
 * gear error saved from another robot)  -Dbad=true (prints every bad ball)  -Dtrace=true -Dfrom=10 -Dto=15 (one line per 0.2 s)
 *
 * A GOOD ball = shot from the open side of the raised CELL, passes within 20 cm of its middle (opening 51 cm wide, ball 7.6 cm),
 * and with the flywheel set for a distance within 25 cm of the true one.
 */
public class MatchTest {
    static Random q;                                             // the robot + the driver. World.rnd = sensor noise
    static double u(double a, double b) { return a + (b - a) * q.nextDouble(); }
    static final double DT = 0.001;
    static OpMode op; static double tipT;
    static boolean SAVED_GOOD;
    static Object get(String f) { try { Field x = TeleopLite.class.getDeclaredField(f); x.setAccessible(true); return x.get(op); } catch (Exception e) { return null; } }
    static double num(String f) { Object o = get(f); return o instanceof Number ? ((Number) o).doubleValue() : Double.NaN; }
    static boolean is(String f) { return Boolean.TRUE.equals(get(f)); }

    // one match
    static class Res {
        long seed; String robot = "", off = "";
        int balls, good, badSide, badAim, badDist, stand, standGood, move, moveGood, tips, wrongCellLoops, stillLoops, flips, halves, neverLocked;
        double r2s, standS, stillErr, lockS, stopS, trimErr;
        double pct() { return balls == 0 ? 0 : 100.0 * good / balls; }
    }

    // switches to turn one kind of trouble off (find the cause):  -Doff=slip,glitch,...
    static final Set<String> OFF = new HashSet<>(Arrays.asList(System.getProperty("off", "").split(",")));
    static boolean on(String k) { return !OFF.contains(k); }

    static Res match(long seed, boolean red) {
        q = new Random(seed * 7919 + 13);
        Res r = new Res(); r.seed = seed;
        World.reset(); World.rnd = new Random(seed);
        // ---------- the robot ----------
        World.TURRET_GAIN = u(2.0, 3.0); World.TURRET_FRIC = u(0.07, 0.16); World.TURRET_STATIC = World.TURRET_FRIC + u(0.03, 0.14);
        World.TURRET_TAU = u(0.012, 0.03); World.TURRET_DELAY = u(0.02, 0.045);
        World.POT_NOISE = u(0.001, 0.0035);
        double slip = u(-3, 3); if (q.nextDouble() < 0.6) slip = (q.nextBoolean() ? 1 : -1) * u(10, 38); World.TURRET_SLIP = on("slip") ? slip : 0;
        if (on("spikes")) { World.POT_MODE = 3; World.POT_SPIKES = u(0, 0.006); }
        World.ODO_GLITCH = on("glitch") ? u(0, 0.006) : 0; World.ODO_SCALE = on("odo") ? u(0.98, 1.02) : 1; World.ODO_HEAD_DRIFT = on("odo") ? Math.toRadians(u(-0.05, 0.05)) : 0;
        World.PIVOT_FWD = on("pivot") ? u(55, 105) : TeleopLite.PIVOT_FWD_MM;
        World.CAM_H = u(250, 400); World.CAM_PITCH_TRUE = on("cam") ? u(23.5, 26.5) : 25; World.CAM_FWD = on("cam") ? u(20, 40) : 30;
        World.RANGE_SCALE = on("cam") ? u(0.97, 1.03) : 1; World.LL_TIME_ERR = on("cam") ? u(-0.008, 0.008) : 0; World.BAD_FRAMES = on("cam") ? u(0, 0.04) : 0;
        World.LL_POLL = true; World.FPS = u(20, 80);
        World.RES_X = 640; World.MIN_TAG_PX = Boolean.getBoolean("lowres") ? u(18, 26) : u(6, 16); World.SEE_LOWERED = on("lowered");          // small: also sees the far tags; big: often only the near ones
        World.VOC = u(12.2, 13.2); World.RBAT = u(0.04, 0.09);
        World.FLY_NOISE = u(4, 12); World.FLY_LAG = u(0.02, 0.05);
        double tofK = on("tof") ? u(0.8, 1.2) : 1, loopMs = u(14, 26), hick = on("loop") ? u(0, 0.01) : 0;
        r.robot = String.format(Locale.US, "slip %+.0f fric %.2f/%.2f pot %.1f mV loop %.0f ms glitch %.1f%% tagpx %.0f camH %.0f", World.TURRET_SLIP, World.TURRET_FRIC,
                World.TURRET_STATIC, World.POT_NOISE * 1000, loopMs, World.ODO_GLITCH * 100, World.MIN_TAG_PX, World.CAM_H);
        // ---------- the field ----------
        World.HIVE_X = red ? -324 : 324; World.HIVE_Y = 0; World.AUD_TAG = red ? 34 : 38; World.FAR_TAG = red ? 30 : 42;
        World.hiveSet(red ? -1 : 1);                             // manual 10.3.1: red audience CELL up, blue far CELL up
        int half = q.nextDouble() < 0.7 ? World.hiveUp() : -World.hiveUp();   // which half the robot starts on
        World.x = World.HIVE_X + u(-900, 900); World.y = half * u(1050, 1500); World.h = u(-Math.PI, Math.PI); World.potV = u(0.6, 1.7);
        World.OTHER_TAGS = new int[0];

        // ---------- run ----------
        if (SAVED_GOOD) com.qualcomm.robotcore.util.ReadWriteFile.FS.put("turret_trim.txt", (Calib.V_FRONT + 10 * Calib.V_RIGHT + 100 * Calib.V_BACK) + " " + (World.TURRET_SLIP + u(-3, 3)));
        op = red ? new TeleopLiteRed() : new TeleopLiteBlue();
        op.init();
        for (int i = 0; i < 25; i++) { op.init_loop(); phys(0.02); }
        op.start();
        double t0 = World.t, nextTip = u(18, 30), segEnd = 0, gx = World.x, gy = World.y, back = 1, lastP = 0, arrive = -1, satSince = 0, limT = 0, limDir = 0, nF = 0, nT = 0;
        int seg = 3, shots = World.shots, left = 0; boolean moving = false, auto = q.nextBoolean(); double stillSince = -1;
        Deque<double[]> path = new ArrayDeque<>();
        while (World.t - t0 < 120) {
            double t = World.t - t0;
            // the HIVE
            if (t > nextTip && !World.hiveMoving()) { World.hiveTip(); r.tips++; tipT = World.t; nextTip = t + u(16, 30); }
            // the driver: seg 0 = drive to a point, 1 = stand and shoot, 2 = shoot while driving, 3 = choose
            if (!is("saturated")) satSince = t;
            boolean r2 = false, l1 = false; double fwd = 0, turn = 0;
            int side = World.y > 0 ? 1 : -1;
            if (seg == 3) {
                path.clear();
                boolean other = !World.hiveMoving() && World.hiveUp() != side;
                if (other) {                                     // go round the frame to the other half
                    double ex = World.x > 0 ? 1350 : -1350;
                    path.add(new double[]{ex, side * 700}); path.add(new double[]{ex, -side * 700}); side = -side; r.halves++; arrive = -2;
                } else if (left-- > 0) { path.add(spot(side, 700, 1550)); }
                if (left < 0 || other) { left = 1 + q.nextInt(2); }
                path.add(spot(side, 1050, 1550));
                seg = 0; segEnd = t + 9; double[] g = path.poll(); gx = g[0]; gy = g[1];
            }
            if (seg == 0) {
                l1 = true;
                double dx = gx - World.x, dy = gy - World.y, d = Math.hypot(dx, dy), e = World.wrap(Math.atan2(dy, dx) - World.h);
                back = Math.abs(e) > Math.PI / 2 ? -1 : 1; if (back < 0) e = World.wrap(e + Math.PI);
                turn = Math.max(-0.7, Math.min(0.7, 1.6 * e + Math.copySign(Math.abs(e) > 0.05 ? 0.2 : 0, e)));
                fwd = back * Math.min(1, d / 500) * Math.max(0, Math.cos(e));
                if (d < 90 || t > segEnd) {
                    if (!path.isEmpty() && t <= segEnd) { double[] g = path.poll(); gx = g[0]; gy = g[1]; segEnd = t + 9; }
                    else {
                        boolean open = World.hiveUp() == (World.y > 0 ? 1 : -1) && !World.hiveMoving();
                        if (!open) { seg = 3; }
                        else { moving = q.nextDouble() < 0.4; seg = moving ? 2 : 1; segEnd = t + (moving ? u(1.5, 2.5) : u(2.5, 4));
                               if (arrive == -2) arrive = t; nF = u(-0.55, 0.55); nT = u(-0.25, 0.25); }
                    }
                }
            }
            if (seg == 1 || seg == 2) {
                r2 = true;                                       // R2 held
                if (seg == 1 && limT > 0) { turn = limDir * 0.6; limT -= loopMs / 1000; }
                else if (is("saturated") && t - satSince > 0.35) {                   // screen: "turret at limit - turn robot". Human: reacts after 0.35 s
                    double over = Math.toDegrees(World.wrap(Math.atan2(World.HY - World.py(), World.HX - World.px()) - World.h)) - 56;
                    limDir = over < 51 ? 1 : -1; limT = 0.4; if (seg == 2) seg = 1; segEnd += 0.3; }
                if (seg == 2) { fwd = nF; turn = nT + Math.copySign(0.2, nT); if (Math.abs(World.x) > 1500 || Math.abs(World.y) > 1580 || Math.abs(World.y) < 900) segEnd = -1; }
                if (t > segEnd || World.hiveMoving()) { seg = 3; }
            }
            World.pad.left_stick_y = (float) -fwd; World.pad.right_stick_x = (float) -turn;       // stick right = turn right
            World.pad.right_trigger = r2 ? 1 : 0; World.pad.left_bumper = l1;
            World.pad.triangle = auto && t > 0.3 && t < 0.35;

            op.loop();

            if (Boolean.getBoolean("trace") && t > Double.parseDouble(System.getProperty("from", "0")) && t < Double.parseDouble(System.getProperty("to", "999")) && (int) (t * 5) != (int) ((t - loopMs / 1000) * 5)) System.out.printf(Locale.US, "  t %.1f seg %d have %b search %b tags %.0f cell %d/%d | err true %.0f, own %.0f | deg %.0f tgt %.0f | fx %.0f fy %.0f | x %.0f y %.0f h %.0f | v %.0f w %.0f | trim %.1f slip %.1f | R2 %b%n", t, seg, is("haveAim"), is("searching"), num("tags"), (int) num("cellBase"), World.FIRST_TAG, World.aimErr(), num("target") - num("deg"), num("deg"), num("target"), num("fx"), num("fy"), World.x, World.y, Math.toDegrees(World.h), World.v, Math.toDegrees(World.omega), num("trim"), World.TURRET_SLIP, r2);
            // ---------- score ----------
            double err = Math.abs(World.aimErr()), loop = (loopMs + World.rnd.nextGaussian() * 1.5 + (World.rnd.nextDouble() < hick ? u(20, 60) : 0)) / 1000;
            boolean openSide = World.hiveUp() == (World.y > 0 ? 1 : -1) && !World.hiveMoving();
            int cell = (int) num("cellBase");
            if (openSide && is("haveAim") && cell != World.FIRST_TAG) r.wrongCellLoops++;
            if (r2) { r.r2s += loop; if (seg == 1) r.standS += loop; }
            if (arrive >= 0 && openSide && err < 3) { r.lockS += t - arrive; arrive = -1; }
            else if (arrive >= 0 && t - arrive > 4) { r.lockS += 4; r.neverLocked++; arrive = -1; }
            boolean still = Math.abs(World.v) < 20 && Math.abs(World.omega) < 0.05 && seg == 1 && openSide && !is("saturated");
            if (!still) stillSince = -1; else if (stillSince < 0) stillSince = t;
            if (still && t - stillSince > 1.2) { r.stillLoops++; r.stillErr += err; if (err > 6 && Boolean.getBoolean("bad") && r.stillLoops % 10 == 0) System.out.printf(Locale.US, "    OFFAIM %d t=%.2f err %.1f have %b search %b cell %d want %d tags %.0f holding %b target %.1f deg %.1f true %.1f | y %.0f x %.0f fx %.0f | tip %.1f s ago%n", r.seed, t, err, is("haveAim"), is("searching"), (int) num("cellBase"), World.FIRST_TAG, num("tags"), is("holding"), num("target"), num("deg"), num("deg") + World.aimErr(), World.y, World.x, num("fx"), World.t - tipT); double p = World.m("turret").power;
                double sg = Math.abs(p) < 0.12 ? 0 : Math.signum(p); if (sg != 0 && lastP != 0 && sg != lastP) r.flips++; if (sg != 0) lastP = sg; } else lastP = 0;
            if (World.potV >= World.STOP_HI - 0.002 || World.potV <= World.STOP_LO + 0.002) r.stopS += loop;
            Object off = get("turretOff"); if (off != null && !off.toString().isEmpty() && r.off.isEmpty()) r.off = String.format("%.0fs %s", t, off);
            // physics, ball by ball
            for (int i = 0; i < Math.max(1, Math.round(loop / DT)); i++) {
                World.step(DT); World.deliver();
                if (Math.abs(World.x) > 1650 || Math.abs(World.y) > 1650) {                // the wall
                    World.x = Math.max(-1650, Math.min(1650, World.x)); World.y = Math.max(-1650, Math.min(1650, World.y)); World.v = 0; }
                if (World.shots > shots) { shots = World.shots; ball(r, tofK, seg); }
            }
        }
        r.trimErr = World.TURRET_SLIP - num("trim");
        op.stop();
        return r;
    }

    static double[] spot(int side, double lo, double hi) { double x, y; do { x = u(-1450, 1450); y = side * u(lo, hi); } while (Math.hypot(x - World.HIVE_X, y - side * 342) < 750); return new double[]{x, y}; }
    static void phys(double s) { for (int i = 0; i < s / DT; i++) { World.step(DT); World.deliver(); } }

    static void ball(Res r, double tofK, int seg) {
        double d = World.trueDistCm() / 100, tof = (0.25 + 0.15 * d) * tofK, vb = d * 1000 / tof, a = World.camHeading();
        double ux = vb * Math.cos(a) + World.v * Math.cos(World.h), uy = vb * Math.sin(a) + World.v * Math.sin(World.h);
        double miss = World.wrap(Math.atan2(uy, ux) - Math.atan2(World.HY - World.py(), World.HX - World.px()));
        double lat = Math.abs(d * 1000 * Math.sin(miss));
        // distance: the flywheel speed is for aimDist, the "virtual" distance = seen from a robot that stands still
        double vx = World.HX - World.v * Math.cos(World.h) * tof - World.px(), vy = World.HY - World.v * Math.sin(World.h) * tof - World.py();
        double dErr = Math.abs(num("aimDist") - Math.hypot(vx, vy) / 10);
        boolean side = !World.hiveMoving() && World.hiveUp() == (World.y > 0 ? 1 : -1) && Math.abs(miss) < Math.PI / 2;
        boolean ok = side && lat < 200 && dErr < 25;
        r.balls++; if (ok) r.good++;
        if (!side) r.badSide++; else { if (lat >= 200) r.badAim++; if (dErr >= 25) r.badDist++; }
        if (!ok && Boolean.getBoolean("bad")) System.out.printf(Locale.US, "    BAD %s t=%.2f seg %d: side %b moving %b up %d y %.0f x %.0f | miss %.1f deg lat %.0f mm | aimDist %.0f true %.0f | v %.0f w %.0f | cell %d want %d tags %.0f searching %b trim err %.1f | tip %.2f s ago%n", r.seed, World.t, seg, side, World.hiveMoving(), World.hiveUp(), World.y, World.x, Math.toDegrees(miss), lat, num("aimDist"), Math.hypot(vx, vy) / 10, World.v, Math.toDegrees(World.omega), (int) num("cellBase"), World.FIRST_TAG, num("tags"), is("searching"), World.TURRET_SLIP - num("trim"), World.t - tipT);
        if (seg == 1) { r.stand++; if (ok) r.standGood++; } else if (seg == 2) { r.move++; if (ok) r.moveGood++; }
    }

    public static void main(String[] a) {
        int n = a.length > 0 ? Integer.parseInt(a[0]) : 40; long first = a.length > 1 ? Long.parseLong(a[1]) : 1; boolean verbose = Boolean.getBoolean("v");
        com.qualcomm.robotcore.util.ReadWriteFile.FS.clear();
        TeleopLite.SWAP_INTAKE_STAGIU = false;                   // sim robot config is not swapped
        Res s = new Res(); int offs = 0, worst = 0; List<Res> all = new ArrayList<>(); double lockN = 0;
        for (long k = first; k < first + n; k++) {
            for (Field f : TeleopLite.class.getDeclaredFields()) if (f.getName().equals("trim") || f.getName().equals("trimCal")) try { f.setAccessible(true); f.setDouble(null, 0); } catch (Exception ignored) { }   // app restarted
            // the learned gear error on the robot: none (default) | -Dsaved=good: from the last run of this robot | -Dsaved=stale: from ANOTHER robot
            String sv = System.getProperty("saved", "none");
            if (!sv.equals("stale")) com.qualcomm.robotcore.util.ReadWriteFile.FS.clear();
            SAVED_GOOD = sv.equals("good");
            Res r = match(k, k % 2 == 0); all.add(r);
            s.balls += r.balls; s.good += r.good; s.badSide += r.badSide; s.badAim += r.badAim; s.badDist += r.badDist; s.stand += r.stand; s.standGood += r.standGood;
            s.move += r.move; s.moveGood += r.moveGood; s.tips += r.tips; s.wrongCellLoops += r.wrongCellLoops; s.stillLoops += r.stillLoops; s.stillErr += r.stillErr; s.flips += r.flips;
            s.r2s += r.r2s; s.standS += r.standS; s.lockS += r.lockS; s.halves += r.halves; s.stopS += r.stopS; s.neverLocked += r.neverLocked; s.trimErr += Math.abs(r.trimErr);
            if (!r.off.isEmpty()) offs++;
            if (r.pct() < 60) worst++;
            if (verbose) System.out.printf(Locale.US, "  seed %3d %s: good %3d/%3d (%3.0f %%) side %d aim %d dist %d | wrong CELL %d loops | lock fail %d/%d | still err %.1f | %s | %s%n", k, k % 2 == 0 ? "RED " : "BLUE", r.good, r.balls, r.pct(),
                    r.badSide, r.badAim, r.badDist, r.wrongCellLoops, r.neverLocked, r.halves, r.stillErr / Math.max(1, r.stillLoops), r.robot, r.off);
        }
        all.sort(Comparator.comparingDouble(Res::pct));
        System.out.printf(Locale.US, "MATCHES %d (seeds %d-%d)%n", n, first, first + n - 1);
        System.out.printf(Locale.US, "  GOOD BALLS       %5.1f %%  of %d   (standing %.1f %%, moving %.1f %%)%n", 100.0 * s.good / s.balls, s.balls, 100.0 * s.standGood / Math.max(1, s.stand), 100.0 * s.moveGood / Math.max(1, s.move));
        System.out.printf(Locale.US, "  bad: wrong side %d, aim %d, distance %d%n", s.badSide, s.badAim, s.badDist);
        System.out.printf(Locale.US, "  good balls per match %.1f, per second of R2 %.2f%n", s.good / (double) n, s.good / s.r2s);
        System.out.printf(Locale.US, "  worst match %.0f %%, 10th percentile %.0f %%, matches under 60 %%: %d%n", all.get(0).pct(), all.get(n / 10).pct(), worst);
        System.out.printf(Locale.US, "  aimed at the wrong CELL %.1f s per match%n", s.wrongCellLoops * 0.02 / n);
        System.out.printf(Locale.US, "  new half: on target after %.2f s (4 s = never), never %d of %d%n", s.lockS / Math.max(1, s.halves), s.neverLocked, s.halves);
        System.out.printf(Locale.US, "  standing still: aim error %.2f deg, power reversals %.2f /s%n", s.stillErr / Math.max(1, s.stillLoops), s.flips / Math.max(1, s.stillLoops * 0.02));
        System.out.printf(Locale.US, "  turret switched OFF by a false alarm: %d matches; on a hard stop %.2f s per match; trim error at the end %.1f deg%n", offs, s.stopS / n, s.trimErr / n);
    }
}
