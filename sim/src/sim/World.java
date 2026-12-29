package sim;

import com.qualcomm.hardware.limelightvision.*;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.*;
import java.util.*;

/** Physics world: tank drive, pot turret, flywheel + battery sag, Limelight geometry. Units mm, s, rad. */
public class World {
    public static double t = 0;
    public static Gamepad pad = new Gamepad();
    public static Tele tele = new Tele();
    /** Random seed of every test. -Dseed=5 runs the same tests with other noise: a test that only passes with seed 1 proves nothing. */
    public static long SEED = Long.getLong("seed", 1);
    public static Random rnd = new Random(SEED);

    // ---- truth ----
    public static double x, y, h, v, omega;                 // robot pose (field), forward speed, yaw rate
    public static double potV = 1.1, potW = 0;              // turret pot volts + V/s
    public static final double STOP_LO = 0.53, STOP_HI = 2.00;   // turret hard stops, pot volts (logs: it slams at 1.84 V)
    public static double fly = 0;                           // flywheel tps
    public static double vbat = 12.6, iTot = 0;
    // ---- params ----
    public static double VOC = 12.6, RBAT = 0.04;           // battery open-circuit volts, ohm (battery+wiring)
    public static double CAM_PITCH_TRUE = 25, CAM_FWD = 30, CAM_H = 300;
    public static double TAG_H = 700;                       // tag centers above floor (mm)
    public static double RANGE_SCALE = 1.0;                 // 2.0 = Limelight tag size set to 165.1 instead of 82.55
    public static double ODO_SCALE = 1.0, ODO_HEAD_DRIFT = 0;   // odometry errors (scale, rad/s)
    public static double HX = 0, HY = 0, ROW = 0;           // CELL center (field) + row direction (rad)
    public static int FIRST_TAG = 38;                       // blue audience by default
    public static int SECOND_TAG = 0; public static double HX2 = 0, HY2 = 0;   // the other CELL's first tag + place (0 = none)
    public static int[] OTHER_TAGS = {30, 34, 42};          // other clusters (placed elsewhere)
    public static boolean CAMERA_BLOCKED = false, DEBUG = false;
    // ---- the real HIVE (HIVE_REAL = true): two CELLS on one arm that tips +/-30 deg. Numbers: game manual 9.6 + 9.9 and
    // the tag layout in FTC SDK 12 (AprilTagGameDatabase). The tags are UNDER both CELLS, so from the open side the camera
    // sees the raised CELL's tags AND, behind them, the lowered CELL's tags upside down. ----
    public static boolean HIVE_REAL = false;
    public static double HIVE_X = 0, HIVE_Y = 0, HIVE_Z = 1116.5, HIVE_TILT = Math.toRadians(30), TAG_ARM = 362.6, TAG_UNDER = 56;
    public static double hivePhi = 0, hiveGoal = 0;         // < 0: audience CELL up (at -y), > 0: far CELL up (+y)
    public static int AUD_TAG = 38, FAR_TAG = 42;           // blue. Red: 34, 30
    public static boolean SEE_LOWERED = true;               // false: the camera never detects the lowered CELL's tags
    public static double RES_X = 640, MIN_TAG_PX = 0, MAX_VIEW_DEG = 65;   // smaller or flatter tags are not detected
    /** Put the hive at rest with this CELL up (-1 audience, +1 far). */
    public static void hiveSet(int up){ HIVE_REAL = true; hivePhi = hiveGoal = up * HIVE_TILT; hiveTruth(); }
    /** The HIVE tips: ~0.8 s to the other side. */
    public static void hiveTip(){ hiveGoal = -hiveGoal; }
    public static boolean hiveMoving(){ return hivePhi != hiveGoal; }
    public static int hiveUp(){ return hiveGoal > 0 ? 1 : -1; }
    static double[] hiveTag(int side, int i){               // tag i (0 = lowest ID) of the CELL on that side -> field x, y, height
        double[] off = {-165.1,-69.85,69.85,165.1}; double yy = side*TAG_ARM, z = -TAG_UNDER, c = Math.cos(hivePhi), s = Math.sin(hivePhi);
        return new double[]{HIVE_X - side*off[i], HIVE_Y + yy*c - z*s, HIVE_Z + yy*s + z*c}; }
    static void hiveTruth(){ int up = hiveUp(); double keep = hivePhi; hivePhi = hiveGoal; double[] a = hiveTag(up,1), b = hiveTag(up,2); hivePhi = keep;
        HX = (a[0]+b[0])/2; HY = (a[1]+b[1])/2; ROW = up < 0 ? 0 : Math.PI; FIRST_TAG = up < 0 ? AUD_TAG : FAR_TAG; }
    public static double BAD_FRAMES = 0;                    // share of camera frames that are wrong (range +/-25 %, angle +/-6 deg)
    public static double FOV_X = 27.25, FOV_Y = 21, MAX_RANGE = 3500, FPS = 40;
    public static double DRIVE_MAX = 1500, TRACK = 380;     // mm/s at 12 V, track width
    public static double DRIVE_FRIC = 0.05, TURN_FRIC = 0.25;  // power lost to friction (skid-steer turning is hard)
    public static double TURRET_GAIN = 2.5, TURRET_TAU = 0.05, DRIVE_TAU_S = 0.12;                 // V/s at power 1 (pot space)
    // dead time from turret power to motion (hub, motor, gear play). The match logs: DELAY + TAU = 50-60 ms, and the
    // DELAY is what makes a too-strong turret loop shake. LiteTest uses the logs' turret (LiteTest.place).
    public static double TURRET_DELAY = 0;
    private static final double[] turretCmd = new double[1024]; private static int turretK;
    public static double FLY_VPV = 183, FLY_FRIC_V = 0.4, FLY_TAU = 0.6;  // tps per volt, friction volts, time const
    public static double FLY_NOISE = 5, FLY_LAG = 0;                      // encoder speed: noise (tps, 1 sigma), lag (s)
    public static double flyMeas = 0;

    // ---- odometry frame ----
    static double ox, oy, oh, odx, ody, odh;               // origin at reset, odometry reading
    public static void odoReset(){ ox = x; oy = y; oh = h; odx = ody = odh = 0; }
    /** Bad Pinpoint reads (match logs): for one loop X, Y or the heading is 0 or garbage; the driver flags about half of them. */
    public static double ODO_GLITCH = 0;                   // part of the reads that are bad
    static double gx, gy, gh;
    public static void odoRead(){
        gx = odx; gy = ody; gh = odh;
        if (ODO_GLITCH > 0 && rnd.nextDouble() < ODO_GLITCH) {
            int k = rnd.nextInt(3);
            if (k == 0) gx = 0; else if (k == 1) gy = 0; else gh = odh + (rnd.nextBoolean() ? 1 : -1) * (0.3 + 1.7 * rnd.nextDouble());
            ODO_BAD_READ = rnd.nextBoolean();
        } else if (ODO_GLITCH > 0) ODO_BAD_READ = false;
    }
    public static Pose2D odoPose(){ return new Pose2D(gx, gy, wrap(gh)); }

    // ---- shots ----
    public static int shots = 0; public static List<Double> shotPct = new ArrayList<>(); public static double feedT = 0;
    public static double lastTarget = 0, shotAimMax = 0;

    // ---- devices ----
    public static class Motor implements DcMotorEx {
        public String name; public double power, amps; public Direction dir = Direction.FORWARD; public ZeroPowerBehavior zpb = ZeroPowerBehavior.FLOAT;
        Motor(String n){name=n;}
        public void setDirection(Direction d){dir=d;} public void setPower(double p){power=Math.max(-1,Math.min(1,p));} public double getPower(){return power;}
        public void setMode(RunMode m){} public void setZeroPowerBehavior(ZeroPowerBehavior z){zpb=z;}
        public double getVelocity(){ return (FLY_LAG > 0 ? flyMeas : fly) + rnd.nextGaussian()*FLY_NOISE; }
        public double getCurrent(org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit u){ return amps + rnd.nextGaussian()*0.1; }
    }
    public static Map<String,Object> dev = new HashMap<>();
    public static VoltageSensor battery = () -> vbat + rnd.nextGaussian()*0.02;
    public static LLResult llLatest = null;
    static double nextFrame = 0;
    static { for (String n : new String[]{"stanga","dreapta","intake","stagiu","turret","turelaD","turelaS"}) dev.put(n, new Motor(n));
             dev.put("potTurela", new AnalogInput()); dev.put("limelight", new Limelight3A());
             dev.put("imu", new com.qualcomm.robotcore.hardware.IMU()); dev.put("pinpoint", new com.qualcomm.hardware.gobilda.GoBildaPinpointDriver()); }
    public static double hubYaw(){ return h; }
    public static Object device(String n){ Object o = dev.get(n); if (o == null) throw new RuntimeException("no device " + n); return o; }
    public static Motor m(String n){ return (Motor) dev.get(n); }

    public static int POT_MODE = 0;            // 0 good, 1 random spikes (bad contact), 2 dead (reads 0 V), 3 small 1-loop spikes
    public static double POT_SPIKES = 0.02;    // POT_MODE 3: part of the loops with a spike
    public static double POT_OFFSET = 0;       // slipped pot: reads this many volts off (smoothly)
    public static double POT_NOISE = 0.002;    // V, pot noise (1 sigma)
    public static double TURRET_STATIC = 0;    // power to break a STOPPED turret free (stiction; 0 = same as FRIC)
    public static double TURRET_FRIC = 0.08;   // turret power lost to friction (stiff turret: 0.3)
    public static double LL_TIME_ERR = 0;      // s: pictures really taken this much earlier than the Limelight says
    public static boolean TURRET_BACKWARDS = false, TURRET_JAMMED = false, ODO_FROZEN = false, ODO_FAULT = false;
    public static double potVolts(){
        if (POT_MODE == 2) return 0.0;
        if (POT_MODE == 1 && rnd.nextDouble() < 0.08) return potV + (rnd.nextBoolean() ? 1 : -1) * (0.5 + rnd.nextDouble());
        if (POT_MODE == 3 && rnd.nextDouble() < POT_SPIKES) return potV + (rnd.nextBoolean() ? 1 : -1) * (0.05 + 0.1 * rnd.nextDouble());   // logs: 0.02-0.16 V
        return potV + POT_OFFSET + rnd.nextGaussian()*POT_NOISE; }

    // ---- turret angle model = same pot formula as the code (assumes calibration is right) ----
    public static double V_FRONT = 0.750, V_CENTER = 1.146, V_BACK = 1.648; public static boolean LATERAL_IS_LEFT = false;
    public static double turretDeg(double volts){
        double p = potAngleDeg(volts), pC = potAngleDeg(V_CENTER);
        double old = p <= pC ? (p - pC) / (pC - potAngleDeg(V_BACK)) * 90.0 : (p - pC) / (potAngleDeg(V_FRONT) - pC) * 90.0;
        double d = 90.0 - old; return LATERAL_IS_LEFT ? d : -d; }
    static double potAngleDeg(double volts){ if (volts < 1e-3) return 270.0; double b = 270.0*volts+445.5, c = 120285.0-36450.0*volts; return (b-Math.sqrt(b*b-4.0*volts*c))/(2.0*volts); }

    /** Turret pivot ahead of the odometry point (mm); pot gear slipped: the turret really points this many deg left of the pot angle. */
    public static double PIVOT_FWD = 0, TURRET_SLIP = 0;
    public static double px(){ return x + PIVOT_FWD * Math.cos(h); }
    public static double py(){ return y + PIVOT_FWD * Math.sin(h); }
    public static double camHeading(){ return h + Math.toRadians(turretDeg(potV) + TURRET_SLIP); }
    /** Put the robot at a logged pose (Fit replay). o* = what the Pinpoint reports. */
    public static void ride(double nx, double ny, double nh, double nv, double nw, double volts){ x = nx; y = ny; h = nh; v = nv; omega = nw; vbat = volts; }
    public static void rideOdo(double rx, double ry, double rh, boolean fault){ odx = rx; ody = ry; odh = rh; ODO_BAD_READ = fault; }
    public static boolean ODO_BAD_READ = false;
    public static double[] tagPos(int i){ double[] off = {-165.1,-69.85,69.85,165.1}; return new double[]{HX + off[i]*Math.cos(ROW), HY + off[i]*Math.sin(ROW)}; }

    /** True aim error (deg) = turret direction vs direction pivot -> CELL center. */
    public static double aimErr(){ double want = Math.atan2(HY - py(), HX - px()); return Math.toDegrees(wrap(want - camHeading())); }
    public static double trueDistCm(){ return Math.hypot(HX - px(), HY - py()) / 10.0; }

    // ---- physics step ----
    public static void step(double dt){
        // battery
        // physical motor power = logical power, flipped by REVERSE; the two sides are mirror-mounted:
        // forward needs left motor -1 and right motor +1 (auto: stanga REVERSE; teleop: dreapta REVERSE)
        double pl = m("stanga").power * (m("stanga").dir == DcMotorSimple.Direction.REVERSE ? -1 : 1);
        double pr = m("dreapta").power * (m("dreapta").dir == DcMotorSimple.Direction.REVERSE ? -1 : 1);
        double vL = -pl, vR = pr;
        double cmdL = vL, cmdR = vR;                                   // applied (for the motor current)
        // skid-steer friction: turning in place needs TURN_FRIC power before the robot turns, driving DRIVE_FRIC
        double cm = (vL + vR) / 2, df = (vR - vL) / 2;
        cm = Math.signum(cm) * Math.max(0, Math.abs(cm) - DRIVE_FRIC);
        df = Math.signum(df) * Math.max(0, Math.abs(df) - TURN_FRIC);
        vL = cm - df; vR = cm + df;
        double sp = DRIVE_MAX / 12.0;                                   // mm/s per volt
        double tl = vL*vbat*sp, tr = vR*vbat*sp;                       // target side speeds
        double l = v - omega*TRACK/2, r = v + omega*TRACK/2;
        l += (tl - l) * dt / DRIVE_TAU_S; r += (tr - r) * dt / DRIVE_TAU_S;
        v = (l + r) / 2; omega = (r - l) / TRACK;
        double iL = cmdL == 0 ? 0 : 2*Math.abs(cmdL*vbat - l/sp)/1.3, iR = cmdR == 0 ? 0 : 2*Math.abs(cmdR*vbat - r/sp)/1.3;   // 0 power = brake, no battery current
        m("stanga").amps = iL; m("dreapta").amps = iR;
        double iDrive = iL + iR;
        x += v*Math.cos(h)*dt; y += v*Math.sin(h)*dt; h = wrap(h + omega*dt);
        // odometry (in reset frame, with errors)
        double dxr = v*Math.cos(h)*dt*ODO_SCALE, dyr = v*Math.sin(h)*dt*ODO_SCALE;
        double c = Math.cos(-oh), s = Math.sin(-oh);
        if (!ODO_FROZEN) { odx += dxr*c - dyr*s; ody += dxr*s + dyr*c; odh = wrap(h - oh + ODO_HEAD_DRIFT*t); }
        // turret
        turretCmd[turretK++ & 1023] = m("turret").power;               // power history (dead time)
        double p = turretCmd[(turretK - 1 - (int) Math.round(TURRET_DELAY / dt)) & 1023] * (TURRET_BACKWARDS ? -1 : 1); double pe = Math.abs(p) < TURRET_FRIC ? 0 : p - Math.copySign(TURRET_FRIC, p);
        boolean stuckNow = TURRET_STATIC > TURRET_FRIC && Math.abs(potW) < 0.01 && Math.abs(p) < TURRET_STATIC;   // stopped: stiction holds it
        if (stuckNow) { pe = 0; potW = 0; }
        potW += (pe*TURRET_GAIN*vbat/12 - potW) * dt / TURRET_TAU;
        if (TURRET_JAMMED) potW = 0;
        potV += potW*dt; if (potV < STOP_LO) { potV = STOP_LO; potW = 0; } if (potV > STOP_HI) { potV = STOP_HI; potW = 0; }
        double iTur = Math.abs(p)*4;
        // flywheel (turelaD/S share one wheel)
        double pf = m("turelaD").power;
        double emf = fly / FLY_VPV;
        double drive = pf*vbat;
        if (pf == 0 && m("turelaD").zpb == DcMotor.ZeroPowerBehavior.FLOAT) fly -= Math.signum(fly) * FLY_FRIC_V * FLY_VPV / FLY_TAU * dt;   // coast
        else fly += ((drive - FLY_FRIC_V*Math.signum(fly) ) * FLY_VPV - fly) * dt / FLY_TAU;                                                   // drive / brake
        if (fly < 0 && pf <= 0) fly = Math.max(fly, 0);
        flyMeas = FLY_LAG <= 0 ? fly : flyMeas + (fly - flyMeas) * Math.min(1, dt / FLY_LAG);
        double iFly = 2*Math.max(0, drive - emf)/1.3;
        m("turelaD").amps = iFly / 2; m("turelaS").amps = iFly / 2;
        m("intake").amps = Math.abs(m("intake").power) * 1.5; m("stagiu").amps = Math.abs(m("stagiu").power) * 1.5;
        // feeder -> shots: a ball leaves after 80 ms of feeding, next ball 250 ms later
        double iFeed = (Math.abs(m("intake").power) + Math.abs(m("stagiu").power))*1.5;
        if (m("stagiu").power > 0.5) { feedT += dt; if (feedT > 0.08) { if (DEBUG) System.out.printf("      shot t=%.2f aimErr=%.2f turretVel=%.0f deg/s omega=%.0f deg/s%n", t, aimErr(), potW*(turretDeg(potV+0.001)-turretDeg(potV))/0.001, Math.toDegrees(omega)); shots++; shotAimMax = Math.max(shotAimMax, Math.abs(aimErr())); shotPct.add(lastTarget > 0 ? fly/lastTarget*100 : 0); fly *= 0.94; feedT = -0.25; } }
        else feedT = Math.min(feedT, 0) ;
        if (m("stagiu").power <= 0.5 && feedT < 0) feedT = Math.min(0, feedT + dt);
        iTot = iDrive + iTur + iFly + iFeed + 1.0;
        vbat = VOC - RBAT*iTot;
        if (HIVE_REAL && hivePhi != hiveGoal) {                          // tipping
            double st = 2*HIVE_TILT/0.8*dt, e = hiveGoal - hivePhi; hivePhi = Math.abs(e) <= st ? hiveGoal : hivePhi + Math.copySign(st, e); hiveTruth(); }
        // limelight frames
        if (t >= nextFrame) { nextFrame = t + 1.0/FPS; frame(); }
        t += dt;
    }

    static List<double[]> pend = new ArrayList<>();   // frames waiting to be delivered (tCap, result)
    static List<LLResult> pendR = new ArrayList<>();
    static void frame(){
        LLResult r = new LLResult(); r.tFrame = t + LL_TIME_ERR;   // reported capture time (can be wrong)
        if (!CAMERA_BLOCKED) {
            double ch = camHeading(), cxp = px() + CAM_FWD*Math.cos(ch), cyp = py() + CAM_FWD*Math.sin(ch);
            double pr = Math.toRadians(CAM_PITCH_TRUE);
            boolean bad = BAD_FRAMES > 0 && rnd.nextDouble() < BAD_FRAMES; double badScale = bad ? 1 + (rnd.nextBoolean() ? 0.25 : -0.25) : 1, badTx = bad ? (rnd.nextBoolean() ? 6 : -6) : 0;   // bad frame: range + angle off
            if (HIVE_REAL) for (int side = -1; side <= 1; side += 2) for (int i = 0; i < 4; i++) {
                double[] q = hiveTag(side, i); double dx = q[0] - cxp, dy = q[1] - cyp, dz = q[2] - CAM_H;
                double f = dx*Math.cos(ch) + dy*Math.sin(ch), lft = -dx*Math.sin(ch) + dy*Math.cos(ch);
                double zc = f*Math.cos(pr) + dz*Math.sin(pr), up = -f*Math.sin(pr) + dz*Math.cos(pr), xc = -lft;
                if (zc <= 0 || !SEE_LOWERED && side * hivePhi < 0) continue;
                double tx = Math.toDegrees(Math.atan2(xc, zc)), ty = Math.toDegrees(Math.atan2(up, zc)), range = Math.sqrt(dx*dx + dy*dy + dz*dz);
                double cosView = -(dy*Math.sin(hivePhi) - dz*Math.cos(hivePhi)) / range;                 // tag faces down: normal (0, sin, -cos)
                double px = 82.55 * cosView / zc * RES_X / (2*Math.tan(Math.toRadians(27.25)));          // the short side in the picture
                if (Math.abs(tx) > FOV_X - 1.5 || Math.abs(ty) > FOV_Y - 1.5 || range > MAX_RANGE || cosView < Math.cos(Math.toRadians(MAX_VIEW_DEG)) || px < MIN_TAG_PX) continue;
                double rs = RANGE_SCALE * (1 + rnd.nextGaussian()*0.01) * badScale;
                LLResultTypes.FiducialResult fr = new LLResultTypes.FiducialResult();
                fr.id = (side < 0 ? AUD_TAG : FAR_TAG) + i; fr.tx = tx + badTx + rnd.nextGaussian()*0.1; fr.ty = ty + rnd.nextGaussian()*0.1;
                fr.p = new Position(xc*rs, -up*rs, zc*rs);
                r.fid.add(fr);
            }
            List<int[]> all = new ArrayList<>();
            if (!HIVE_REAL) for (int i = 0; i < 4; i++) all.add(new int[]{FIRST_TAG + i, i, 0});
            if (!HIVE_REAL) for (int base : OTHER_TAGS) for (int i = 0; i < 4; i++) all.add(new int[]{base + i, i, 1});
            for (int[] tg : all) {
                double tx0, ty0;
                if (tg[2] == 0) { double[] q = tagPos(tg[1]); tx0 = q[0]; ty0 = q[1]; }
                else if (tg[0] - tg[1] == SECOND_TAG) { tx0 = HX2 + tagPos(tg[1])[0] - HX; ty0 = HY2; }   // the alliance's other CELL
                else { tx0 = tagPos(tg[1])[0] + 3000; ty0 = tagPos(tg[1])[1] + 2000; }      // other clusters far away
                double dx = tx0 - cxp, dy = ty0 - cyp, dz = TAG_H - CAM_H;
                double f = dx*Math.cos(ch) + dy*Math.sin(ch), lft = -dx*Math.sin(ch) + dy*Math.cos(ch);
                double zc = f*Math.cos(pr) + dz*Math.sin(pr), up = -f*Math.sin(pr) + dz*Math.cos(pr), xc = -lft;
                if (zc <= 0) continue;
                double tx = Math.toDegrees(Math.atan2(xc, zc)), ty = Math.toDegrees(Math.atan2(up, zc));
                double range = Math.sqrt(dx*dx + dy*dy + dz*dz);
                if (Math.abs(tx) > FOV_X || Math.abs(ty) > FOV_Y || range > MAX_RANGE) continue;
                double rs = RANGE_SCALE * (1 + rnd.nextGaussian()*0.01) * badScale;
                LLResultTypes.FiducialResult fr = new LLResultTypes.FiducialResult();
                fr.id = tg[0]; fr.tx = tx + badTx + rnd.nextGaussian()*0.1; fr.ty = ty + rnd.nextGaussian()*0.1;
                fr.p = new Position(xc*rs, -up*rs, zc*rs);
                r.fid.add(fr);
            }
        }
        pend.add(new double[]{t}); pendR.add(r);
        // deliver after 20 ms (capture + targeting latency)
    }
    /** true = like the real Limelight3A class: the hub asks for the newest result every 10 ms, and getStaleness() counts from the
     *  last ASK, not from the picture (SDK 12, LLResult.setControlHubTimeStamp). A repeated picture looks fresh again. */
    public static boolean LL_POLL = false; public static double pollT = 0;
    public static boolean CAMERA_DEAD = false;              // no new pictures at all (cable, Limelight reboot)
    public static void deliver(){
        if (CAMERA_DEAD) return;
        if (LL_POLL) { if (t - pollT < 0.010) return; pollT = t; }
        while (!pend.isEmpty() && t - pend.get(0)[0] >= 0.020) { llLatest = pendR.get(0); pend.remove(0); pendR.remove(0); }
    }

    public static double wrap(double a){ return Math.atan2(Math.sin(a), Math.cos(a)); }

    public static void reset(){
        t = 0; x = y = h = v = omega = 0; potV = 1.1; potW = 0; fly = 0; flyMeas = 0; FLY_NOISE = 5; FLY_LAG = 0; vbat = VOC; iTot = 0; nextFrame = 0; llLatest = null;
        pend.clear(); pendR.clear(); shots = 0; shotAimMax = 0; shotPct.clear(); feedT = 0; pad = new Gamepad(); tele = new Tele(); rnd = new Random(SEED);
        for (Object o : dev.values()) if (o instanceof Motor) { ((Motor) o).power = 0; ((Motor) o).dir = DcMotorSimple.Direction.FORWARD; ((Motor) o).amps = 0; ((Motor) o).zpb = DcMotor.ZeroPowerBehavior.FLOAT; }
        if (HIVE_REAL) { HIVE_REAL = false; HX = HY = ROW = 0; FIRST_TAG = 38; }
        RES_X = 640; MIN_TAG_PX = 0; SEE_LOWERED = true; LL_POLL = false; pollT = 0; FPS = 40; CAMERA_DEAD = false; POT_SPIKES = 0.02;
        CAMERA_BLOCKED = false; SECOND_TAG = 0; PIVOT_FWD = 0; TURRET_SLIP = 0; ODO_BAD_READ = false; ODO_GLITCH = 0; java.util.Arrays.fill(turretCmd, 0); turretK = 0;
        POT_MODE = 0; POT_OFFSET = 0; POT_NOISE = 0.002; TURRET_STATIC = 0; BAD_FRAMES = 0; TURRET_FRIC = 0.08; LL_TIME_ERR = 0; TURRET_JAMMED = false; TURRET_BACKWARDS = false; ODO_FROZEN = false; ODO_FAULT = false;
        applyFit(); vbat = VOC;
    }

    /** Robot values measured from a match log (sim/fit.sh writes sim/fit.properties). Empty = the defaults above. */
    public static java.util.Properties FIT = new java.util.Properties();
    static {
        String f = System.getProperty("fit", "fit.properties");
        try (java.io.FileReader r = new java.io.FileReader(f)) { FIT.load(r); } catch (Exception ignored) { }
    }
    public static void applyFit() {
        for (String k : FIT.stringPropertyNames()) {
            try { World.class.getField(k).setDouble(null, Double.parseDouble(FIT.getProperty(k).trim())); } catch (Exception ignored) { }
        }
    }

    public static class Tele implements Telemetry {
        public Map<String,String> last = new LinkedHashMap<>(), cur = new LinkedHashMap<>(); public List<String> lines = new ArrayList<>(), curLines = new ArrayList<>();
        public Object addData(String c,Object v){cur.put(c,String.valueOf(v));return null;}
        public Object addData(String c,String f,Object... a){cur.put(c,String.format(f,a));return null;}
        public Object addLine(String s){curLines.add(s);return null;}
        public boolean update(){last=cur;lines=curLines;cur=new LinkedHashMap<>();curLines=new ArrayList<>();return true;}
    }
}
