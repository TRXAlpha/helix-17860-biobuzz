package sim3d;

import java.lang.reflect.Field;
import java.util.*;
import sim.World;

/** The REAL AUTO AUDIENCE in the 3D sim, many times, every time with other small errors. ./check.sh auto 20 [show]
 *  -Dstart=20   the people put the robot down up to 20 mm / 2 deg wrong     -Dkind=3 / 4   Pinpoint heading dead / no data at all     -Dvolt=12.2 */
public class Auto {
    public static void main(String[] a) throws Exception {
        int n = a.length > 0 ? Integer.parseInt(a[0]) : 20; boolean show = a.length > 1; double bad = Double.parseDouble(System.getProperty("start", "15")); int kind = Integer.getInteger("kind", 0); double volt = Double.parseDouble(System.getProperty("volt", "0"));
        for (String q : new String[]{"JIGGLE", "GARDEN_Y", "SLOW", "PARK_AT_S", "JIGGLES", "FEED_S", "NON_STOP"}) if (System.getProperty(q) != null) { Field w = Class.forName("org.firstinspires.ftc.teamcode.teleop.lite.AutoAudience").getField(q); if (w.getType() == boolean.class) w.setBoolean(null, Boolean.getBoolean(q)); else if (w.getType() == int.class) w.setInt(null, Integer.getInteger(q)); else w.setDouble(null, Double.parseDouble(System.getProperty(q))); }     // -DJIGGLES=2: try another number
        boolean far = Boolean.getBoolean("far"); double tipAt = Double.parseDouble(System.getProperty("tip", "4"));   // -Dfar=true: the other side of the HIVE. A partner puts 4 POLLEN in at -Dtip=4 s (99 = no partner)
        Sim.init(); double voc = volt > 0 ? volt : P.VOC; double[] sum = new double[9]; int parks = 0; Random r = new Random(Long.getLong("seed", 1));
        for (int i = 0; i < n; i++) {
            Sim.blue = i % 2 == 1; P.VOC = voc - 0.5 * r.nextDouble(); World.freezeAt = 1e18;
            Class<?> k = Class.forName("org.firstinspires.ftc.teamcode.teleop.lite." + (far ? Sim.blue ? "AutoAudienceBlue" : "AutoFarRed" : Sim.blue ? "AutoFarBlue" : "AutoAudienceRed"));
            Sim.play("match", null, "", k, "auto"); double dx = (r.nextDouble() * 2 - 1) * bad / 1000, dh = Math.toRadians((r.nextDouble() * 2 - 1) * bad / 10), dy = r.nextDouble() * bad / 1000 * (Sim.blue ? -1 : 1);
            Sim.ph.placeRobot(Sim.ph.rx + dx, Sim.ph.ry + dy + (Sim.blue ? -0.42 : 0.42) * Math.abs(dh), Sim.ph.rh + dh); World.odoLift();
            if (kind > 0) { World.freezeKind = kind; World.freezeAt = World.t + 1.0; }
            double t0 = World.t + 1.2, shotEnd = 0, bump = 0, lastPrint = 0; int g0 = Sim.score()[4]; String path = "", what = ""; double[] at = new double[3]; int s1 = -1;
            Field st = Class.forName("org.firstinspires.ftc.teamcode.teleop.lite.AutoAudience").getDeclaredField("step"); st.setAccessible(true); int step = -1; double parkT = 99; int given = far ? 0 : 4; double when = tipAt + 2 * r.nextDouble();
            while (Sim.phase == Sim.AUTO) {
                Sim.tick(); double t = World.t - t0; if (given < 4 && t > when + given * 0.4) partner(given++); if (Sim.op == null) break; bump = Math.max(bump, Sim.ph.bumps); Sim.ph.bumps = 0;
                int q = st.getInt(Sim.op); double sg = Sim.blue ? -1 : 1, X = (sg * Sim.ph.rx + Phys.HALF) * 1000, Y = (sg * Sim.ph.ry + Phys.HALF) * 1000;
                if (q != step) { path += String.format(Locale.US, " %d@%.1f(%.0f,%.0f,%.0f)", q, t, X, Y, Math.toDegrees(World.wrap(Sim.ph.rh + (Sim.blue ? Math.PI : 0)))); step = q; if ((q == 3) && s1 < 0) s1 = Sim.hits; if (q == 14) parkT = t; }
                at[0] = X; at[1] = Y; if (Sim.phase == Sim.AUTO && World.t - t0 > 29.95) { }
            }
            for (int j = 0; j < 1500; j++) Sim.tick();
            int[] s = Sim.score(); parks += Sim.autoPark ? 1 : 0; double[] v = {s[0], Sim.autoTips, Sim.shots, Sim.hits, s1, Sim.picked, parkT, bump, Sim.autoPark ? 1 : 0}; for (int j = 0; j < 9; j++) sum[j] += v[j] / n;
            if (show || !Sim.autoPark) System.out.printf(Locale.US, "%s tips %d, shots %d in %d (first stop %d), took %d, parked %b at %.1f s%s tip %s |%s%n", Sim.blue ? "BLUE" : "RED ", Sim.autoTips, Sim.shots, Sim.hits, s1, Sim.picked, Sim.autoPark, parkT, Sim.error.isEmpty() ? "" : " ERROR " + Sim.error, Sim.tipT, path);
        }
        System.out.printf(Locale.US, "AUTO x %d: tips %.2f, shots %.1f, in %.1f (first stop %.1f), balls taken %.1f, PARK %d of %d, done at %.1f s%n", n, sum[1], sum[2], sum[3], sum[4], sum[5], parks, n, sum[6]);
    }
    /** The partner's ball number i falls into our raised CELL. It is one of the 4 that lie in the LOADING ZONE when there is no partner. */
    static void partner(int i) {
        int me = Sim.blue ? 1 : 0, u = Sim.ph.up[me]; double sg = Sim.blue ? -1 : 1;
        for (Phys.Ball b : Sim.ph.balls) if (b.state == Phys.FREE && b.color == Phys.YELLOW && b.z < 0.1 && b.x * sg < -1.55 && b.y * sg > 0.6 && b.y * sg < 1.25) {
            double q = Phys.POLLEN_R, hy = u * (Phys.C_IN + 0.12), hz = Phys.C_FLOOR + q + 0.12, c = Math.cos(Sim.ph.phi[me]), s = Math.sin(Sim.ph.phi[me]);
            b.at((me == 0 ? -1 : 1) * (Phys.HIVE_X + (i % 2 - 0.5) * 0.15), hy * c - hz * s, Phys.PIVOT_Z + hy * s + hz * c); return;
        }
    }
}
