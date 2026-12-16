package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/*
 * Distance (cm) -> flywheel speed (ticks/s) table. Saved on the robot as FIRST/settings/shot_table.csv.
 * SHOT MAP CALIB fills it. Teleop / auto:
 *
 *   ShotTable.load();                               // init
 *   double s = ShotTable.speedFor(distCm);          // NaN if the table is empty
 *   fw.setTarget(Double.isNaN(s) ? Calib.SHOT_SPEED : s);
 *
 * Between points: straight line. Outside the table: the end value (no guessing past what you tested).
 */
public class ShotTable {
    public static final String FILE_NAME = "shot_table.csv";
    public static double MERGE_CM = 3;                 // a new point this close to an old one replaces it

    private static final List<double[]> pts = new ArrayList<>();   // {cm, speed}, sorted by cm

    public static boolean load() {
        pts.clear();
        try {
            File f = AppUtil.getInstance().getSettingsFile(FILE_NAME);
            if (!f.exists()) return false;
            for (String line : ReadWriteFile.readFile(f).split("\n")) {
                line = line.trim();
                if (line.isEmpty() || line.startsWith("#")) continue;
                String[] p = line.split(",");
                if (p.length < 2) continue;
                insert(Double.parseDouble(p[0].trim()), Double.parseDouble(p[1].trim()));
            }
        } catch (Exception e) {
            pts.clear();
        }
        return !pts.isEmpty();
    }

    public static void save() {
        StringBuilder sb = new StringBuilder("# distance_cm,speed_tps\n");
        for (double[] p : pts) sb.append(String.format(Locale.US, "%.1f,%.0f\n", p[0], p[1]));
        ReadWriteFile.writeFile(AppUtil.getInstance().getSettingsFile(FILE_NAME), sb.toString());
    }

    /** Adds a point, or replaces the old point within MERGE_CM. */
    public static void put(double cm, double speed) {
        for (int i = 0; i < pts.size(); i++) {
            if (Math.abs(pts.get(i)[0] - cm) <= MERGE_CM) { pts.remove(i); break; }
        }
        insert(cm, speed);
    }

    /** Removes the point nearest to cm, if within maxCm. Returns true if one was removed. */
    public static boolean removeNearest(double cm, double maxCm) {
        int best = -1;
        for (int i = 0; i < pts.size(); i++) {
            double e = Math.abs(pts.get(i)[0] - cm);
            if (e <= maxCm && (best < 0 || e < Math.abs(pts.get(best)[0] - cm))) best = i;
        }
        if (best < 0) return false;
        pts.remove(best);
        return true;
    }

    public static double speedFor(double cm) {
        if (pts.isEmpty() || Double.isNaN(cm)) return Double.NaN;
        if (cm <= pts.get(0)[0]) return pts.get(0)[1];
        double[] last = pts.get(pts.size() - 1);
        if (cm >= last[0]) return last[1];
        for (int i = 1; i < pts.size(); i++) {
            double[] a = pts.get(i - 1), b = pts.get(i);
            if (cm <= b[0]) return a[1] + (b[1] - a[1]) * (cm - a[0]) / (b[0] - a[0]);
        }
        return last[1];
    }

    public static int size() { return pts.size(); }

    /** true if cm is inside the tested range (no clamping needed). */
    public static boolean inRange(double cm) {
        return pts.size() >= 2 && cm >= pts.get(0)[0] && cm <= pts.get(pts.size() - 1)[0];
    }

    public static List<String> lines() {
        List<String> out = new ArrayList<>();
        for (double[] p : pts) out.add(String.format(Locale.US, "%5.1f cm -> %4.0f", p[0], p[1]));
        return out;
    }

    private static void insert(double cm, double speed) {
        int i = 0;
        while (i < pts.size() && pts.get(i)[0] < cm) i++;
        pts.add(i, new double[]{cm, speed});
    }
}
