package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.ArrayList;
import java.util.List;

/*
 * HIVE CELL center from its 4-tag AprilTag cluster (game manual 9.9). Same math in teleop and calibration.
 *   1. Each tag -> point on the floor, from the camera (range, tx, ty, camera pitch).
 *   2. Row direction from the two outermost tags seen (else: assume the row faces the camera).
 *   3. Center = average of (tag point - tag offset along the row). Works with 1 to 4 tags.
 */
@Config
public class CellVision {
    public static double CAM_FWD_MM = 30;                               // lens ahead of the turret pivot
    public static double TAG_OUTER_MM = 165.1, TAG_INNER_MM = 69.85;    // tag centers from the cluster center
    public static double MIN_RANGE_MM = 200, MAX_RANGE_MM = 6000;       // outside = bad detection

    /** One tag: cluster base id, index 0..3 in the cluster, raw Limelight range (mm), tx, ty (deg). */
    public static class Tag {
        public final int base, i;
        public final double range, tx, ty;
        public Tag(int base, int i, double range, double tx, double ty) {
            this.base = base; this.i = i; this.range = range; this.tx = tx; this.ty = ty;
        }
    }

    /** Tags of the cluster (one of the given base ids) with the most tags in this frame. Empty if none.
     *  A LOWERED CELL (see upsideDown) is skipped: never aim at it, never calibrate on it. */
    public static List<Tag> tags(LLResult r, int... bases) {
        List<Tag> best = new ArrayList<>();
        for (int base : bases) {
            List<Tag> now = cluster(r, base);
            if (now.size() > best.size() && !upsideDown(now)) best = now;
        }
        return best;
    }

    /** All tags of one cluster in this frame. */
    private static List<Tag> cluster(LLResult r, int base) {
        List<Tag> now = new ArrayList<>();
        boolean[] has = new boolean[4];
        for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
            int i = f.getFiducialId() - base;
            if (i < 0 || i > 3 || has[i]) continue;
            Position p = f.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.MM);
            double range = Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
            if (range < MIN_RANGE_MM || range > MAX_RANGE_MM) continue;
            has[i] = true;
            now.add(new Tag(base, i, range, f.getTargetXDegrees(), f.getTargetYDegrees()));
        }
        return now;
    }

    // ===================== which CELL is up? =====================
    // The tags are UNDER both CELLS. From the open side of the HIVE the camera sees the raised CELL's tags, and behind
    // them the lowered CELL's tags too (closer than ~90 cm it sees ONLY those: the raised ones are above the picture).
    // The lowered ones are upside down: their IDs count from right to left. That is how we tell them apart.
    // From BESIDE the HIVE we look along both rows: there nobody can tell (and no ball can go in). Build 21 guessed
    // there from tx alone and changed the CELL every 0.3 s, because the camera looks up: tx also depends on the range.

    /** What one frame says about the RAISED CELL. */
    public static class Cell {
        public final int base, n;              // lowest tag ID of the raised CELL, tags used
        public final double[] c;               // its center from the turret pivot, {forward, left} mm
        public final boolean fromLowered;      // worked out from the lowered CELL's tags
        public final double[] row;             // direction of the tag row, lowest to highest ID, {forward, left}. null = too rough
        public final boolean sure;             // false = 1 tag, or seen from the side: this may be the lowered CELL
        Cell(int base, int n, double[] c, boolean fromLowered, double[] row, boolean sure) { this.base = base; this.n = n; this.c = c; this.fromLowered = fromLowered; this.row = row; this.sure = sure; }
    }

    public static double CELL_TO_CELL_MM = 628;        // raised to lowered tag row, on the floor: 2 x 362.6 mm x cos 30 deg
    public static double MIN_ROW_MM = 200;             // row direction from tags closer together than this is too rough

    public static double SIDE_VIEW = 0.26;             // = 75 deg to the side of the CELL: too flat to tell up from down

    /** From where do we see this tag row? -1 = from straight in front of the open side (upright), 0 = from the side, along
     *  the row, +1 = upside down. 1 tag: 0. Worked out on the floor, so it does not depend on where the turret points. */
    public static double view(List<Tag> t, double pitchDeg, double scale) {
        double[] off = {-TAG_OUTER_MM, -TAG_INNER_MM, TAG_INNER_MM, TAG_OUTER_MM};
        Tag lo = null, hi = null;
        for (Tag x : t) { if (lo == null || x.i < lo.i) lo = x; if (hi == null || x.i > hi.i) hi = x; }
        if (lo == hi) return 0;
        double[] a = floor(lo, pitchDeg, scale), b = floor(hi, pitchDeg, scale);
        double mx = (a[0] + b[0]) / 2, my = (a[1] + b[1]) / 2;                   // lens -> middle of the row
        return (mx * (b[1] - a[1]) - my * (b[0] - a[0])) / Math.max(1, Math.hypot(mx, my)) / (off[hi.i] - off[lo.i]);
    }

    /** true = these tags are upside down = the LOWERED CELL. 1 tag or a view from the side: can not tell -> false. */
    public static boolean upsideDown(List<Tag> t) { return view(t, Calib.CAM_PITCH_DEG, Calib.DIST_SCALE) > SIDE_VIEW; }

    /** The raised CELL of our HIVE (pair = its two base ids), or null. known = the CELL we aim at now, -1 = none. */
    public static Cell raised(LLResult r, int known, double pitchDeg, double scale, int... pair) {
        Cell low = null, one = null;
        for (int k = 0; k < 2; k++) {
            List<Tag> t = cluster(r, pair[k]);
            if (t.isEmpty()) continue;
            double[] c = center(t, pitchDeg, scale), row = row(t, pitchDeg, scale);
            double v = view(t, pitchDeg, scale);
            if (Math.abs(v) < SIDE_VIEW) {             // up or down? Can not tell: it only counts for the CELL we aim at already
                if (pair[k] == known || known < 0 && one == null) one = new Cell(pair[k], t.size(), c, false, null, false);
                continue;
            }
            if (v < 0) return new Cell(pair[k], t.size(), c, false, row[2] < MIN_ROW_MM ? null : row, true);
            if (row[2] >= MIN_ROW_MM) {
                double nx = -row[1], ny = row[0];      // across the row, toward us: there is the raised CELL
                if (nx * c[0] + ny * c[1] > 0) { nx = -nx; ny = -ny; }
                low = new Cell(pair[1 - k], t.size(), new double[]{c[0] + nx * CELL_TO_CELL_MM, c[1] + ny * CELL_TO_CELL_MM}, true, null, true);
            }
        }
        return low != null ? low : one;
    }

    /** Direction of the tag row (unit vector, lowest to highest ID) and its length in mm. */
    private static double[] row(List<Tag> t, double pitchDeg, double scale) {
        double[] off = {-TAG_OUTER_MM, -TAG_INNER_MM, TAG_INNER_MM, TAG_OUTER_MM};
        Tag lo = t.get(0), hi = lo;
        for (Tag x : t) { if (x.i < lo.i) lo = x; if (x.i > hi.i) hi = x; }
        double[] a = floor(lo, pitchDeg, scale), b = floor(hi, pitchDeg, scale);
        double dx = b[0] - a[0], dy = b[1] - a[1], len = Math.max(1, Math.hypot(dx, dy));
        return new double[]{dx / len, dy / len, off[hi.i] - off[lo.i]};
    }

    /** One tag -> point on the floor from the lens, {forward, left} mm. Exact for a camera that looks up by pitchDeg. */
    private static double[] floor(Tag t, double pitchDeg, double scale) {
        double tx = Math.tan(Math.toRadians(t.tx)), ty = Math.tan(Math.toRadians(t.ty)), p = Math.toRadians(pitchDeg);
        double z = t.range * scale / Math.sqrt(1 + tx * tx + ty * ty);          // along the lens axis
        return new double[]{z * (Math.cos(p) - Math.sin(p) * ty), -z * tx};     // tx is + to the right -> + = left
    }

    /** CELL center from the TURRET PIVOT, {forward, left} in mm. Null if no tags. */
    public static double[] center(List<Tag> tags, double pitchDeg, double scale) {
        if (tags.isEmpty()) return null;
        double[] off = {-TAG_OUTER_MM, -TAG_INNER_MM, TAG_INNER_MM, TAG_OUTER_MM};
        double[] px = new double[4], py = new double[4];
        boolean[] has = new boolean[4];
        for (Tag t : tags) {
            double[] f = floor(t, pitchDeg, scale);
            px[t.i] = f[0];                                    // forward from the lens
            py[t.i] = f[1];                                    // left of the lens
            has[t.i] = true;
        }
        int lo = -1, hi = -1;
        for (int i = 0; i < 4; i++) if (has[i]) { if (lo < 0) lo = i; hi = i; }
        double ux = 0, uy = -1;                                // 1 tag: row runs to the camera's right
        if (hi > lo) {
            ux = px[hi] - px[lo];
            uy = py[hi] - py[lo];
            double len = Math.hypot(ux, uy);
            ux /= len;
            uy /= len;
        }
        double cx = 0, cy = 0;
        for (int i = 0; i < 4; i++) {
            if (!has[i]) continue;
            cx += px[i] - off[i] * ux;
            cy += py[i] - off[i] * uy;
        }
        int n = tags.size();
        return new double[]{cx / n + CAM_FWD_MM, cy / n};
    }

    /** Distance turret pivot -> CELL center in cm, or -1. */
    public static double distCm(List<Tag> tags, double pitchDeg, double scale) {
        double[] c = center(tags, pitchDeg, scale);
        return c == null ? -1 : Math.hypot(c[0], c[1]) / 10.0;
    }
}
