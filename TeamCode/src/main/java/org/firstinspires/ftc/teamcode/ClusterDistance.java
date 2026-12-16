package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;

/*
 * Horizontal distance from the Limelight lens to the point under the centre of one BIOBUZZ tag cluster.
 *
 * Uses the 3D range, NOT ty: camera pitch and side-view perspective do not matter.
 *   d = sqrt(r^2 - DH^2)      DH = cluster centre height - lens height (m)
 *
 * 2+ tags: the tag spacing and the row direction come from the tags themselves (no tape needed).
 * 1 tag:   uses that tag (up to ~16 cm side error) -> callers should require 2+.
 */
public class ClusterDistance {

    public static class Result {
        public int tags = 0;
        public double rM = Double.NaN;   // 3D range to the cluster centre (m)
        public double dM = Double.NaN;   // horizontal distance (m)
        public String ids = "";
        public static final Result NONE = new Result();
    }

    /** firstId = first ID of the cluster: 30, 34, 38 or 42. */
    public static Result compute(LLResult r, int firstId, double dhM) {
        Result out = new Result();
        if (r == null || !r.isValid()) return out;

        List<LLResultTypes.FiducialResult> tags = new ArrayList<>();
        for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
            int id = f.getFiducialId();
            if (id >= firstId && id <= firstId + 3) tags.add(f);
        }
        out.tags = tags.size();
        if (tags.isEmpty()) return out;
        tags.sort(Comparator.comparingInt(LLResultTypes.FiducialResult::getFiducialId));

        StringBuilder sb = new StringBuilder();
        for (LLResultTypes.FiducialResult f : tags) sb.append(f.getFiducialId()).append(' ');
        out.ids = sb.toString().trim();

        double centreId = firstId + 1.5;
        double cx = 0, cy = 0, cz = 0;
        if (tags.size() >= 2) {
            LLResultTypes.FiducialResult a = tags.get(0), b = tags.get(tags.size() - 1);
            Position pa = pos(a), pb = pos(b);
            int dId = b.getFiducialId() - a.getFiducialId();
            double ux = (pb.x - pa.x) / dId, uy = (pb.y - pa.y) / dId, uz = (pb.z - pa.z) / dId;
            for (LLResultTypes.FiducialResult f : tags) {
                Position p = pos(f);
                double k = centreId - f.getFiducialId();
                cx += p.x + k * ux;
                cy += p.y + k * uy;
                cz += p.z + k * uz;
            }
            cx /= tags.size(); cy /= tags.size(); cz /= tags.size();
        } else {
            Position p = pos(tags.get(0));
            cx = p.x; cy = p.y; cz = p.z;
        }
        out.rM = Math.sqrt(cx * cx + cy * cy + cz * cz);
        out.dM = Math.sqrt(Math.max(0, out.rM * out.rM - dhM * dhM));
        return out;
    }

    private static Position pos(LLResultTypes.FiducialResult f) {
        return f.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.METER);
    }

    /** Moving average. Clears itself when a value jumps (robot moved). */
    public static class Avg {
        private final ArrayDeque<Double> w = new ArrayDeque<>();

        public void add(double v, int size, double jump) {
            if (Double.isNaN(v)) return;
            if (!w.isEmpty() && Math.abs(v - mean()) > jump) w.clear();
            w.addLast(v);
            while (w.size() > size) w.removeFirst();
        }

        public double mean() {
            if (w.isEmpty()) return Double.NaN;
            double s = 0;
            for (double v : w) s += v;
            return s / w.size();
        }

        public boolean full(int size) { return w.size() >= size; }
        public int count() { return w.size(); }
        public void clear() { w.clear(); }
    }
}
