package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;

/**
 * BIOBUZZ cluster distance (horizontal, lens -> point under cluster centre).
 *
 * Uses 3D range, not ty, so camera pitch and side-view perspective do not matter.
 *   d = sqrt(r^2 - DH^2)
 *
 * Controls:
 *   dpad_up / dpad_down : change cluster (30-33, 34-37, 38-41, 42-45)
 *   a                   : clear the averaging window
 */
@TeleOp(name = "LL Cluster Distance", group = "Vision")
public class LimelightClusterDistance extends LinearOpMode {

    // ---- CONFIG ----
    static final String LL_NAME       = "limelight"; // name in robot configuration
    static final int    PIPELINE      = 2;           // AprilTag pipeline index
    static final double DH_M          = 0.87;        // cluster centre height - lens height (m)
    static final int    AVG_WINDOW    = 20;          // frames to average
    static final long   MAX_STALE_MS  = 100;         // ignore older results
    static final int[]  CLUSTER_FIRST = {30, 34, 38, 42};
    // ----------------

    private int clusterIdx = 1; // start on 34-37

    /** Result of one frame. */
    static class ClusterResult {
        int tagsSeen = 0;
        double r = Double.NaN;  // 3D range to cluster centre (m)
        double d = Double.NaN;  // horizontal distance (m)
        double cx, cy, cz;      // cluster centre in camera space (m)
        String ids = "";
    }

    /**
     * Finds the cluster centre from the visible tags of one cluster.
     * 2+ tags: spacing and row direction come from the tags themselves.
     * 1 tag: uses that tag (up to ~16 cm side error).
     */
    static ClusterResult computeCluster(LLResult result, int firstId, double dh) {
        ClusterResult out = new ClusterResult();
        if (result == null || !result.isValid()) return out;

        int lastId = firstId + 3;
        double centreK = firstId + 1.5;

        List<LLResultTypes.FiducialResult> tags = new ArrayList<>();
        for (LLResultTypes.FiducialResult f : result.getFiducialResults()) {
            int id = f.getFiducialId();
            if (id >= firstId && id <= lastId) tags.add(f);
        }
        out.tagsSeen = tags.size();
        if (tags.isEmpty()) return out;

        tags.sort(Comparator.comparingInt(LLResultTypes.FiducialResult::getFiducialId));

        StringBuilder sb = new StringBuilder();
        for (LLResultTypes.FiducialResult f : tags) sb.append(f.getFiducialId()).append(' ');
        out.ids = sb.toString().trim();

        double cx = 0, cy = 0, cz = 0;

        if (tags.size() >= 2) {
            LLResultTypes.FiducialResult a = tags.get(0);
            LLResultTypes.FiducialResult b = tags.get(tags.size() - 1);
            Position pa = toMeters(a);
            Position pb = toMeters(b);
            int dId = b.getFiducialId() - a.getFiducialId();

            // Row direction per one ID step
            double ux = (pb.x - pa.x) / dId;
            double uy = (pb.y - pa.y) / dId;
            double uz = (pb.z - pa.z) / dId;

            for (LLResultTypes.FiducialResult f : tags) {
                Position p = toMeters(f);
                double k = centreK - f.getFiducialId();
                cx += p.x + k * ux;
                cy += p.y + k * uy;
                cz += p.z + k * uz;
            }
            int n = tags.size();
            cx /= n; cy /= n; cz /= n;
        } else {
            Position p = toMeters(tags.get(0));
            cx = p.x; cy = p.y; cz = p.z;
        }

        out.cx = cx; out.cy = cy; out.cz = cz;
        out.r = Math.sqrt(cx * cx + cy * cy + cz * cz);
        out.d = Math.sqrt(Math.max(0, out.r * out.r - dh * dh));
        return out;
    }

    private static Position toMeters(LLResultTypes.FiducialResult f) {
        return f.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.METER);
    }

    @Override
    public void runOpMode() {
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, LL_NAME);
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(PIPELINE);
        limelight.start();

        ArrayDeque<Double> window = new ArrayDeque<>();
        boolean lastUp = false, lastDown = false, lastA = false;

        telemetry.addLine("Ready. Cluster " + CLUSTER_FIRST[clusterIdx] + "-" + (CLUSTER_FIRST[clusterIdx] + 3));
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            // Cluster selection
            if (gamepad1.dpad_up && !lastUp) {
                clusterIdx = (clusterIdx + 1) % CLUSTER_FIRST.length;
                window.clear();
            }
            if (gamepad1.dpad_down && !lastDown) {
                clusterIdx = (clusterIdx + CLUSTER_FIRST.length - 1) % CLUSTER_FIRST.length;
                window.clear();
            }
            if (gamepad1.a && !lastA) window.clear();
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;
            lastA = gamepad1.a;

            int firstId = CLUSTER_FIRST[clusterIdx];
            LLResult result = limelight.getLatestResult();
            boolean fresh = result != null && result.getStaleness() < MAX_STALE_MS;

            ClusterResult c = computeCluster(fresh ? result : null, firstId, DH_M);

            if (!Double.isNaN(c.d)) {
                window.addLast(c.d);
                while (window.size() > AVG_WINDOW) window.removeFirst();
            }
            double avg = Double.NaN;
            if (!window.isEmpty()) {
                double s = 0;
                for (double v : window) s += v;
                avg = s / window.size();
            }

            telemetry.addData("Cluster", "%d-%d", firstId, firstId + 3);
            telemetry.addData("Fresh", fresh);
            telemetry.addData("Tags seen", "%d  [%s]", c.tagsSeen, c.ids);
            telemetry.addData("r 3D (m)", "%.3f", c.r);
            telemetry.addData("d now (cm)", "%.1f", c.d * 100);
            telemetry.addData("d avg (cm)", "%.1f  (n=%d)", avg * 100, window.size());
            telemetry.addData("centre cam xyz (m)", "%.3f %.3f %.3f", c.cx, c.cy, c.cz);
            if (c.tagsSeen == 1) telemetry.addLine("WARN: 1 tag only, up to ~16 cm side error");
            telemetry.addLine("Expected r: 100cm=1.326  130cm=1.565  170cm=1.910");
            telemetry.update();
        }

        limelight.stop();
    }
}