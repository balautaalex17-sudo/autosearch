package org.firstinspires.ftc.teamcode.hive;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import org.json.JSONArray;
import org.json.JSONObject;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.function.Supplier;

/** One SDK12 reading supplies detections, frame identity and freshness together. */
public final class LimelightDetectionSource implements BallTracker.DetectionSource {
    private final Supplier<LLResult> reader;
    private LLResult result;
    private List<BallTracker.RawDet> detections = Collections.emptyList();
    private long frame;
    private long previousFrame = Long.MIN_VALUE, changedAt;
    private boolean healthy;
    private String status = "No camera reading";
    private double pipeline = Double.NaN, timestamp = Double.NaN, valid = Double.NaN;
    private String pipelineType = "missing";
    private int rowCount, rejectedRows;
    private long distinctFrames, lastObservedFrame = Long.MIN_VALUE;
    private static final String[] LABELS = {"yellow_pollen", "red_nectar", "blue_nectar"};

    // SDK12 supplies an empty LLResult before receiving data; it is not a pipeline error.
    public LimelightDetectionSource(Limelight3A camera) {
        this(() -> camera == null || !camera.isConnected() ? null : camera.getLatestResult());
    }
    public LimelightDetectionSource(Supplier<LLResult> reader) { this.reader = reader; }

    @Override public void refresh() {
        result = reader.get();
        detections = Collections.emptyList();
        healthy = false;
        frame = 0;
        pipeline = timestamp = valid = Double.NaN;
        pipelineType = "missing";
        rowCount = rejectedRows = 0;
        if (result == null) { status = "No camera reading"; return; }
        try {
            JSONObject raw = new JSONObject(result.toString());
            pipeline = number(raw, "pID");
            timestamp = number(raw, "ts");
            valid = number(raw, "v");
            // SDK12's getter reads "pipelineType"; Limelight also emits documented "pTYPE".
            Object typeValue = raw.has("pTYPE") ? raw.opt("pTYPE") : raw.opt("pipelineType");
            String type = typeValue instanceof String ? (String) typeValue : null;
            pipelineType = type == null ? "missing" : type;
            JSONArray rows = raw.optJSONArray("Detector");
            rowCount = rows == null ? 0 : rows.length();
            if (Double.isFinite(timestamp) && timestamp > 0) {
                long observed = Double.doubleToLongBits(timestamp);
                if (observed != lastObservedFrame) { distinctFrames++; lastObservedFrame = observed; }
            }
            long age = result.getStaleness();
            if (pipeline != HiveConfig.LIMELIGHT_PIPELINE || !Double.isFinite(pipeline)) {
                status = "Wrong or missing pipeline"; return;
            }
            if (type == null || !type.toLowerCase(Locale.ROOT).contains("detector")) {
                status = "Install Hive v2 as Neural Detector"; return;
            }
            if (!Double.isFinite(timestamp) || timestamp <= 0 || (valid != 0 && valid != 1)) {
                status = "Malformed camera frame"; return;
            }
            if (age < 0 || age > HiveConfig.MAX_STALENESS_MS) {
                status = "Stale camera frame"; return;
            }
            frame = Double.doubleToLongBits(timestamp);
            long now = System.nanoTime();
            if (frame != previousFrame) { previousFrame = frame; changedAt = now; }
            if ((now - changedAt) / 1_000_000 > HiveConfig.MAX_STALENESS_MS) {
                status = "Camera frame stopped advancing"; return;
            }
            healthy = true;
            status = "Fresh neural frame";
            if (valid == 0) return;
            if (rows == null) { healthy = false; status = "Missing detector results"; return; }
            List<BallTracker.RawDet> parsed = new ArrayList<>();
            for (int i = 0; i < rows.length(); i++) {
                JSONObject row = rows.optJSONObject(i);
                if (row == null) continue;
                double id = number(row, "classID");
                double confidence = number(row, "conf");
                double tx = number(row, "tx"), ty = number(row, "ty"), area = number(row, "ta");
                if (!Double.isFinite(id) || id != Math.rint(id) || id < 0 || id > 2
                        || !Double.isFinite(confidence) || confidence < 0 || confidence > 1
                        || !Double.isFinite(tx) || Math.abs(tx) >= 90
                        || !Double.isFinite(ty) || Math.abs(ty) >= 90
                        || !Double.isFinite(area) || area <= 0 || area > 100) continue;
                if (!LABELS[(int) id].equals(row.optString("class", ""))) continue;
                parsed.add(new BallTracker.RawDet((int) id, tx, ty, confidence, area));
            }
            rejectedRows = rows.length() - parsed.size();
            if (parsed.isEmpty() && rows.length() > 0) {
                healthy = false; status = "All detector rows malformed"; return;
            }
            detections = Collections.unmodifiableList(parsed);
        } catch (Exception malformed) {
            healthy = false;
            status = "Malformed detector JSON";
        }
    }

    private static double number(JSONObject object, String key) {
        Object value = object.opt(key);
        return value instanceof Number ? ((Number) value).doubleValue() : Double.NaN;
    }
    @Override public List<BallTracker.RawDet> latest() { return detections; }
    @Override public long frame() { return frame; }
    @Override public long stalenessMs() {
        return healthy && result != null ? result.getStaleness() : Long.MAX_VALUE;
    }
    @Override public boolean healthy() {
        long age = stalenessMs();
        return healthy && age >= 0 && age <= HiveConfig.MAX_STALENESS_MS;
    }
    public String getStatus() { return status; }

    /** Read-only evidence from the result already used by control. Never polls the camera. */
    public Diagnostics diagnostics() {
        long age = result == null ? -1 : result.getStaleness();
        long unchanged = previousFrame == Long.MIN_VALUE ? -1 : (System.nanoTime() - changedAt) / 1_000_000;
        boolean fresh = healthy && age >= 0 && age <= HiveConfig.MAX_STALENESS_MS;
        return new Diagnostics(fresh, healthy && !fresh
                ? "Stale camera frame" : status, pipeline, pipelineType, timestamp, valid,
                age, unchanged, distinctFrames, rowCount, detections.size(), rejectedRows);
    }

    public static final class Diagnostics {
        public final boolean healthy;
        public final String status, type;
        public final double pipeline, timestamp, valid;
        public final long ageMs, unchangedMs, distinctFrames;
        public final int rows, parsed, rejected;
        private Diagnostics(boolean healthy, String status, double pipeline, String type, double timestamp,
                            double valid, long age, long unchanged, long frames, int rows, int parsed, int rejected) {
            this.healthy=healthy; this.status=status; this.pipeline=pipeline; this.type=type;
            this.timestamp=timestamp; this.valid=valid; ageMs=age; unchangedMs=unchanged;
            distinctFrames=frames; this.rows=rows; this.parsed=parsed; this.rejected=rejected;
        }
    }
}
