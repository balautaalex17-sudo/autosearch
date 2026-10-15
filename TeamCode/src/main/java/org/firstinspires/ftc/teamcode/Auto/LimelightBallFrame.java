package org.firstinspires.ftc.teamcode.Auto;

import com.qualcomm.hardware.limelightvision.LLResult;

/** One consistent Limelight input, without converting degrees or percentage into pixels. */
public final class LimelightBallFrame {
    private final BallFrameTiming timing = new BallFrameTiming();
    public static final class Frame {
        public final boolean healthy, targetPresent, ambiguous;
        public final double txDegrees, tyDegrees, areaPercent;
        public final String message;
        public Frame(boolean healthy, boolean targetPresent, double tx, double ty, double area, String message) {
            this(healthy, targetPresent, tx, ty, area, message, false);
        }
        public Frame(boolean healthy, boolean targetPresent, double tx, double ty, double area, String message, boolean ambiguous) {
            this.healthy = healthy; this.targetPresent = targetPresent;
            txDegrees = tx; tyDegrees = ty; areaPercent = area; this.message = message;
            this.ambiguous = ambiguous;
        }
    }
    public Frame read(LLResult result, boolean connected, double localMillis, long maxAgeMillis) {
        if (!connected || result == null) return rejected("Limelight disconnected or no result");
        if (maxAgeMillis <= 0 || maxAgeMillis > 500) return rejected("MAX_FRAME_AGE_MS must be 1..500");
        if (!timing.isFresh(localMillis, result.getTimestamp(), result.getStaleness(),
                result.getCaptureLatency(), result.getTargetingLatency(), maxAgeMillis))
            return rejected("Waiting for advancing, fresh Limelight frames");
        if (result.getPipelineIndex() != 0) return rejected("Expected pipeline 0 from corrected source");
        if (!result.isValid()) return new Frame(true, false, 0, 0, 0, "Fresh image: no target");
        int count = result.getColorResults().size() + result.getDetectorResults().size()
                + result.getFiducialResults().size();
        if (count > 1) return new Frame(false, false, 0, 0, 0,
                "Multiple targets: release LB and isolate one ball", true);
        double tx = result.getTx(), ty = result.getTy(), area = result.getTa();
        if (!Double.isFinite(tx) || Math.abs(tx) > 180 || !Double.isFinite(ty) || Math.abs(ty) > 180
                || !LimelightBallSearchController.isValidArea(area)) return rejected("Invalid target measurements");
        return new Frame(true, true, tx, ty, area, "Pipeline 0; age " + Math.round(timing.getAgeMillis()) + " ms");
    }
    private static Frame rejected(String message) { return new Frame(false, false, 0, 0, 0, message); }
}
