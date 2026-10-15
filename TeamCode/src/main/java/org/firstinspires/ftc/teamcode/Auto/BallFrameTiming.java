package org.firstinspires.ftc.teamcode.Auto;

/** Image freshness, independent of how often the control loop reads the same result. */
public final class BallFrameTiming {
    private double cameraTimestamp = Double.NaN;
    private double firstSeenMillis;
    private double lastLocalMillis = Double.NaN;
    private boolean timestampAdvanced;
    private double ageMillis = Double.POSITIVE_INFINITY;

    public double getAgeMillis() { return ageMillis; }

    public boolean isFresh(double localMillis, double imageTimestamp, double receiptAgeMillis,
            double captureLatencyMillis, double targetingLatencyMillis, double maximumAgeMillis) {
        ageMillis = Double.POSITIVE_INFINITY;
        if (!Double.isFinite(localMillis) || localMillis < 0
                || (Double.isFinite(lastLocalMillis) && localMillis < lastLocalMillis)) {
            cameraTimestamp = Double.NaN;
            lastLocalMillis = Double.NaN;
            timestampAdvanced = false;
            return false;
        }
        lastLocalMillis = localMillis;
        if (!Double.isFinite(imageTimestamp) || imageTimestamp <= 0
                || !Double.isFinite(receiptAgeMillis) || receiptAgeMillis < 0
                || !Double.isFinite(captureLatencyMillis) || captureLatencyMillis < 0
                || !Double.isFinite(targetingLatencyMillis) || targetingLatencyMillis < 0
                || !Double.isFinite(maximumAgeMillis) || maximumAgeMillis <= 0) return false;

        if (!Double.isFinite(cameraTimestamp) || imageTimestamp < cameraTimestamp) {
            // Require a second distinct frame at startup or after a camera restart.
            cameraTimestamp = imageTimestamp;
            firstSeenMillis = localMillis - receiptAgeMillis;
            timestampAdvanced = false;
        } else if (imageTimestamp > cameraTimestamp) {
            cameraTimestamp = imageTimestamp;
            firstSeenMillis = localMillis - receiptAgeMillis;
            timestampAdvanced = true;
        } else {
            // Re-reading one frame must never erase an already-known receipt delay.
            firstSeenMillis = Math.min(firstSeenMillis, localMillis - receiptAgeMillis);
        }
        // The caller supplies frame age and latency; compare timestamp changes, not clock origins.
        // Webcam capture and completion use System.nanoTime; localMillis uses the control clock.
        ageMillis = captureLatencyMillis + targetingLatencyMillis
                + localMillis - firstSeenMillis;
        return timestampAdvanced && ageMillis <= maximumAgeMillis;
    }
}
