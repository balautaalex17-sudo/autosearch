package org.firstinspires.ftc.teamcode.Auto;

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

            cameraTimestamp = imageTimestamp;
            firstSeenMillis = localMillis - receiptAgeMillis;
            timestampAdvanced = false;
        } else if (imageTimestamp > cameraTimestamp) {
            cameraTimestamp = imageTimestamp;
            firstSeenMillis = localMillis - receiptAgeMillis;
            timestampAdvanced = true;
        } else {

            firstSeenMillis = Math.min(firstSeenMillis, localMillis - receiptAgeMillis);
        }

        ageMillis = captureLatencyMillis + targetingLatencyMillis
                + localMillis - firstSeenMillis;
        return timestampAdvanced && ageMillis <= maximumAgeMillis;
    }
}
