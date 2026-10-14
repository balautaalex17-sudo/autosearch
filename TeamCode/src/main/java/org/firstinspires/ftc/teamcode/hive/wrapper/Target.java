package org.firstinspires.ftc.teamcode.hive.wrapper;

public final class Target {
    public final BallColor color;
    public final double bearingDeg;
    public final double elevDeg;
    public final double distIn;
    public final double confidence;
    public final double score;
    public final double fieldX, fieldY;

    public Target(BallColor color, double bearingDeg, double elevDeg,
                  double distIn, double confidence, double score) {
        this(color, bearingDeg, elevDeg, distIn, confidence, score, Double.NaN, Double.NaN);
    }

    private Target(BallColor color, double bearingDeg, double elevDeg,
                   double distIn, double confidence, double score,
                   double fieldX, double fieldY) {
        this.color = color;
        this.bearingDeg = bearingDeg;
        this.elevDeg = elevDeg;
        this.distIn = distIn;
        this.confidence = confidence;
        this.score = score;
        this.fieldX = fieldX;
        this.fieldY = fieldY;
    }

    public Target withField(double x, double y) {
        return new Target(color, bearingDeg, elevDeg, distIn, confidence, score, x, y);
    }

    public boolean hasField() {
        return !Double.isNaN(fieldX);
    }

    @Override public String toString() {
        String f = hasField()
                ? String.format(" field=(%.1f,%.1f)", fieldX, fieldY) : "";
        return String.format("%s  tx=%+.1f ty=%+.1f dist=%.0f in conf=%.2f%s",
                color, bearingDeg, elevDeg, distIn, confidence, f);
    }
}
