package org.firstinspires.ftc.teamcode.Auto;

/** Search, align and approach using native Limelight degrees and target-area percentage. */
public final class LimelightBallSearchController {
    public enum State { SEARCHING, ALIGNING, APPROACHING, ARRIVED, STOPPED }
    public static final class Settings {
        public double stopAreaPercent = Double.NaN;
        // kP comes from corrected AutoTest.java; the other limits are assistance extensions.
        public double turnGain = 0.0015;
        public double maxTurnPower = 0.4;
        public double maxForwardPower = 0.20;
        public double minForwardPower = 0.07;
        public double alignDegrees = 2;
        public double realignDegrees = 5;
        public double alignmentHoldSeconds = 0.15;
        public double searchTurnPower = 0.15;
        public double scanTimeoutSeconds = 12;
        public double maxRuntimeSeconds = 28;
        public double inputFaultSeconds = 1;
    }
    public static final class Command {
        public final double forward, turn;
        public final String message;
        Command(double forward, double turn, String message) {
            this.forward = forward; this.turn = turn; this.message = message;
        }
    }
    private final Settings settings;
    private State state = State.SEARCHING;
    private double lastTime = Double.NaN, alignedSince = Double.NaN, faultSince = Double.NaN;
    private String stopReason;
    public LimelightBallSearchController(Settings settings) {
        this.settings = settings;
        if (!validSettings(settings)) halt("Measure valid stop area with A in INIT; check control settings");
    }
    public State getState() { return state; }
    public static boolean isValidArea(double area) { return Double.isFinite(area) && area > 0 && area <= 100; }
    public static double measureStopArea(LimelightBallFrame.Frame frame, double alignDegrees) {
        return validFrame(frame) && frame.healthy && frame.targetPresent && !frame.ambiguous
                && Double.isFinite(alignDegrees) && alignDegrees > 0
                && Math.abs(frame.txDegrees) <= alignDegrees ? frame.areaPercent : Double.NaN;
    }
    private void halt(String message) { state = State.STOPPED; stopReason = message; }
    private Command zero(String message) { return new Command(0, 0, message); }
    public Command update(double seconds, LimelightBallFrame.Frame frame) {
        if (state == State.ARRIVED || state == State.STOPPED)
            return zero(state == State.ARRIVED ? "Measured target area reached" : stopReason);
        if (!Double.isFinite(seconds) || seconds < 0 || (Double.isFinite(lastTime) && seconds < lastTime)) {
            halt("Invalid control clock"); return zero(stopReason);
        }
        lastTime = seconds;
        if (seconds >= settings.maxRuntimeSeconds) { halt("Attempt time limit"); return zero(stopReason); }
        if (frame != null && frame.ambiguous) {
            halt("Multiple targets: release LB before selecting a ball"); return zero(stopReason);
        }
        if (!validFrame(frame) || !frame.healthy) {
            alignedSince = Double.NaN;
            if (state == State.APPROACHING) state = State.ALIGNING;
            if (!Double.isFinite(faultSince)) faultSince = seconds;
            if (seconds - faultSince >= settings.inputFaultSeconds) halt("Limelight unavailable or ambiguous");
            return zero(state == State.STOPPED ? stopReason : "Waiting for fresh valid Limelight input");
        }
        faultSince = Double.NaN;
        if (!frame.targetPresent) {
            if (state != State.SEARCHING) {
                // Primary tx/ta contain no persistent identity. Never silently replace a lost target.
                halt("Target lost: release LB before selecting another ball"); return zero(stopReason);
            }
            if (seconds >= settings.scanTimeoutSeconds) { halt("In-place search time limit"); return zero(stopReason); }
            return new Command(0, settings.searchTurnPower, "Searching in place clockwise");
        }
        // A fresh valid target at the measured size stops every movement, including alignment.
        if (frame.areaPercent >= settings.stopAreaPercent) { state = State.ARRIVED; return zero("Measured target area reached"); }
        if (state == State.SEARCHING) state = State.ALIGNING;
        double error = Math.abs(frame.txDegrees);
        if (state == State.APPROACHING && error > settings.realignDegrees) {
            state = State.ALIGNING; alignedSince = Double.NaN;
        }
        double turn = Math.max(-settings.maxTurnPower, Math.min(settings.maxTurnPower, frame.txDegrees * settings.turnGain));
        if (state == State.ALIGNING) {
            if (error > settings.alignDegrees) { alignedSince = Double.NaN; return new Command(0, turn, "Aligning with target"); }
            if (!Double.isFinite(alignedSince)) alignedSince = seconds;
            if (seconds - alignedSince < settings.alignmentHoldSeconds) return zero("Confirming alignment");
            state = State.APPROACHING;
        }
        double remaining = 1 - frame.areaPercent / settings.stopAreaPercent;
        double forward = Math.max(settings.minForwardPower, settings.maxForwardPower * remaining);
        return new Command(forward, turn, "Approaching selected Limelight target");
    }
    private static boolean validFrame(LimelightBallFrame.Frame frame) {
        return frame != null && (!frame.targetPresent || (Double.isFinite(frame.txDegrees)
                && Math.abs(frame.txDegrees) <= 180 && Double.isFinite(frame.tyDegrees)
                && Math.abs(frame.tyDegrees) <= 180 && isValidArea(frame.areaPercent)));
    }
    private static boolean validSettings(Settings s) {
        return s != null && isValidArea(s.stopAreaPercent) && positive(s.turnGain)
                && power(s.maxTurnPower) && power(s.maxForwardPower) && power(s.minForwardPower)
                && s.minForwardPower <= s.maxForwardPower && positive(s.alignDegrees) && s.alignDegrees < 180
                && positive(s.realignDegrees) && s.realignDegrees >= s.alignDegrees && s.realignDegrees < 180
                && positive(s.alignmentHoldSeconds) && power(s.searchTurnPower)
                && positive(s.scanTimeoutSeconds) && positive(s.maxRuntimeSeconds) && positive(s.inputFaultSeconds);
    }
    private static boolean positive(double value) { return Double.isFinite(value) && value > 0; }
    private static boolean power(double value) { return positive(value) && value <= 1; }
}
