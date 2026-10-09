package org.firstinspires.ftc.teamcode.Auto;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;

/** Decisions using the FTC sample's image measurements; Pinpoint is only for search motion. */
public final class BallSearchController {
    public enum State { SEARCHING, RELOCATING, ALIGNING, APPROACHING, ARRIVED, STOPPED }

    public static final class Settings {
        // Nu există prag de oprire în exemplul FTC. Se măsoară pe robot, nu se inventează.
        public double stopBlobAreaPixels = Double.NaN;
        public double maxForwardPower = 0.20;
        public double minForwardPower = 0.07;
        public double maxTurnPower = 0.25;
        public double minAlignPower = 0.07;
        public double turnGain = 0.4;
        // Eroare normalizată: 0 = centrul imaginii, +1 = marginea din dreapta.
        public double alignTolerance = 0.08;
        public double realignError = 0.30;
        public double alignmentHoldSeconds = 0.15;
        public double searchTurnPower = 0.15;
        public double scanTimeoutSeconds = 12;
        public double relocationInches = 6;
        public double relocationPower = 0.12;
        public double relocationTimeoutSeconds = 2;
        public int maxRelocations = 2;
        public double maxRuntimeSeconds = 28;
        public double targetLossSeconds = 0.4;
        public double inputFaultSeconds = 1;
        public double targetMatchScore = 0.35;
        public double targetAmbiguityMargin = 0.025;
    }

    public static final class Pose {
        public final double x, y, headingRadians;

        public Pose(double x, double y, double headingRadians) {
            this.x = x;
            this.y = y;
            this.headingRadians = headingRadians;
        }

        boolean isFinite() {
            return Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(headingRadians);
        }
    }

    public static final class Target {
        public final String label;
        public final double centerX, centerY, radiusPixels, areaPixels;
        public final int imageWidth, imageHeight;
        public final double horizontalError, verticalError;

        public Target(String label, double centerX, double centerY, double radiusPixels,
                double areaPixels, int imageWidth, int imageHeight) {
            this.label = label;
            this.centerX = centerX;
            this.centerY = centerY;
            this.radiusPixels = radiusPixels;
            this.areaPixels = areaPixels;
            this.imageWidth = imageWidth;
            this.imageHeight = imageHeight;
            horizontalError = (centerX - imageWidth / 2.0) / (imageWidth / 2.0);
            verticalError = (centerY - imageHeight / 2.0) / (imageHeight / 2.0);
        }

        boolean isUsable() {
            return label != null && imageWidth > 0 && imageHeight > 0
                    && Double.isFinite(centerX) && Double.isFinite(centerY)
                    && centerX >= 0 && centerX < imageWidth && centerY >= 0 && centerY < imageHeight
                    && Double.isFinite(radiusPixels) && radiusPixels > 0
                    && Double.isFinite(areaPixels) && areaPixels >= 50 && areaPixels <= 20000;
        }

        boolean isCompleteCircle() {
            // ROI-ul original cuprinde 75% din imagine. O pată tăiată are arie incompletă.
            return centerX - radiusPixels > imageWidth * 0.125
                    && centerX + radiusPixels < imageWidth * 0.875
                    && centerY - radiusPixels > imageHeight * 0.125
                    && centerY + radiusPixels < imageHeight * 0.875;
        }
    }

    public static final class Command {
        public final double forward, turn;
        public final String message;

        Command(double forward, double turn, String message) {
            this.forward = forward;
            this.turn = turn;
            this.message = message;
        }
    }

    private final Settings settings;
    private State state = State.SEARCHING;
    private double lastTime = Double.NaN, lastHeading = Double.NaN;
    private double stateSince, scanRadians, relocationX, relocationY;
    private double alignedSince = Double.NaN, lostSince = Double.NaN, faultSince = Double.NaN;
    private String stopReason;
    private Target lockedTarget;
    private int relocations;
    private Target trackedTarget;
    private final List<KnownBall> otherBalls = new ArrayList<>();
    private final List<Target> previousVisibleOthers = new ArrayList<>();

    /** Keep other observed balls across temporary occlusion, until a new search begins. */
    private static final class KnownBall {
        Target observation;

        KnownBall(Target observation) {
            this.observation = observation;
        }
    }

    public BallSearchController(Settings settings) {
        this.settings = settings;
        if (settings == null || !isValidStopArea(settings.stopBlobAreaPixels))
            halt("Measure stop area in INIT: center ball at desired stop position, press A");
    }

    public static boolean isValidStopArea(double area) {
        return Double.isFinite(area) && area >= 50 && area <= 20000;
    }

    /** Raw image area at the chosen stop position, with no conversion to physical distance. */
    public static double measureStopArea(List<Target> targets, double alignTolerance) {
        Target target = largest(targets);
        if (target == null || !target.isCompleteCircle()
                || Math.abs(target.horizontalError) > alignTolerance) return Double.NaN;
        return target.areaPixels;
    }

    public State getState() { return state; }
    public Target getTrackedTarget() { return trackedTarget; }
    public int getRelocations() { return relocations; }

    public void halt(String reason) {
        state = State.STOPPED;
        stopReason = reason;
    }

    public Command update(double seconds, Pose pose, List<Target> targets, boolean inputsHealthy) {
        if (state == State.ARRIVED || state == State.STOPPED) {
            return stationary(state == State.ARRIVED ? "Calibrated ball-image size reached" : stopReason);
        }
        if (!Double.isFinite(seconds) || seconds < 0
                || (Double.isFinite(lastTime) && seconds < lastTime)) {
            halt("Invalid clock");
            return stationary(stopReason);
        }
        lastTime = seconds;
        if (seconds >= settings.maxRuntimeSeconds) {
            halt("Search/approach time limit reached");
            return stationary(stopReason);
        }
        if (pose == null || !pose.isFinite()) {
            halt("Invalid odometry");
            return stationary(stopReason);
        }
        double headingChange = Double.isFinite(lastHeading)
                ? wrapRadians(pose.headingRadians - lastHeading) : 0;
        lastHeading = pose.headingRadians;
        if (!inputsHealthy) {
            alignedSince = Double.NaN;
            if (state == State.APPROACHING) state = State.ALIGNING;
            if (!Double.isFinite(faultSince)) faultSince = seconds;
            if (seconds - faultSince >= settings.inputFaultSeconds) {
                halt("Camera/odometry unavailable");
                return stationary(stopReason);
            }
            return stationary("Waiting for fresh camera data and ready odometry");
        }
        faultSince = Double.NaN;
        if (targets == null) targets = new ArrayList<>();

        if (state == State.SEARCHING || state == State.RELOCATING) {
            Target largest = largest(targets);
            if (largest != null) {
                lock(largest);
                if (!rememberOtherBalls(targets, largest)) return stationary(stopReason);
                state = State.ALIGNING;
                alignedSince = Double.NaN;
                lostSince = Double.NaN;
            }
        }

        if (state == State.SEARCHING) {
            // Positive turn is clockwise; Pinpoint heading increases counterclockwise.
            scanRadians = Math.max(0, scanRadians - headingChange);
            if (scanRadians >= 2 * Math.PI - Math.toRadians(5)) {
                if (relocations >= settings.maxRelocations) {
                    halt("No ball after all search scans");
                    return stationary(stopReason);
                }
                state = State.RELOCATING;
                stateSince = seconds;
                relocationX = pose.x;
                relocationY = pose.y;
                relocations++;
                return stationary("Full scan complete; starting short relocation");
            }
            if (seconds - stateSince >= settings.scanTimeoutSeconds) {
                halt("Full rotation did not complete in time");
                return stationary(stopReason);
            }
            return new Command(0, settings.searchTurnPower, "Scanning for balls");
        }

        if (state == State.RELOCATING) {
            if (Math.hypot(pose.x - relocationX, pose.y - relocationY) >= settings.relocationInches) {
                beginSearch(seconds);
                return stationary("Relocation complete; scan again");
            }
            if (seconds - stateSince >= settings.relocationTimeoutSeconds) {
                halt("Search relocation did not complete in time");
                return stationary(stopReason);
            }
            return new Command(settings.relocationPower, 0, "Moving to another search position");
        }

        trackedTarget = matchLockedTarget(targets);
        if (trackedTarget == null) {
            state = State.ALIGNING;
            alignedSince = Double.NaN;
            if (!Double.isFinite(lostSince)) lostSince = seconds;
            if (seconds - lostSince >= settings.targetLossSeconds) beginSearch(seconds);
            return stationary("Ball lost; waiting briefly before searching again");
        }
        lostSince = Double.NaN;
        if (!rememberOtherBalls(targets, trackedTarget)) return stationary(stopReason);
        lock(trackedTarget);
        double centerError = trackedTarget.horizontalError;

        if (state == State.APPROACHING && Math.abs(centerError) > settings.realignError) {
            state = State.ALIGNING;
            alignedSince = Double.NaN;
        }
        if (state == State.ALIGNING) {
            if (Math.abs(centerError) > settings.alignTolerance) {
                alignedSince = Double.NaN;
                double turn = clip(centerError * settings.turnGain, -settings.maxTurnPower, settings.maxTurnPower);
                turn = Math.copySign(Math.max(Math.abs(turn), settings.minAlignPower), turn);
                return new Command(0, turn, "Rotating toward selected ball");
            }
            if (!Double.isFinite(alignedSince)) alignedSince = seconds;
            if (seconds - alignedSince < settings.alignmentHoldSeconds) {
                return stationary("Ball centered; confirming alignment");
            }
            state = State.APPROACHING;
        }
        if (trackedTarget.areaPixels >= settings.stopBlobAreaPixels) {
            state = State.ARRIVED;
            return stationary("Calibrated ball-image size reached");
        }
        if (!trackedTarget.isCompleteCircle())
            return stationary("Ball touches ROI edge; area is incomplete");
        double forward = clip((settings.stopBlobAreaPixels - trackedTarget.areaPixels)
                / settings.stopBlobAreaPixels * settings.maxForwardPower,
                settings.minForwardPower, settings.maxForwardPower);
        double turn = clip(centerError * settings.turnGain, -settings.maxTurnPower, settings.maxTurnPower);
        return new Command(forward, turn, "Approaching selected ball");
    }

    private void beginSearch(double seconds) {
        state = State.SEARCHING;
        stateSince = seconds;
        scanRadians = 0;
        trackedTarget = null;
        lockedTarget = null;
        otherBalls.clear();
        previousVisibleOthers.clear();
    }

    private static Target largest(List<Target> targets) {
        Target best = null;
        if (targets == null) return null;
        for (Target target : targets) {
            if (target != null && target.isUsable()
                    && (best == null || target.areaPixels > best.areaPixels)) best = target;
        }
        return best;
    }

    private void lock(Target target) {
        lockedTarget = target;
        trackedTarget = target;
    }

    private Target matchLockedTarget(List<Target> targets) {
        if (!otherBalls.isEmpty()) return matchScene(targets);
        Target best = null;
        double bestDifference = Double.POSITIVE_INFINITY;
        double secondDifference = Double.POSITIVE_INFINITY;
        for (Target target : targets) {
            if (target == null || !target.isUsable()) continue;
            double difference = matchScore(target, lockedTarget);
            if (difference > settings.targetMatchScore || fitsOtherBall(target, difference)) continue;
            if (difference < bestDifference) {
                secondDifference = bestDifference;
                bestDifference = difference;
                best = target;
            } else if (difference < secondDifference) {
                secondDifference = difference;
            }
        }
        // Two new blobs can both fit the old position, even before either is remembered.
        // Stop on a tie/near-tie instead of letting camera list order choose our next target.
        if (best != null && secondDifference - bestDifference <= settings.targetAmbiguityMargin)
            return null;
        return best;
    }

    private static final Comparator<Target> IMAGE_ORDER = Comparator
            .comparingDouble((Target t) -> t.centerX).thenComparingDouble(t -> t.centerY)
            .thenComparingDouble(t -> t.areaPixels).thenComparing(t -> t.label);

    private static final class SceneMatch {
        final Target target;
        final double dx, dy, score;
        final int support;

        SceneMatch(Target target, double dx, double dy, double score, int support) {
            this.target = target;
            this.dx = dx;
            this.dy = dy;
            this.score = score;
            this.support = support;
        }
    }

    private Target matchScene(List<Target> targets) {
        List<Target> current = new ArrayList<>();
        for (Target target : targets)
            if (target != null && target.isUsable()) current.add(target);
        // O singură pată nu dovedește care dintre mingile văzute înainte a rămas.
        if (current.size() < 2 || previousVisibleOthers.isEmpty()) return null;
        current.sort(IMAGE_ORDER);
        List<Target> previous = new ArrayList<>(previousVisibleOthers);
        previous.sort(IMAGE_ORDER);
        SceneMatch best = null;
        double secondScore = Double.POSITIVE_INFINITY;
        for (int anchor = 0; anchor < current.size(); anchor++) {
            Target candidate = current.get(anchor);
            if (matchScore(candidate, lockedTarget) > settings.targetMatchScore) continue;
            double dx = candidate.horizontalError - lockedTarget.horizontalError;
            double dy = candidate.verticalError - lockedTarget.verticalError;
            SceneMatch match = sceneAt(current, previous, anchor, lockedTarget, dx, dy);
            if (match == null) continue;
            if (best == null || match.support > best.support) {
                best = match;
                secondScore = Double.POSITIVE_INFINITY;
            } else if (match.support == best.support) {
                if (match.score < best.score) {
                    secondScore = best.score;
                    best = match;
                } else secondScore = Math.min(secondScore, match.score);
            }
        }
        if (best == null || secondScore - best.score <= settings.targetAmbiguityMargin) return null;
        if (selectedCanBeAbsent(current, previous, best)) return null;
        double selectedDifference = matchScore(best.target, lockedTarget, best.dx, best.dy);
        for (KnownBall other : otherBalls)
            if (matchScore(best.target, other.observation, best.dx, best.dy)
                    <= selectedDifference + settings.targetAmbiguityMargin) return null;
        // Actualizăm amintirile numai după alegere, inclusiv mingile temporar ascunse.
        for (KnownBall other : otherBalls) {
            Target t = other.observation;
            other.observation = new Target(t.label,
                    t.centerX + best.dx * t.imageWidth / 2.0,
                    t.centerY + best.dy * t.imageHeight / 2.0,
                    t.radiusPixels, t.areaPixels, t.imageWidth, t.imageHeight);
        }
        return best.target;
    }

    private SceneMatch sceneAt(List<Target> current, List<Target> remainingPrevious,
            int anchor, Target previousAnchor, double dx, double dy) {
        Target candidate = current.get(anchor);
        double total = matchScore(candidate, previousAnchor, dx, dy);
        boolean[] used = new boolean[current.size()];
        used[anchor] = true;
        int support = 0;
        for (Target other : remainingPrevious) {
            int closest = -1;
            double difference = Double.POSITIVE_INFINITY, runnerUp = Double.POSITIVE_INFINITY;
            for (int index = 0; index < current.size(); index++) {
                if (used[index]) continue;
                double score = matchScore(current.get(index), other, dx, dy);
                if (score < difference) {
                    runnerUp = difference;
                    difference = score;
                    closest = index;
                } else if (score < runnerUp) runnerUp = score;
            }
            if (closest >= 0 && difference <= settings.targetMatchScore
                    && runnerUp - difference > settings.targetAmbiguityMargin) {
                used[closest] = true;
                support++;
                total += difference;
            }
        }
        // Două sau mai multe cercuri distincte trebuie să confirme aceeași deplasare.
        return support == 0 ? null : new SceneMatch(candidate, dx, dy, total / (support + 1), support);
    }

    private boolean selectedCanBeAbsent(List<Target> current, List<Target> previous, SceneMatch selected) {
        if (previous.size() < selected.support + 1) return false;
        // Verificăm și explicația în care numai vecinii au rămas, fără mingea aleasă.
        for (int prior = 0; prior < previous.size(); prior++) {
            Target previousAnchor = previous.get(prior);
            List<Target> remaining = new ArrayList<>(previous);
            remaining.remove(prior);
            for (int anchor = 0; anchor < current.size(); anchor++) {
                Target candidate = current.get(anchor);
                if (matchScore(candidate, previousAnchor) > settings.targetMatchScore) continue;
                double dx = candidate.horizontalError - previousAnchor.horizontalError;
                double dy = candidate.verticalError - previousAnchor.verticalError;
                SceneMatch absent = sceneAt(current, remaining, anchor, previousAnchor, dx, dy);
                if (absent != null && (absent.support > selected.support
                        || (absent.support == selected.support
                        && absent.score <= selected.score + settings.targetAmbiguityMargin))) return true;
            }
        }
        return false;
    }

    private boolean fitsOtherBall(Target target, double selectedDifference) {
        for (KnownBall other : otherBalls) {
            if (matchScore(target, other.observation)
                    <= selectedDifference + settings.targetAmbiguityMargin) return true;
        }
        return false;
    }

    private boolean rememberOtherBalls(List<Target> targets, Target selected) {
        // One-to-one updates stop two nearby competitors from collapsing into one record.
        int existingCount = otherBalls.size();
        boolean[] updated = new boolean[existingCount];
        for (Target target : targets) {
            if (target == null || target == selected || !target.isUsable()) continue;
            int closest = -1;
            double best = settings.targetMatchScore;
            for (int index = 0; index < existingCount; index++) {
                KnownBall other = otherBalls.get(index);
                if (updated[index]) continue;
                double difference = matchScore(target, other.observation);
                if (difference <= best) { best = difference; closest = index; }
            }
            if (closest >= 0) {
                KnownBall other = otherBalls.get(closest);
                other.observation = target;
                updated[closest] = true;
            } else {
                if (otherBalls.size() >= 64) {
                    halt("Too many ambiguous ball observations; check camera filtering");
                    return false;
                }
                otherBalls.add(new KnownBall(target));
            }
        }
        previousVisibleOthers.clear();
        for (Target target : targets)
            if (target != null && target != selected && target.isUsable()) previousVisibleOthers.add(target);
        return true;
    }

    private static double matchScore(Target current, Target previous) {
        return matchScore(current, previous, 0, 0);
    }

    private static double matchScore(Target current, Target previous, double dx, double dy) {
        if (previous == null || !current.label.equals(previous.label)
                || current.imageWidth != previous.imageWidth || current.imageHeight != previous.imageHeight)
            return Double.POSITIVE_INFINITY;
        double areaRatio = current.areaPixels / previous.areaPixels;
        if (areaRatio < 1.0 / 3 || areaRatio > 3) return Double.POSITIVE_INFINITY;
        // Asociere între imagini: centru apropiat și arie asemănătoare, fără poziție în teren.
        return Math.hypot(current.horizontalError - previous.horizontalError - dx,
                current.verticalError - previous.verticalError - dy) + 0.15 * Math.abs(Math.log(areaRatio));
    }

    private static Command stationary(String message) { return new Command(0, 0, message); }
    private static double clip(double value, double low, double high) { return Math.max(low, Math.min(high, value)); }
    private static double wrapRadians(double value) { return Math.atan2(Math.sin(value), Math.cos(value)); }
}
