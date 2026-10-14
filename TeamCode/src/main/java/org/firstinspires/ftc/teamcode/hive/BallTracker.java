package org.firstinspires.ftc.teamcode.hive;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

public class BallTracker {

    public static final int CLASS_YELLOW_NEUTRAL = HiveConfig.CLASS_YELLOW_NEUTRAL;
    public static final int CLASS_RED            = HiveConfig.CLASS_RED;
    public static final int CLASS_BLUE           = HiveConfig.CLASS_BLUE;
    public static final Set<Integer> CLASSES_RED_BLUE = setOf(CLASS_RED, CLASS_BLUE);
    public static final Set<Integer> CLASSES_ALL      = setOf(CLASS_RED, CLASS_BLUE, CLASS_YELLOW_NEUTRAL);

    public static class Sighting {
        public final int    classId;
        public final double txDeg;
        public final double tyDeg;
        public final double confidence;
        public final double distIn;
        public final boolean predicted;

        public Sighting(int classId, double txDeg, double tyDeg, double confidence, boolean predicted, double distIn) {
            this.classId    = classId;
            this.txDeg      = txDeg;
            this.tyDeg      = tyDeg;
            this.confidence = confidence;
            this.predicted  = predicted;
            this.distIn     = distIn;
        }
    }

    public static final class RawDet {
        public final int    classId;
        public final double txDeg, tyDeg, confidence, area;
        public RawDet(int classId, double txDeg, double tyDeg, double confidence, double area) {
            this.classId    = classId;
            this.txDeg      = txDeg;
            this.tyDeg      = tyDeg;
            this.confidence = confidence;
            this.area       = area;
        }
    }

    public interface DetectionSource {
        default void refresh() {}
        default boolean healthy() { return stalenessMs() >= 0 && stalenessMs() <= HiveConfig.MAX_STALENESS_MS; }
        List<RawDet> latest();
        long stalenessMs();

        long frame();
    }

    private final DetectionSource source;
    private Set<Integer> allowed = new HashSet<>(CLASSES_RED_BLUE);

    private Double lockTx = null, lockTy = null;
    private Integer lockClass = null;
    private final ElapsedTime lockAge = new ElapsedTime();
    private Sighting locked = null;
    private Sighting last = null;

    private int    confirmFrames  = 0;
    private double confirmGateDeg = 0;
    private int    confirmStreak  = 0;
    private long   lastConfirmFrame = -1;
    private Integer confirmClass = null;
    private Double  confirmTx = null, confirmTy = null;

    public BallTracker(Limelight3A limelight) {
        this(new LimelightDetectionSource(() -> limelight == null ? null : limelight.getLatestResult()));
    }

    public BallTracker(DetectionSource source) {
        this.source = source;
    }

    public void setAllowedClasses(Set<Integer> classes) {
        reset();
        this.allowed = new HashSet<>(classes);
    }

    public void setAllowedClasses(Integer... classes) {
        setAllowedClasses(setOf(classes));
    }

    public void addAllowedClass(int classId) {
        allowed.add(classId);
    }

    public boolean isAllowed(int classId) {
        return allowed.contains(classId);
    }

    public Set<Integer> getAllowedClasses() {
        return allowed;
    }

    public void reset() {
        lockClass = null;
        lockTx = null;
        lockTy = null;
        locked = null;
        last = null;
        resetCandidate();
    }

    public BallTracker requireConfirmation(int frames) {
        this.confirmFrames = frames <= 0 ? -1 : frames;
        return this;
    }

    public BallTracker requireConfirmation(int frames, double gateDeg) {
        requireConfirmation(frames);
        if (gateDeg > 0) this.confirmGateDeg = gateDeg;
        return this;
    }

    public boolean hasConfirmedTarget() {
        return locked != null;
    }

    public int getConfirmStreak() {
        return confirmStreak;
    }

    public int getConfirmationFrames() {
        return effConfirmFrames();
    }

    public void refreshSource() { source.refresh(); }

    public boolean isSourceHealthy() { return source.healthy(); }

    public Sighting update() {
        refreshSource();
        return updateFromSnapshot();
    }

    public Sighting updateFromSnapshot() {
        last = compute();
        return last;
    }

    public Sighting getLast() {
        return last;
    }

    public long getFrame() {
        return source.frame();
    }

    public long getStalenessMs() {
        return source.stalenessMs();
    }

    public List<RawDet> getGatedDetections() {
        if (!source.healthy()) return null;
        List<RawDet> dets = source.latest();
        if (dets == null || dets.isEmpty()) return null;

        List<RawDet> out = new java.util.ArrayList<>();
        for (RawDet d : dets) {
            if (!allowed.contains(d.classId)) continue;
            if (!usable(d)) continue;
            out.add(d);
        }
        return out;
    }

    public List<RawDet> getConfidentResults() {
        if (!source.healthy()) return null;
        List<RawDet> dets = source.latest();
        if (dets == null || dets.isEmpty()) return null;

        List<RawDet> out = new java.util.ArrayList<>();
        for (RawDet d : dets) {
            if (!usable(d)) continue;
            out.add(d);
        }
        return out;
    }

    public void lockOn(int classId, double txDeg, double tyDeg, double confidence) {
        reset();
        if (!Double.isFinite(txDeg) || !Double.isFinite(tyDeg) || !Double.isFinite(confidence)) return;
        if (effConfirmFrames() > 1) {
            confirmClass = classId;
            confirmTx = txDeg;
            confirmTy = tyDeg;

            lastConfirmFrame = source.frame();
            return;
        }
        lockClass = classId;
        lockTx = txDeg;
        lockTy = tyDeg;
        lockAge.reset();
        locked = new Sighting(classId, txDeg, tyDeg, confidence, false, groundRange(tyDeg));
    }

    public double groundRange(double tyDeg) {
        double depression = HiveConfig.CAM_PITCH_DEG - tyDeg;
        if (!Double.isFinite(depression) || depression < 1.0 || depression >= 89.0
                || !Double.isFinite(HiveConfig.CAM_H) || !Double.isFinite(HiveConfig.BALL_H)
                || HiveConfig.CAM_H <= HiveConfig.BALL_H) return Double.NaN;
        return (HiveConfig.CAM_H - HiveConfig.BALL_H) / Math.tan(Math.toRadians(depression));
    }

    private Sighting compute() {
        if (!source.healthy()) { reset(); return null; }
        List<RawDet> dets = source.latest();

        if (dets == null || dets.isEmpty()) {
            return coastOrDrop();
        }

        RawDet nearest = null;
        RawDet lockMatch = null;
        double bestJump = Double.MAX_VALUE;

        for (RawDet d : dets) {
            if (!allowed.contains(d.classId)) continue;
            if (lockClass != null && d.classId != lockClass) continue;
            if (!usable(d)) continue;

            if (nearest == null || d.tyDeg < nearest.tyDeg) {
                nearest = d;
            }
            if (lockTx != null) {
                double jump = Math.hypot(d.txDeg - lockTx, d.tyDeg - lockTy);
                if (jump < bestJump) {
                    bestJump = jump;
                    lockMatch = d;
                }
            }
        }

        if (nearest == null) return coastOrDrop();

        if (lockTx != null && lockMatch != null && bestJump <= HiveConfig.LOCK_GATE_DEG
                && lockAge.milliseconds() <= HiveConfig.LOCK_LOST_MS) {
            if (source.frame() == lastAdoptFrame) return locked;
            return adopt(lockMatch);
        }
        if (locked != null && lockAge.milliseconds() <= HiveConfig.LOCK_LOST_MS) {
            return lockedPredicted();
        }
        if (effConfirmFrames() > 1) {
            return confirmStep(dets);
        }
        return adopt(nearest);
    }

    private Sighting confirmStep(List<RawDet> dets) {
        long f = source.frame();
        if (f == lastConfirmFrame) return null;
        lastConfirmFrame = f;
        RawDet match = null;
        if (confirmClass != null) {
            double gate = effConfirmGate();
            double bestJump = Double.MAX_VALUE;
            for (RawDet d : dets) {
                if (!allowed.contains(d.classId) || d.classId != confirmClass) continue;
                if (!usable(d)) continue;
                double jump = Math.hypot(d.txDeg - confirmTx, d.tyDeg - confirmTy);
                if (jump < bestJump) { bestJump = jump; match = d; }
            }
            if (match == null || bestJump > gate) {
                resetCandidate();
                return null;
            }
            confirmTx = match.txDeg;
            confirmTy = match.tyDeg;
            confirmStreak++;
            if (confirmStreak >= effConfirmFrames()) {
                confirmClass = null;
                confirmTx = null;
                confirmTy = null;
                return adopt(match);
            }
            return null;
        }
        for (RawDet d : dets) {
            if (!allowed.contains(d.classId)) continue;
            if (!usable(d)) continue;
            if (match == null || d.tyDeg < match.tyDeg) match = d;
        }
        if (match == null) return null;
        confirmClass = match.classId;
        confirmTx = match.txDeg;
        confirmTy = match.tyDeg;
        confirmStreak = 1;
        return null;
    }

    private int effConfirmFrames() {
        if (confirmFrames < 0) return 0;
        return confirmFrames > 0 ? confirmFrames : HiveConfig.CONFIRM_FRAMES;
    }

    private double effConfirmGate() {
        return confirmGateDeg > 0 ? confirmGateDeg : HiveConfig.CONFIRM_GATE_DEG;
    }

    private void resetCandidate() {
        confirmClass = null;
        confirmTx = null;
        confirmTy = null;
        confirmStreak = 0;
    }

    private long lastAdoptFrame = Long.MIN_VALUE;

    private Sighting adopt(RawDet d) {
        lastAdoptFrame = source.frame();
        lockClass = d.classId;
        lockTx = d.txDeg;
        lockTy = d.tyDeg;
        lockAge.reset();
        locked = new Sighting(d.classId, lockTx, lockTy, d.confidence,
                              false, groundRange(lockTy));
        return locked;
    }

    private Sighting lockedPredicted() {
        if (locked == null) return null;
        return new Sighting(locked.classId, locked.txDeg, locked.tyDeg, locked.confidence,
                            true, locked.distIn);
    }

    private Sighting coastOrDrop() {
        resetCandidate();
        if (locked != null && lockAge.milliseconds() <= HiveConfig.LOCK_LOST_MS) {
            return lockedPredicted();
        }
        dropLock();
        return null;
    }

    private void dropLock() {
        lockClass = null;
        lockTx = null;
        lockTy = null;
        locked = null;
        resetCandidate();
    }

    private static boolean usable(RawDet d) {
        return d != null && d.classId >= 0 && d.classId <= 2
                && Double.isFinite(d.txDeg) && Math.abs(d.txDeg) < 90
                && Double.isFinite(d.tyDeg) && Math.abs(d.tyDeg) < 90
                && Double.isFinite(d.confidence) && d.confidence >= HiveConfig.MIN_CONF && d.confidence <= 1
                && Double.isFinite(d.area) && d.area > 0 && d.area <= 100;
    }

    private static Set<Integer> setOf(Integer... ids) {
        return new HashSet<>(Arrays.asList(ids));
    }
}
