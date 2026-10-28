/*
 * BallChaseController - reusable ball chase with optional coordinate tracking.
 * Default distance mode: SEARCHING -> CHASING -> COASTING -> PICKUP -> DONE.
 * Class docs moved to MODULES.md (#ballchasecontroller).
 */
package org.firstinspires.ftc.teamcode.hive;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import java.util.Locale;
import java.util.function.LongSupplier;

public class BallChaseController {

    public enum State { IDLE, WAITING, SEARCHING, CHASING, COASTING, PICKUP, DONE }

    /* All tunables live in ONE file: HiveConfig. This class reads them at point
     * of use, so editing HiveConfig (or a config system driving it at runtime)
     * takes effect immediately - nothing is copied here at class load. */

    private final BallTracker tracker;
    private final DcMotor lf, rf, lb, rb;
    private final DcMotor intake;                         // may be null
    private final LongSupplier clock;

    private State state = State.IDLE;
    private String stopReason = "Not started";
    private String lastMovement = "No movement commanded";
    private String lastMovingWheels = "none";
    private String targetAtLastMovement = "none";
    private String decisionReason = "Not started";
    private double commandedForward, commandedStrafe, commandedTurn;
    private int pickups = 0;
    private int confirmedPickups = 0;
    private final ElapsedTime total = new ElapsedTime();
    private int failedPickups = 0;                        // dwell elapsed but unconfirmed within the confirm window
    private int maxPickups = 0;                           // 0 = unlimited
    private PickupConfirmer pickConfirm = null;
    private boolean followVisibleTarget, followedBall;
    private RobotPoseSource poseSource;
    private final CoordinateTarget coordinateTarget = new CoordinateTarget();

    private final ElapsedTime lastSeen = new ElapsedTime();
    private final ElapsedTime pickupTimer = new ElapsedTime();
    private double lastSeenDist = Double.MAX_VALUE;

    private long searchAt, candidateAt, candidateFrame;
    private boolean candidateHold;
    private double searchSwept = 0;                            // dead-reckoned rotation while searching
    private boolean searchingWas = false;                      // was the LAST drive a search turn?

    public BallChaseController(BallTracker tracker, DcMotor lf, DcMotor rf,
                               DcMotor lb, DcMotor rb, DcMotor intakeOrNull) {
        this(tracker,lf,rf,lb,rb,intakeOrNull,System::nanoTime);
    }

    /** Injectable clock for candidate-stop and search-duration tests without a robot. */
    public BallChaseController(BallTracker tracker, DcMotor lf, DcMotor rf,
                               DcMotor lb, DcMotor rb, DcMotor intakeOrNull, LongSupplier clock) {
        this.tracker = tracker;
        this.lf = lf; this.rf = rf; this.lb = lb; this.rb = rb;
        this.intake = intakeOrNull;
        this.clock = clock;
    }

    /** Match the owner's working DECODE TeleOp: left REVERSE, right FORWARD. */
    public static void configureMecanumDirections(DcMotor lf, DcMotor rf,
                                                  DcMotor lb, DcMotor rb) {
        lf.setDirection(DcMotorSimple.Direction.REVERSE);
        lb.setDirection(DcMotorSimple.Direction.REVERSE);
        rf.setDirection(DcMotorSimple.Direction.FORWARD);
        rb.setDirection(DcMotorSimple.Direction.FORWARD);
    }

    /* ---------------- public API ---------------- */

    public void setMaxPickups(int n) { maxPickups = n; }
    /** Search for the first ball, then use Downloads-style following with stop on loss. */
    public void setFollowVisibleTarget(boolean enabled) { followVisibleTarget = enabled; }
    public boolean followsVisibleTarget() { return followVisibleTarget; }
    /** Save a destination from one image, then approach it using odometry without camera revalidation. */
    public void setCoordinateTracking(RobotPoseSource source) {
        if (source == null) throw new IllegalArgumentException("Coordinate tracking needs Pinpoint");
        poseSource = source;
        followVisibleTarget = true;
        tracker.requireConfirmation(1).withMinimumConfidence(HiveConfig.COORD_MIN_CONF);
    }
    public boolean tracksCoordinates() { return poseSource != null; }
    public boolean hasSavedDestination() { return tracksCoordinates() && followedBall; }
    public String getCoordinateTarget() { return coordinateTarget.describe(clock.getAsLong()); }
    public Integer getCoordinateClass() { return coordinateTarget.hasTarget() ? coordinateTarget.colour() : null; }
    public int getConfirmedPickups() { return confirmedPickups; }
    public int getPickups()           { return pickups; }
    public int getFailedPickups()     { return failedPickups; }
    public State getState()           { return state; }
    public String getStopReason()     { return stopReason; }
    public String getDecisionReason() { return decisionReason; }
    public double getCommandedForward() { return commandedForward; }
    public double getCommandedStrafe() { return commandedStrafe; }
    public double getCommandedTurn() { return commandedTurn; }
    public String getLastMovement() { return lastMovement; }
    public String getLastMovingWheels() { return lastMovingWheels; }
    public String getTargetAtLastMovement() { return targetAtLastMovement; }
    public boolean isDone()           { return state == State.DONE; }
    public boolean isActive()         { return state != State.IDLE && state != State.DONE; }

    /** Set a sensor check for a real ball entering the intake (color sensor,
     *  beam break, or current spike). Without one, pickups are counted after
     *  every dwell. */
    public void setPickupConfirmer(PickupConfirmer c) { pickConfirm = c; }

    /** Begin a fresh hunt: reset pickups and the target lock. */
    public void start() {
        stopReason = "Running";
        lastMovement = "No movement commanded";
        lastMovingWheels = "none";
        targetAtLastMovement = "none";
        decisionReason = "Waiting for first control update";
        commandedForward = commandedStrafe = commandedTurn = 0;
        pickups = 0;
        confirmedPickups = 0;
        lastSeenDist = Double.MAX_VALUE;
        total.reset();
        if (pickConfirm != null) pickConfirm.reset();
        failedPickups = 0;
        tracker.reset();
        searchSwept = 0;
        searchingWas = false;
        candidateHold = false;
        followedBall = false;
        coordinateTarget.reset();
        state = State.SEARCHING;
    }

    /** Stop everything: motors zeroed, intake off, back to IDLE. */
    public void abort() {
        if (isActive()) stopReason = "Stopped by caller";
        stopOutputs();
        coordinateTarget.reset();
        state = State.IDLE;
    }

    private void stopOutputs() {
        drive("Stop requested; zero outputs", 0, 0, 0);
        setIntake(0);
        tracker.reset();
        searchingWas = false;
        candidateHold = false;
    }

    private void finish(String reason) {
        stopOutputs(); // Keep the destination available for final arrival/fault diagnostics.
        stopReason = reason;
        decisionReason = reason;
        state = State.DONE;
    }

    /** Drive the state machine one step. Call every loop while active. */
    public void update() {
        if (!isActive()) return;
        long now=clock.getAsLong();
        // Charge only the preceding search command, before any candidate hold can return.
        if (searchingWas) {
            double dt=Math.max(0,Math.min((now-searchAt)/1e9,0.1));
            searchSwept+=Math.abs(commandedTurn)*HiveConfig.TURN_RATE_RAD_PER_POWER_SEC*dt;
        }
        searchingWas=false;
        if (!followVisibleTarget && pickConfirm != null) pickConfirm.sample();

        if (!followVisibleTarget && !HiveConfig.driveGeometryValid()) {
            finish("Invalid camera / pickup geometry"); return;
        }
        if (HiveConfig.HUNT_BUDGET_SEC > 0 && total.seconds() >= HiveConfig.HUNT_BUDGET_SEC) {
            finish("Hunt time limit reached"); return;
        }
        if (tracksCoordinates()) {
            followCoordinates();
            return;
        }
        BallTracker.Sighting s = tracker.update();
        if (!tracker.isSourceHealthy()) { finish("Camera fault"); return; }
        if (followVisibleTarget) {
            if (s == null && holdForCandidate(now)) {
                state = State.WAITING;
                return;
            }
            candidateHold = false;
            followVisibleBall(s);
            return;
        }
        if (s != null && !Double.isFinite(s.distIn)) { drive("Hold: invalid target range", 0, 0, 0); setIntake(0); return; }

        if (state == State.PICKUP) {
            doPickup();
            return;
        }

        if (s == null) {
            if (holdForCandidate(now)) return;
            noTarget();
            return;
        }

        candidateHold=false;
        searchSwept = 0;        // something is visible: a fresh sweep starts if it vanishes again
        searchingWas = false;

        double tx = s.txDeg;

        if (!s.predicted) {
            // trusted fresh detection: refresh the "last seen" close-distance bookkeeping
            lastSeen.reset();
            lastSeenDist = s.distIn;
        } else {
            // ball is momentarily missing but the lock is still fresh: mirror the
            // real-loss handling for close balls (coast, else pickup); otherwise keep
            // facing the last-known angle without advancing or resetting lastSeen.
            boolean wasClose = lastSeenDist <= HiveConfig.COAST_MAX_DIST;
            if (wasClose) {
                if (lastSeen.milliseconds() < HiveConfig.COAST_MS) {
                    state = State.COASTING;
                    setIntake(HiveConfig.INTAKE_POWER);
                    drive("Coast: close target lost briefly", HiveConfig.COAST_POWER, 0, 0);
                    return;
                }
                state = State.PICKUP;
                pickupTimer.reset();
                drive("Pickup: close-target coast ended", 0, 0, 0);
                return;
            }
            // A predicted turn uses the last-known angle, which goes STALE while
            // the ball is missing - after PREDICT_TURN_MS of no real sighting,
            // hold position instead of creeping toward an old angle.
            if (lastSeen.milliseconds() > HiveConfig.PREDICT_TURN_MS) {
                drive("Hold: predicted target too old to turn", 0, 0, 0);
                return;
            }
            double turn = Range.clip(tx * HiveConfig.TURN_KP, -HiveConfig.MAX_TURN, HiveConfig.MAX_TURN);
            if (Math.abs(tx) >= HiveConfig.AIM_TOL_DEG && Math.abs(turn) < HiveConfig.MIN_TURN) turn = Math.copySign(HiveConfig.MIN_TURN, tx);
            drive("Turn only: predicted target; no forward chase", 0, 0, turn);
            return;
        }

        // ---- real target: chase it ----
        boolean aimed = Math.abs(tx) < HiveConfig.AIM_TOL_DEG;

        if (s.distIn <= HiveConfig.STOP_DIST && aimed) {
            state = State.PICKUP;
            pickupTimer.reset();
            drive("Pickup: estimated range reached and aligned", 0, 0, 0);
            return;
        }
        double turn = Range.clip(tx * HiveConfig.TURN_KP, -HiveConfig.MAX_TURN, HiveConfig.MAX_TURN);

        if (!aimed && Math.abs(turn) < HiveConfig.MIN_TURN) turn = Math.copySign(HiveConfig.MIN_TURN, tx);
        double fwd = 0.0;
        if (s.distIn > HiveConfig.STOP_DIST && Math.abs(tx) < HiveConfig.DRIVE_MIN_TX) {
            fwd = Range.clip((s.distIn - HiveConfig.STOP_DIST) * HiveConfig.DRIVE_KP,
                    HiveConfig.MIN_FWD, HiveConfig.MAX_FWD);
        }

        state = State.CHASING;
        setIntake(HiveConfig.INTAKE_POWER);
        drive(fwd > 0 ? "Approach: target beyond pickup range and inside drive angle"
                : "Turn only: target outside drive angle or already close", fwd, 0, turn);
    }

    public void addTelemetry(Telemetry t) {
        BallTracker.Sighting s = tracker.getLast();
        t.addData("chase", "%s  completed attempts=%d/%s failed=%d", state, pickups,
                  maxPickups > 0 ? Integer.toString(maxPickups) : "unlimited",
                  failedPickups);
        t.addData("sensor-confirmed pickups", confirmedPickups);
        addDriveTelemetry(t);
        t.addData("last movement", lastMovement);
        t.addData("last moving wheels LF/RF/LB/RB", lastMovingWheels);
        t.addData("target at last movement", targetAtLastMovement);
        if (s != null) {
            t.addData("chase target", "tx=%+.1f ty=%+.1f dist=%.1f in cls=%d conf=%.2f%s",
                    s.txDeg, s.tyDeg, s.distIn, s.classId, s.confidence,
                    s.predicted ? " (predicted)" : "");
        } else {
            t.addData("chase target", "none");
        }
    }

    private void addDriveTelemetry(Telemetry t) {
        t.addData("drive now LF/RF/LB/RB", "%+.2f / %+.2f / %+.2f / %+.2f",
                lf.getPower(), rf.getPower(), lb.getPower(), rb.getPower());
    }

    /* ---------------- states ---------------- */

    private void followCoordinates() {
        setIntake(0);
        boolean acquiring = !coordinateTarget.hasTarget();
        if (acquiring) {
            tracker.update();
            if (!tracker.isSourceHealthy()) { finish("Camera fault"); return; }
        }
        RobotPoseSource.Sample pose = poseSource.read();
        long now = clock.getAsLong(); // read must finish before its age is checked
        if (acquiring && !tracker.isSourceHealthy()) { finish("Camera fault"); return; }
        String fault = coordinateTarget.update(pose, acquiring ? tracker.getGatedDetections() : null,
                acquiring ? tracker.getFrame() : 0, acquiring ? tracker.getStalenessMs() : 0, now);
        if (fault != null) { finish(fault); return; }
        if (!coordinateTarget.hasTarget()) {
            state = State.SEARCHING;
            searchTurn();
            return;
        }
        followedBall = true;
        double distance = coordinateTarget.range;
        double bearing = coordinateTarget.bearingDeg;
        if (distance <= HiveConfig.COORD_STOP_RANGE_IN) {
            finish("Estimated target reached");
            return;
        }
        double turn = Range.clip(bearing * HiveConfig.FOLLOW_TURN_KP,
                -HiveConfig.FOLLOW_MAX_TURN, HiveConfig.FOLLOW_MAX_TURN);
        if (Math.abs(bearing) < HiveConfig.AIM_TOL_DEG) turn = 0;
        else if (Math.abs(turn) < HiveConfig.MIN_TURN) turn = Math.copySign(HiveConfig.MIN_TURN, bearing);
        double forward = Math.abs(bearing) < HiveConfig.DRIVE_MIN_TX
                ? Range.clip((distance - HiveConfig.COORD_STOP_RANGE_IN) * HiveConfig.DRIVE_KP,
                        HiveConfig.MIN_FWD, HiveConfig.FOLLOW_FORWARD_POWER) : 0;
        state = State.CHASING;
        drive("Coordinate: saved destination; approach without camera revalidation", forward, 0, turn);
    }

    /** Both drive modes pause while confirming a candidate instead of rotating past it. */
    private boolean holdForCandidate(long now) {
        if (tracker.getConfirmStreak() > 0) {
            if (!candidateHold || tracker.getFrame()!=candidateFrame) {
                candidateAt=now;
                candidateFrame=tracker.getFrame();
            }
            candidateHold=true;
            drive("Hold: confirming target on distinct frames", 0, 0, 0);
            setIntake(0);
            return true;
        }
        if (candidateHold && (now-candidateAt)/1e6 < HiveConfig.CANDIDATE_LOST_HOLD_MS) {
            drive("Hold: candidate briefly lost; stay stopped and recheck", 0, 0, 0);
            setIntake(0);
            return true;
        }
        candidateHold=false;
        return false;
    }

    private void followVisibleBall(BallTracker.Sighting s) {
        setIntake(0);
        // A remembered lock is useful for matching a returning ball, but never authorizes motion.
        if (s == null || s.predicted) {
            if (!followedBall) {
                state = State.SEARCHING;
                searchTurn();
            } else {
                state = State.WAITING;
                drive("Hold: ball lost; stop and wait", 0, 0, 0);
            }
            return;
        }
        followedBall = true;
        state = State.CHASING;
        double turn = Range.clip(s.txDeg * HiveConfig.FOLLOW_TURN_KP,
                -HiveConfig.FOLLOW_MAX_TURN, HiveConfig.FOLLOW_MAX_TURN);
        drive("Approach: visible ball; fixed forward and steering",
                HiveConfig.FOLLOW_FORWARD_POWER, 0, turn);
    }

    private void doPickup() {
        drive("Pickup: wheels held; intake dwell / sensor check", 0, 0, 0);
        setIntake(HiveConfig.INTAKE_POWER);
        if (pickupTimer.milliseconds() < HiveConfig.PICKUP_DWELL_MS) return;

        boolean confirmed = pickConfirm == null || pickConfirm.isBallInIntake();
        if (!confirmed) {
            // Missed grab (ball bounced off / rolled away): keep the intake
            // on, but give up waiting past the confirm window instead of
            // crediting a pickup the robot never made. A window <= 0 is a
            // ONE-SHOT check at the end of the dwell - never wait forever.
            if (HiveConfig.PICKUP_CONFIRM_MS <= 0
                    || pickupTimer.milliseconds() >= HiveConfig.PICKUP_DWELL_MS + HiveConfig.PICKUP_CONFIRM_MS) {
                failedPickups++;
                tracker.reset();
                state = State.SEARCHING;
            }
            return;
        }

        pickups++;
        if (pickConfirm != null) confirmedPickups++;
        tracker.reset();                 // drop any lock so the next ball can be picked
        if (maxPickups > 0 && pickups >= maxPickups) {
            finish("Pickup attempt goal reached");
        } else {
            state = State.SEARCHING;
        }
    }

    private void noTarget() {
        boolean wasClose = (state == State.CHASING || state == State.COASTING)
                && lastSeenDist <= HiveConfig.COAST_MAX_DIST;

        if (wasClose) {
            if (lastSeen.milliseconds() < HiveConfig.COAST_MS) {
                state = State.COASTING;
                setIntake(HiveConfig.INTAKE_POWER);
                drive("Coast: close target lost briefly", HiveConfig.COAST_POWER, 0, 0);
            } else {
                state = State.PICKUP;
                pickupTimer.reset();
                drive("Pickup: close-target coast ended", 0, 0, 0);
            }
            return;
        }

        state = State.SEARCHING;
        searchTurn();
    }

    /** Rotate in place looking for a ball, but only inside the dead-reckoned
     *  SEARCH_SWEEP_DEG budget: an empty field makes the hunt end cleanly
     *  instead of spinning until the opmode is stopped. Only time actually
     *  spent turning counts (a pickup dwell or chase gap doesn't consume sweep). */
    private void searchTurn() {
        if (searchSwept >= Math.toRadians(HiveConfig.SEARCH_SWEEP_DEG)) {
            finish("Search sweep finished without a target");
            return;
        }
        searchAt=clock.getAsLong();
        searchingWas = true;
        setIntake(0);
        drive("Search: no confirmed target; rotate right", 0, 0,
                tracksCoordinates() ? HiveConfig.COORD_SEARCH_TURN : HiveConfig.SEARCH_TURN);
    }

    /* ---------------- helpers ---------------- */

    /** Mecanum: fwd + = forward, strafe + = right, turn + = clockwise. Normalized. */
    private void drive(String reason, double fwd, double strafe, double turn) {
        if (!Double.isFinite(fwd) || !Double.isFinite(strafe) || !Double.isFinite(turn)) { fwd = strafe = turn = 0; }
        decisionReason = reason;
        commandedForward = fwd;
        commandedStrafe = strafe;
        commandedTurn = turn;
        double pLf = fwd + strafe + turn;
        double pRf = fwd - strafe - turn;
        double pLb = fwd - strafe + turn;
        double pRb = fwd + strafe - turn;

        double peak = Math.max(Math.max(Math.abs(pLf), Math.abs(pRf)),
                Math.max(Math.abs(pLb), Math.abs(pRb)));
        double scale = Math.min(1.0, HiveConfig.MAX_WHEEL_POWER / Math.max(1e-9, peak));
        lf.setPower(pLf * scale);
        rf.setPower(pRf * scale);
        lb.setPower(pLb * scale);
        rb.setPower(pRb * scale);
        // Keep the last nonzero decision when finish()/abort() zeroes the motors.
        if (peak * scale > 0) {
            lastMovement = String.format(Locale.US, "%s: %s | forward=%+.2f strafe=%+.2f turn=%+.2f",
                    state, reason, fwd, strafe, turn);
            lastMovingWheels = String.format(Locale.US, "%+.2f / %+.2f / %+.2f / %+.2f",
                    pLf * scale, pRf * scale, pLb * scale, pRb * scale);
            BallTracker.Sighting s = tracker.getLast();
            targetAtLastMovement = s == null ? "No target in this frame"
                    : String.format(Locale.US, "tx=%+.1f ty=%+.1f range=%.1f cm cls=%d conf=%.2f%s",
                            s.txDeg, s.tyDeg, s.distIn * 2.54, s.classId, s.confidence,
                            s.predicted ? " (predicted)" : "");
            if (tracksCoordinates()) targetAtLastMovement = getCoordinateTarget();
        }
    }

    private void setIntake(double power) {
        if (intake != null) intake.setPower(Double.isFinite(power) ? Range.clip(power, -1, 1) : 0);
    }
}
