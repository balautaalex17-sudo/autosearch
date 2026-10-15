/*
 * BallChaseController - no-odometry ball chase, packaged as a reusable tool
 * instead of an OpMode (SEARCHING -> CHASING -> COASTING -> PICKUP -> DONE).
 * Class docs moved to MODULES.md (#ballchasecontroller).
 */
package org.firstinspires.ftc.teamcode.hive;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public class BallChaseController {

    public enum State { IDLE, SEARCHING, CHASING, COASTING, PICKUP, DONE }

    /* All tunables live in ONE file: HiveConfig. This class reads them at point
     * of use, so editing HiveConfig (or a config system driving it at runtime)
     * takes effect immediately - nothing is copied here at class load. */

    private final BallTracker tracker;
    private final DcMotor lf, rf, lb, rb;
    private final DcMotor intake;                         // may be null

    private State state = State.IDLE;
    private String stopReason = "Not started";
    private int pickups = 0;
    private int confirmedPickups = 0;
    private final ElapsedTime total = new ElapsedTime();
    private int failedPickups = 0;                        // dwell elapsed but unconfirmed within the confirm window
    private int maxPickups = 0;                           // 0 = unlimited
    private PickupConfirmer pickConfirm = null;

    private final ElapsedTime lastSeen = new ElapsedTime();
    private final ElapsedTime pickupTimer = new ElapsedTime();
    private double lastSeenDist = Double.MAX_VALUE;

    private final ElapsedTime searchClock = new ElapsedTime();  // sweep-cap bookkeeping
    private double searchSwept = 0;                            // dead-reckoned rotation while searching
    private boolean searchingWas = false;                      // was the LAST drive a search turn?

    public BallChaseController(BallTracker tracker, DcMotor lf, DcMotor rf,
                               DcMotor lb, DcMotor rb, DcMotor intakeOrNull) {
        this.tracker = tracker;
        this.lf = lf; this.rf = rf; this.lb = lb; this.rb = rb;
        this.intake = intakeOrNull;
    }

    /** Current robot directions (all REVERSE, per the corrected AutoSearch). Call once
     *  in your OpMode init unless a flipped gearbox changes the wiring. */
    public static void configureMecanumDirections(DcMotor lf, DcMotor rf,
                                                  DcMotor lb, DcMotor rb) {
        lf.setDirection(DcMotorSimple.Direction.REVERSE);
        lb.setDirection(DcMotorSimple.Direction.REVERSE);
        rf.setDirection(DcMotorSimple.Direction.REVERSE);
        rb.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    /* ---------------- public API ---------------- */

    public void setMaxPickups(int n) { maxPickups = n; }
    public int getConfirmedPickups() { return confirmedPickups; }
    public int getPickups()           { return pickups; }
    public int getFailedPickups()     { return failedPickups; }
    public State getState()           { return state; }
    public String getStopReason()     { return stopReason; }
    public boolean isDone()           { return state == State.DONE; }
    public boolean isActive()         { return state != State.IDLE && state != State.DONE; }

    /** Set a sensor check for a real ball entering the intake (color sensor,
     *  beam break, or current spike). Without one, pickups are counted after
     *  every dwell. */
    public void setPickupConfirmer(PickupConfirmer c) { pickConfirm = c; }

    /** Begin a fresh hunt: reset pickups and the target lock. */
    public void start() {
        stopReason = "Running";
        pickups = 0;
        confirmedPickups = 0;
        lastSeenDist = Double.MAX_VALUE;
        total.reset();
        if (pickConfirm != null) pickConfirm.reset();
        failedPickups = 0;
        tracker.reset();
        searchSwept = 0;
        searchingWas = false;
        state = State.SEARCHING;
    }

    /** Stop everything: motors zeroed, intake off, back to IDLE. */
    public void abort() {
        if (isActive()) stopReason = "Stopped by caller";
        drive(0, 0, 0);
        setIntake(0);
        tracker.reset();
        state = State.IDLE;
    }

    private void finish(String reason) {
        abort();
        stopReason = reason;
        state = State.DONE;
    }

    /** Drive the state machine one step. Call every loop while active. */
    public void update() {
        if (!isActive()) return;
        if (pickConfirm != null) pickConfirm.sample();

        if (!HiveConfig.driveGeometryValid()) {
            finish("Invalid camera / pickup geometry"); return;
        }
        if (HiveConfig.HUNT_BUDGET_SEC > 0 && total.seconds() >= HiveConfig.HUNT_BUDGET_SEC) {
            finish("Hunt time limit reached"); return;
        }
        BallTracker.Sighting s = tracker.update();
        if (!tracker.isSourceHealthy()) { finish("Camera fault"); return; }
        if (s != null && !Double.isFinite(s.distIn)) { drive(0, 0, 0); setIntake(0); return; }

        if (state == State.PICKUP) {
            doPickup();
            return;
        }

        if (s == null) {
            if (tracker.getConfirmStreak() > 0) { drive(0, 0, 0); setIntake(0); return; }
            noTarget();
            return;
        }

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
                    drive(HiveConfig.COAST_POWER, 0, 0);
                    return;
                }
                state = State.PICKUP;
                pickupTimer.reset();
                drive(0, 0, 0);
                return;
            }
            // A predicted turn uses the last-known angle, which goes STALE while
            // the ball is missing - after PREDICT_TURN_MS of no real sighting,
            // hold position instead of creeping toward an old angle.
            if (lastSeen.milliseconds() > HiveConfig.PREDICT_TURN_MS) {
                drive(0, 0, 0);
                return;
            }
            double turn = Range.clip(tx * HiveConfig.TURN_KP, -HiveConfig.MAX_TURN, HiveConfig.MAX_TURN);
            if (Math.abs(tx) >= HiveConfig.AIM_TOL_DEG && Math.abs(turn) < HiveConfig.MIN_TURN) turn = Math.copySign(HiveConfig.MIN_TURN, tx);
            drive(0, 0, turn);
            return;
        }

        // ---- real target: chase it ----
        boolean aimed = Math.abs(tx) < HiveConfig.AIM_TOL_DEG;

        if (s.distIn <= HiveConfig.STOP_DIST && aimed) {
            state = State.PICKUP;
            pickupTimer.reset();
            drive(0, 0, 0);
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
        drive(fwd, 0, turn);
    }

    public void addTelemetry(Telemetry t) {
        BallTracker.Sighting s = tracker.getLast();
        t.addData("chase", "%s  completed attempts=%d/%s failed=%d", state, pickups,
                  maxPickups > 0 ? Integer.toString(maxPickups) : "unlimited",
                  failedPickups);
        t.addData("sensor-confirmed pickups", confirmedPickups);
        if (s != null) {
            t.addData("chase target", "tx=%+.1f ty=%+.1f dist=%.1f in cls=%d conf=%.2f%s",
                    s.txDeg, s.tyDeg, s.distIn, s.classId, s.confidence,
                    s.predicted ? " (predicted)" : "");
        } else {
            t.addData("chase target", "none");
        }
    }

    /* ---------------- states ---------------- */

    private void doPickup() {
        drive(0, 0, 0);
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
                drive(HiveConfig.COAST_POWER, 0, 0);   // ball went under the intake: keep going straight
            } else {
                state = State.PICKUP;
                pickupTimer.reset();
                drive(0, 0, 0);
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
        if (searchingWas) {
            double dt = Math.min(searchClock.seconds(), 0.1);
            searchSwept += HiveConfig.SEARCH_TURN * HiveConfig.TURN_RATE_RAD_PER_POWER_SEC * dt;
            if (searchSwept >= Math.toRadians(HiveConfig.SEARCH_SWEEP_DEG)) {
                finish("Search sweep finished without a target");
                return;
            }
        }
        searchClock.reset();
        searchingWas = true;
        setIntake(0);
        drive(0, 0, HiveConfig.SEARCH_TURN);
    }

    /* ---------------- helpers ---------------- */

    /** Mecanum: fwd + = forward, strafe + = right, turn + = clockwise. Normalized. */
    private void drive(double fwd, double strafe, double turn) {
        if (!Double.isFinite(fwd) || !Double.isFinite(strafe) || !Double.isFinite(turn)) { fwd = strafe = turn = 0; }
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
    }

    private void setIntake(double power) {
        if (intake != null) intake.setPower(Double.isFinite(power) ? Range.clip(power, -1, 1) : 0);
    }
}
