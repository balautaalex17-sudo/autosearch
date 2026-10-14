package org.firstinspires.ftc.teamcode.hive;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public class BallChaseController {

    public enum State { IDLE, SEARCHING, CHASING, COASTING, PICKUP, DONE }

    private final BallTracker tracker;
    private final DcMotor lf, rf, lb, rb;
    private final DcMotor intake;

    private State state = State.IDLE;
    private int pickups = 0;
    private int confirmedPickups = 0;
    private final ElapsedTime total = new ElapsedTime();
    private int failedPickups = 0;
    private int maxPickups = 0;
    private PickupConfirmer pickConfirm = null;

    private final ElapsedTime lastSeen = new ElapsedTime();
    private final ElapsedTime pickupTimer = new ElapsedTime();
    private double lastSeenDist = Double.MAX_VALUE;

    private final ElapsedTime searchClock = new ElapsedTime();
    private double searchSwept = 0;
    private boolean searchingWas = false;

    public BallChaseController(BallTracker tracker, DcMotor lf, DcMotor rf,
                               DcMotor lb, DcMotor rb, DcMotor intakeOrNull) {
        this.tracker = tracker;
        this.lf = lf; this.rf = rf; this.lb = lb; this.rb = rb;
        this.intake = intakeOrNull;
    }

    public static void configureMecanumDirections(DcMotor lf, DcMotor rf,
                                                  DcMotor lb, DcMotor rb) {
        lf.setDirection(DcMotorSimple.Direction.REVERSE);
        lb.setDirection(DcMotorSimple.Direction.REVERSE);
        rf.setDirection(DcMotorSimple.Direction.REVERSE);
        rb.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    public void setMaxPickups(int n) { maxPickups = n; }
    public int getConfirmedPickups() { return confirmedPickups; }
    public int getPickups()           { return pickups; }
    public int getFailedPickups()     { return failedPickups; }
    public State getState()           { return state; }
    public boolean isDone()           { return state == State.DONE; }
    public boolean isActive()         { return state != State.IDLE && state != State.DONE; }

    public void setPickupConfirmer(PickupConfirmer c) { pickConfirm = c; }

    public void start() {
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

    public void abort() {
        drive(0, 0, 0);
        setIntake(0);
        tracker.reset();
        state = State.IDLE;
    }

    public void update() {
        if (!isActive()) return;
        if (pickConfirm != null) pickConfirm.sample();

        if (!HiveConfig.driveGeometryValid() || (HiveConfig.HUNT_BUDGET_SEC > 0 && total.seconds() >= HiveConfig.HUNT_BUDGET_SEC)) {
            abort(); state = State.DONE; return;
        }
        BallTracker.Sighting s = tracker.update();
        if (!tracker.isSourceHealthy()) { abort(); state = State.DONE; return; }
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

        searchSwept = 0;
        searchingWas = false;

        double tx = s.txDeg;

        if (!s.predicted) {

            lastSeen.reset();
            lastSeenDist = s.distIn;
        } else {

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

            if (lastSeen.milliseconds() > HiveConfig.PREDICT_TURN_MS) {
                drive(0, 0, 0);
                return;
            }
            double turn = Range.clip(tx * HiveConfig.TURN_KP, -HiveConfig.MAX_TURN, HiveConfig.MAX_TURN);
            if (Math.abs(tx) >= HiveConfig.AIM_TOL_DEG && Math.abs(turn) < HiveConfig.MIN_TURN) turn = Math.copySign(HiveConfig.MIN_TURN, tx);
            drive(0, 0, turn);
            return;
        }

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

    private void doPickup() {
        drive(0, 0, 0);
        setIntake(HiveConfig.INTAKE_POWER);
        if (pickupTimer.milliseconds() < HiveConfig.PICKUP_DWELL_MS) return;

        boolean confirmed = pickConfirm == null || pickConfirm.isBallInIntake();
        if (!confirmed) {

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
        tracker.reset();
        if (maxPickups > 0 && pickups >= maxPickups) {
            setIntake(0);
            state = State.DONE;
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
                drive(HiveConfig.COAST_POWER, 0, 0);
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

    private void searchTurn() {
        if (searchingWas) {
            double dt = Math.min(searchClock.seconds(), 0.1);
            searchSwept += HiveConfig.SEARCH_TURN * HiveConfig.TURN_RATE_RAD_PER_POWER_SEC * dt;
            if (searchSwept >= Math.toRadians(HiveConfig.SEARCH_SWEEP_DEG)) {
                setIntake(0);
                drive(0, 0, 0);
                state = State.DONE;
                return;
            }
        }
        searchClock.reset();
        searchingWas = true;
        setIntake(0);
        drive(0, 0, HiveConfig.SEARCH_TURN);
    }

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
