package org.firstinspires.ftc.teamcode.hive;

import com.pedropathing.follower.Follower;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public class BallHunt {

    private final BallChaseFollower hunt;
    private final Follower follower;

    public BallHunt(Follower follower, Limelight3A limelight, DcMotor intakeOrNull) {
        this(follower, new BallTracker(limelight), intakeOrNull);
    }

    public BallHunt(Follower follower, BallTracker tracker, DcMotor intakeOrNull) {
        this.hunt = new BallChaseFollower(follower, tracker, intakeOrNull);
        this.follower = follower;
        hunt.setAllowedClasses(BallTracker.CLASSES_RED_BLUE);
        hunt.setMaxPickups(1);
        hunt.setTimeBudgetSec(15.0);
    }

    public BallHunt reds() {
        hunt.setAllowedClasses(BallTracker.CLASS_RED);
        return this;
    }

    public BallHunt blues() {
        hunt.setAllowedClasses(BallTracker.CLASS_BLUE);
        return this;
    }

    public BallHunt yellows() {
        hunt.setAllowedClasses(BallTracker.CLASS_YELLOW_NEUTRAL);
        return this;
    }

    public BallHunt alliance() {
        hunt.setAllowedClasses(BallTracker.CLASSES_RED_BLUE);
        return this;
    }

    public BallHunt everything() {
        hunt.setAllowedClasses(BallTracker.CLASSES_ALL);
        return this;
    }

    public BallHunt collect(int n) {
        hunt.setMaxPickups(n);
        return this;
    }

    public BallHunt within(double seconds) {
        hunt.setTimeBudgetSec(seconds);
        return this;
    }

    public BallHunt confirmWhen(PickupConfirmer c) {
        hunt.setPickupConfirmer(c);
        return this;
    }

    public int go(LinearOpMode op) {
        try {
            hunt.start();
            while (op.opModeIsActive() && !hunt.isDone()) {
                hunt.update();
                follower.update();
                hunt.addTelemetry(op.telemetry);
                op.telemetry.update();
                op.idle();
            }
            return got();
        } finally { hunt.abort(); }
    }

    public void start() {
        hunt.start();
    }

    public void update() {
        hunt.update();
    }

    public void abort() {
        hunt.abort();
    }

    public boolean isDone() {
        return hunt.isDone();
    }

    public int got() {
        return hunt.getPickups();
    }

    public int gotConfirmed() {
        return hunt.getConfirmedPickups();
    }

    public int gotFailed() {
        return hunt.getFailedPickups();
    }

    public String state() {
        return hunt.getState().name();
    }

    public void addTelemetry(Telemetry t) {
        hunt.addTelemetry(t);
    }
}
