package org.firstinspires.ftc.teamcode.hive.wrapper;

import com.pedropathing.follower.Follower;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotor;
import org.firstinspires.ftc.teamcode.hive.BallTracker;
import org.firstinspires.ftc.teamcode.hive.PickupConfirmer;

public class BallHunt extends PedroWrangler {

    public BallHunt(Follower follower, Limelight3A limelight, DcMotor intakeOrNull) {
        super(follower, limelight, intakeOrNull);
    }

    public BallHunt(Follower follower, BallTracker tracker, DcMotor intakeOrNull) {
        super(follower, tracker, intakeOrNull);
    }

    public BallHunt(Follower follower, BallTracker tracker, DcMotor intakeOrNull,
                    FullSensor fullOrNull) {
        super(follower, tracker, intakeOrNull, fullOrNull);
    }

    @Override public BallHunt reds()      { super.reds(); return this; }
    @Override public BallHunt blues()     { super.blues(); return this; }
    @Override public BallHunt yellows()   { super.yellows(); return this; }
    @Override public BallHunt alliance()  { super.alliance(); return this; }
    @Override public BallHunt everything(){ super.everything(); return this; }
    @Override public BallHunt within(double seconds) { super.within(seconds); return this; }
    @Override public BallHunt clear()     { super.clear(); return this; }
    @Override public BallHunt withPickupConfirmer(PickupConfirmer c) { super.withPickupConfirmer(c); return this; }

    public BallHunt collect(int n) {
        if (n <= 0) grabAll(); else grabUpTo(n);
        return this;
    }

    public String state() {
        return isActive() ? "running" : isDone() ? "done" : "idle";
    }
}
