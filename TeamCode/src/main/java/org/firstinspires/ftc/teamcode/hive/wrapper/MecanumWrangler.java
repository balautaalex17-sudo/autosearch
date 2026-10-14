package org.firstinspires.ftc.teamcode.hive.wrapper;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.hive.BallTracker;
import org.firstinspires.ftc.teamcode.hive.HiveConfig;

public class MecanumWrangler extends BallWrangler {

    public interface PoseRouter {
        RobotPose getPose();
        void startGoTo(RobotPose target, double speedPower);
        boolean isBusy();
        void stop();
        default void update() {}
    }

    public interface HeadingSource {
        double headingRad();
    }

    private final DcMotor lf, rf, lb, rb;
    private final PoseRouter router;
    private final HeadingSource headingSource;

    private double deadReckonHeading = 0;
    private double lastTurnCw = 0;
    private final ElapsedTime lastDrive = new ElapsedTime();

    public MecanumWrangler(BallTracker tracker, DcMotor lf, DcMotor rf, DcMotor lb, DcMotor rb,
                           DcMotor intakeOrNull) {
        this(tracker, lf, rf, lb, rb, intakeOrNull, null, null, null);
    }

    public MecanumWrangler(Limelight3A limelight, DcMotor lf, DcMotor rf, DcMotor lb, DcMotor rb,
                           DcMotor intakeOrNull) {
        this(new BallTracker(limelight), lf, rf, lb, rb, intakeOrNull, null, null, null);
    }

    public MecanumWrangler(BallTracker tracker, DcMotor lf, DcMotor rf, DcMotor lb, DcMotor rb,
                           DcMotor intakeOrNull, PoseRouter routerOrNull) {
        this(tracker, lf, rf, lb, rb, intakeOrNull, routerOrNull, null, null);
    }

    public MecanumWrangler(Limelight3A limelight, DcMotor lf, DcMotor rf, DcMotor lb, DcMotor rb,
                           DcMotor intakeOrNull, PoseRouter routerOrNull) {
        this(new BallTracker(limelight), lf, rf, lb, rb, intakeOrNull, routerOrNull, null, null);
    }

    public MecanumWrangler(Limelight3A limelight, DcMotor lf, DcMotor rf, DcMotor lb, DcMotor rb,
                           DcMotor intakeOrNull, PoseRouter routerOrNull, HeadingSource headingOrNull,
                           FullSensor fullOrNull) {
        this(new BallTracker(limelight), lf, rf, lb, rb, intakeOrNull, routerOrNull, headingOrNull, fullOrNull);
    }

    public MecanumWrangler(BallTracker tracker, DcMotor lf, DcMotor rf, DcMotor lb, DcMotor rb,
                           DcMotor intakeOrNull, PoseRouter routerOrNull, HeadingSource headingOrNull,
                           FullSensor fullOrNull) {
        super(tracker, intakeOrNull, fullOrNull);
        this.lf = lf; this.rf = rf; this.lb = lb; this.rb = rb;
        this.router = routerOrNull;
        this.headingSource = headingOrNull;
        lastDrive.reset();
    }

    public static void configureMecanumDirections(DcMotor lf, DcMotor rf,
                                                   DcMotor lb, DcMotor rb) {
        lf.setDirection(DcMotorSimple.Direction.REVERSE);
        lb.setDirection(DcMotorSimple.Direction.REVERSE);
        rf.setDirection(DcMotorSimple.Direction.REVERSE);
        rb.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    @Override protected boolean hasPose() { return router != null; }

    @Override protected RobotPose robotPose() {
        return router == null ? null : router.getPose();
    }

    @Override protected boolean goToPose(RobotPose p) {
        if (router == null) return false;
        router.startGoTo(p, HiveConfig.GO_TO_POWER);
        return true;
    }

    @Override protected boolean arrivedAtPose() {
        return router == null || !router.isBusy();
    }

    @Override protected void stopPoseMove() {
        if (router != null) router.stop();
    }

    @Override protected double headingRad() {
        if (headingSource != null) return headingSource.headingRad();
        if (router != null) {
            RobotPose p = router.getPose();
            if (p != null) return p.headingRad;
        }
        return wrap(deadReckonHeading);
    }

    @Override protected double cwDeltaSince(double startHeadingRad) {
        return -wrap(headingRad() - startHeadingRad);
    }

    @Override protected void loopHook() {
        if (router != null) router.update();
    }

    @Override protected void driveRobot(double fwd, double strafe, double turnCw) {
        if (!Double.isFinite(fwd) || !Double.isFinite(strafe) || !Double.isFinite(turnCw)) { fwd = strafe = turnCw = 0; }
        double dt = Math.min(lastDrive.seconds(), 0.1);
        lastDrive.reset();
        if (headingSource == null && router == null) {
            deadReckonHeading += -lastTurnCw * HiveConfig.TURN_RATE_RAD_PER_POWER_SEC * dt;
        }
        lastTurnCw = turnCw;

        double pLf = fwd + strafe + turnCw;
        double pRf = fwd - strafe - turnCw;
        double pLb = fwd - strafe + turnCw;
        double pRb = fwd + strafe - turnCw;

        double peak = Math.max(Math.max(Math.abs(pLf), Math.abs(pRf)),
                Math.max(Math.abs(pLb), Math.abs(pRb)));
        double scale = Math.min(1.0, HiveConfig.MAX_WHEEL_POWER / Math.max(1e-9, peak));
        lf.setPower(pLf * scale);
        rf.setPower(pRf * scale);
        lb.setPower(pLb * scale);
        rb.setPower(pRb * scale);
    }
}
