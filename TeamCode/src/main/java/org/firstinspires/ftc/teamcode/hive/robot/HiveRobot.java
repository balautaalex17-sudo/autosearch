package org.firstinspires.ftc.teamcode.hive.robot;

import android.content.Context;
import android.content.SharedPreferences;
import com.pedropathing.follower.Follower;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.Hardware.DrivetrainHardware;
import org.firstinspires.ftc.teamcode.hive.*;
import org.firstinspires.ftc.teamcode.hive.wrapper.MecanumWrangler;
import org.firstinspires.ftc.teamcode.hive.wrapper.PedroWrangler;

/** The current robot's hardware, shared by the Hive OpModes and reusable API. */
public final class HiveRobot implements AutoCloseable {
    public final DrivetrainHardware drive;
    public final DcMotorEx intake;
    public final Limelight3A camera;
    public final LimelightDetectionSource source;
    public final BallTracker tracker;
    public final RobotCalibration calibration;
    public final PickupConfirmer pickupConfirmer;

    public static SharedPreferences preferences(HardwareMap map) {
        return map.appContext.getSharedPreferences("hive_robot_v2", Context.MODE_PRIVATE);
    }

    public HiveRobot(HardwareMap map) {
        calibration = RobotCalibration.load(preferences(map));
        calibration.apply();
        drive = new DrivetrainHardware(map);
        drive.initAutonomous();
        intake = map.get(DcMotorEx.class, HiveConfig.MOTOR_INTAKE);
        intake.setPower(0);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        camera = map.get(Limelight3A.class, HiveConfig.LIMELIGHT_NAME);
        source = new LimelightDetectionSource(camera);
        tracker = new BallTracker(source);
        tracker.setAllowedClasses(BallTracker.CLASS_YELLOW_NEUTRAL);
        String beamName = calibration.beamName == null || calibration.beamName.trim().isEmpty()
                ? HiveConfig.PICKUP_BEAM_NAME : calibration.beamName;
        if (beamName.trim().isEmpty()) {
            pickupConfirmer = null;
        } else {
            DigitalChannel beam = map.get(DigitalChannel.class, beamName);
            beam.setMode(DigitalChannel.Mode.INPUT);
            // Optional ACTIVE-LOW beam: each newly blocked transition can credit only one pickup.
            pickupConfirmer = new BeamPickupConfirmer(() -> !beam.getState());
        }
    }

    public void startCamera() {
        camera.setPollRateHz(HiveConfig.LIMELIGHT_POLL_RATE_HZ);
        camera.pipelineSwitch(HiveConfig.LIMELIGHT_PIPELINE);
        camera.start();
    }

    public BallChaseController controller() {
        requireCalibration(false);
        BallChaseController c = new BallChaseController(tracker, drive.leftfront, drive.rightfront,
                drive.leftback, drive.rightback, intake);
        c.setPickupConfirmer(pickupConfirmer);
        return c;
    }

    public MecanumWrangler mecanum() {
        requireCalibration(false);
        MecanumWrangler w = new MecanumWrangler(tracker, drive.leftfront, drive.rightfront,
                drive.leftback, drive.rightback, intake);
        w.yellows().withPickupConfirmer(pickupConfirmer).within(HiveConfig.HUNT_BUDGET_SEC);
        return w;
    }

    public PedroWrangler pedro(Follower follower) {
        requireCalibration(true);
        PedroWrangler w = new PedroWrangler(follower, tracker, intake);
        w.yellows().withPickupConfirmer(pickupConfirmer).within(HiveConfig.HUNT_BUDGET_SEC);
        return w;
    }

    private void requireCalibration(boolean field) {
        String issue = field ? calibration.fieldProblem() : calibration.driveProblem();
        if (issue != null) throw new IllegalStateException(issue);
    }

    @Override public void close() {
        try { drive.stop(); } finally {
            try { intake.setPower(0); } finally { camera.stop(); }
        }
    }
}
