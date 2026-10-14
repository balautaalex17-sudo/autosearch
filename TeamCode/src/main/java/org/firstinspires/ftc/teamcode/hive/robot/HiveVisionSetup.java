package org.firstinspires.ftc.teamcode.hive.robot;

import android.content.SharedPreferences;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.hive.*;

/** Preview and calibration only. This OpMode never obtains or powers a motor. */
@TeleOp(name = "Hive Vision Setup", group = "Hive")
public class HiveVisionSetup extends LinearOpMode {
    private static final String[] NAMES = {
            "Lens height cm", "Downward tilt degrees", "Ball centre height cm", "Pickup floor distance cm",
            "Camera forward of centre cm", "Camera left of centre cm", "Start X inches", "Start Y inches",
            "Start heading degrees CCW", "Wheel directions checked", "Pinpoint tuning checked", "Height measured"};

    @Override public void runOpMode() {
        SharedPreferences prefs = HiveRobot.preferences(hardwareMap);
        RobotCalibration c = RobotCalibration.load(prefs);
        Limelight3A camera = hardwareMap.get(Limelight3A.class, HiveConfig.LIMELIGHT_NAME);
        LimelightDetectionSource source = new LimelightDetectionSource(camera);
        BallTracker tracker = new BallTracker(source);
        int selected = 0, color = 0;
        boolean up = false, down = false, left = false, right = false, save = false, next = false, capture = false;
        String notice = "24 cm lens height is estimated from photo; tilt 0 is provisional";
        try {
            camera.setPollRateHz(HiveConfig.LIMELIGHT_POLL_RATE_HZ);
            camera.pipelineSwitch(HiveConfig.LIMELIGHT_PIPELINE);
            camera.start();
            while (!isStopRequested()) {
                if (gamepad1.dpad_up && !up) selected = (selected + NAMES.length - 1) % NAMES.length;
                if (gamepad1.dpad_down && !down) selected = (selected + 1) % NAMES.length;
                double increment = gamepad1.left_bumper ? 0.1 : 1.0;
                if (gamepad1.dpad_left && !left) change(c, selected, -increment);
                if (gamepad1.dpad_right && !right) change(c, selected, increment);
                if (gamepad1.b && !next) { color = (color + 1) % 3; tracker.reset(); }
                if (!tracker.isAllowed(color) || tracker.getAllowedClasses().size() != 1) tracker.setAllowedClasses(color);
                c.apply();
                BallTracker.Sighting target = tracker.update();
                if (gamepad1.x && !capture) {
                    if (target != null && !target.predicted && Double.isFinite(target.distIn)) {
                        c.pickupDistanceCm = target.distIn * 2.54;
                        notice = "Pickup distance captured. Press A to save.";
                    } else notice = "Capture needs a confirmed ball and valid height/tilt/ball size";
                }
                if (gamepad1.a && !save) notice = c.save(prefs) ? "Saved on this Robot Controller" : "Save failed";
                telemetry.addLine("No motor commands. D-pad up/down selects; left/right edits; LB = 0.1 step");
                telemetry.addLine("A save | B preview colour | X capture pickup distance with ball at intake");
                telemetry.addData("Selected", "%s: %s", NAMES[selected], value(c, selected));
                telemetry.addData("Lens height", "%.1f cm (%s)", c.cameraHeightCm, c.heightMeasured ? "measured" : "PHOTO ESTIMATE +/-5 cm");
                telemetry.addData("Tilt / ball centre / pickup", "%.1f deg / %.1f cm / %.1f cm", c.cameraPitchDeg, c.ballCenterCm, c.pickupDistanceCm);
                telemetry.addData("Preview class", color == 0 ? "yellow pollen" : color == 1 ? "red nectar" : "blue nectar");
                telemetry.addData("Camera", source.getStatus());
                telemetry.addData("Confirmation", "%d / %d distinct frames", tracker.getConfirmStreak(), tracker.getConfirmationFrames());
                if (target != null) telemetry.addData("Ball", "tx %.1f deg | ty %.1f deg | %.1f cm | conf %.2f%s",
                        target.txDeg, target.tyDeg, target.distIn * 2.54, target.confidence, target.predicted ? " last known" : "");
                telemetry.addData("Direct drive", c.driveProblem() == null ? "Configured for slow test" : c.driveProblem());
                telemetry.addData("Field paths", c.fieldProblem() == null ? "Configured" : c.fieldProblem());
                telemetry.addData("Note", notice);
                telemetry.update();
                up=gamepad1.dpad_up; down=gamepad1.dpad_down; left=gamepad1.dpad_left; right=gamepad1.dpad_right;
                save=gamepad1.a; next=gamepad1.b; capture=gamepad1.x;
                sleep(20);
            }
        } finally { camera.stop(); }
    }

    private static double number(RobotCalibration c, int i) {
        switch(i) {
            case 0: return c.cameraHeightCm; case 1: return c.cameraPitchDeg;
            case 2: return c.ballCenterCm; case 3: return c.pickupDistanceCm;
            case 4: return c.cameraForwardCm; case 5: return c.cameraLeftCm;
            case 6: return c.startXIn; case 7: return c.startYIn; default: return c.startHeadingDeg;
        }
    }
    private static String value(RobotCalibration c, int i) {
        if (i == 9) return Boolean.toString(c.driveVerified);
        if (i == 10) return Boolean.toString(c.pinpointVerified);
        if (i == 11) return Boolean.toString(c.heightMeasured);
        double v = number(c, i);
        return Double.isFinite(v) ? String.format(java.util.Locale.US, "%.1f", v) : "not entered";
    }
    private static void change(RobotCalibration c, int i, double delta) {
        if (i == 9) { c.driveVerified = !c.driveVerified; return; }
        if (i == 10) { c.pinpointVerified = !c.pinpointVerified; return; }
        if (i == 11) { c.heightMeasured = !c.heightMeasured; return; }
        double v = number(c,i);
        v = (Double.isFinite(v) ? v : 0) + delta;
        switch(i) {
            case 0: c.cameraHeightCm=v; break; case 1: c.cameraPitchDeg=v; break;
            case 2: c.ballCenterCm=v; break; case 3: c.pickupDistanceCm=v; break;
            case 4: c.cameraForwardCm=v; break; case 5: c.cameraLeftCm=v; break;
            case 6: c.startXIn=v; break; case 7: c.startYIn=v; break; case 8: c.startHeadingDeg=v; break;
            default: break;
        }
    }
}
