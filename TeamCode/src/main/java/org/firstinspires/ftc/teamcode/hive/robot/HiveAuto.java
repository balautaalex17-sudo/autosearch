package org.firstinspires.ftc.teamcode.hive.robot;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.teamcode.hive.*;

/** Direct camera chase. The subclass enables the optional DECODE Pinpoint planner. */
@Autonomous(name = "Hive Ball Search", group = "Hive")
public class HiveAuto extends LinearOpMode {
    protected boolean usesPinpoint() { return false; }

    @Override public void runOpMode() {
        Follower follower = null;
        BallChaseController direct = null;
        BallChaseFollower planned = null;
        String stopReason;
        String cameraAtStop;
        try (HiveRobot robot = new HiveRobot(hardwareMap)) {
            robot.startCamera();
            int color = 0, goal = 1;
            boolean a = false, up = false, down = false;
            while (opModeInInit()) {
                if (gamepad1.a && !a) { color = (color + 1) % 3; robot.tracker.setAllowedClasses(color); }
                if (gamepad1.dpad_up && !up) goal = Math.min(3, goal + 1);
                if (gamepad1.dpad_down && !down) goal = Math.max(1, goal - 1);
                robot.tracker.update();
                String issue = usesPinpoint() ? robot.calibration.fieldProblem() : robot.calibration.driveProblem();
                telemetry.addLine("A: colour | D-pad: pickup attempts 1..3 | B during run: stop");
                telemetry.addData("Target", "%s | completed attempts %d", color == 0 ? "yellow" : color == 1 ? "red" : "blue", goal);
                telemetry.addData("Setup", issue != null ? issue : robot.source.healthy()
                        ? "Ready to search and collect" : "Waiting for camera");
                telemetry.addData("Geometry", robot.calibration.geometryEstimated
                        ? "TEMPORARY ESTIMATES: pickup distance needs robot tuning" : "Measured");
                telemetry.addData("Lens height", "%.1f cm (%s)", robot.calibration.cameraHeightCm,
                        robot.calibration.heightMeasured ? "measured" : "estimated from photo");
                telemetry.addData("Tilt / ball centre / pickup", "%.1f deg / %.1f cm / %.1f cm",
                        robot.calibration.cameraPitchDeg, robot.calibration.ballCenterCm, robot.calibration.pickupDistanceCm);
                telemetry.addData("Camera", robot.source.getStatus());
                telemetry.addData("Intake confirmation", robot.pickupConfirmer == null ? "No sensor; counts are attempts" : "Configured sensor");
                telemetry.update();
                a=gamepad1.a; up=gamepad1.dpad_up; down=gamepad1.dpad_down;
                sleep(20);
            }
            if (isStopRequested()) return;
            String issue = usesPinpoint() ? robot.calibration.fieldProblem() : robot.calibration.driveProblem();
            robot.tracker.update();
            if (issue != null || !robot.source.healthy()) {
                telemetry.clearAll();
                stopReason = "Run blocked: " + (issue != null ? issue : robot.source.getStatus());
            } else {
                if (usesPinpoint()) {
                    follower = DecodeFollowerFactory.createFollower(hardwareMap);
                    follower.setStartingPose(new Pose(robot.calibration.startXIn, robot.calibration.startYIn,
                            Math.toRadians(robot.calibration.startHeadingDeg)));
                    planned = new BallChaseFollower(follower, robot.tracker, robot.intake);
                    planned.setPickupConfirmer(robot.pickupConfirmer);
                    planned.setAllowedClasses(color);
                    planned.setMaxPickups(goal);
                    planned.setTimeBudgetSec(HiveConfig.HUNT_BUDGET_SEC);
                    planned.start();
                } else {
                    direct = robot.controller();
                    direct.setMaxPickups(goal);
                    direct.start();
                }
                try {
                    while (opModeIsActive() && !gamepad1.b) {
                        if (planned != null) {
                            planned.update();
                            follower.update();
                            planned.addTelemetry(telemetry);
                            if (planned.isDone()) break;
                        } else {
                            direct.update();
                            direct.addTelemetry(telemetry);
                            if (direct.isDone()) break;
                        }
                        telemetry.addData("Camera", robot.source.getStatus());
                        telemetry.addData("Geometry", robot.calibration.geometryEstimated ? "Temporary estimates" : "Measured");
                        telemetry.update();
                        sleep(10);
                    }
                    stopReason = isStopRequested() ? "Driver Station STOP"
                            : gamepad1.b ? "Driver B"
                            : direct != null ? direct.getStopReason()
                            : "Pinpoint hunt ended";
                    telemetry.clearAll();
                    if (planned != null) planned.addTelemetry(telemetry); else direct.addTelemetry(telemetry);
                } finally {
                    if (planned != null) planned.abort();
                    if (direct != null) direct.abort();
                }
            }
            cameraAtStop = robot.source.getStatus();
        } finally {
            if (follower != null) follower.breakFollowing();
        }
        // Hardware is closed before holding this screen. No automatic restart.
        telemetry.setAutoClear(false);
        telemetry.addData("Stopped", stopReason);
        telemetry.addData("Camera at stop", cameraAtStop);
        telemetry.addLine("Motors stopped. Read the reason, then press Driver Station STOP.");
        telemetry.update();
        while (opModeIsActive()) {
            telemetry.update();
            sleep(100);
        }
    }
}
