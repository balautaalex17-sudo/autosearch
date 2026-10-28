package org.firstinspires.ftc.teamcode.hive.robot;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.hive.*;

/** Relative coordinate approach. The disabled subclass retains the absolute-field collection planner. */
@Autonomous(name = "Hive Ball Search", group = "Hive")
public class HiveAuto extends LinearOpMode {
    /** Legacy flag for the disabled absolute-field planner; direct approach also reads Pinpoint. */
    protected boolean usesPinpoint() { return false; }

    protected void logDiagnostic(String message) { RobotLog.ii("HiveDiagnostics", "%s", message); }

    protected void retainStoppedTelemetry(HiveDiagnostics diagnostics) {
        OpModeManagerImpl manager=OpModeManagerImpl.getOpModeManagerOfActivity(AppUtil.getInstance().getRootActivity());
        if (manager!=null) HiveStoppedTelemetry.retain(manager,diagnostics);
    }

    private void emit(HiveDiagnostics diagnostics, boolean force) {
        if (diagnostics==null) return;
        String line=diagnostics.pollLog(force);
        if (line!=null) logDiagnostic(line);
    }

    @Override public void runOpMode() {
        Follower follower = null;
        BallChaseController direct = null;
        BallChaseFollower planned = null;
        HiveDiagnostics diagnostics = null;
        String stopReason = "Stopped before START";
        try (HiveRobot robot = new HiveRobot(hardwareMap)) {
            diagnostics = new HiveDiagnostics(robot.source,robot.tracker,robot.drive.leftfront,robot.drive.rightfront,
                    robot.drive.leftback,robot.drive.rightback,robot.intake,robot.pickupConfirmer!=null,robot.calibration.geometryEstimated);
            diagnostics.setTravelScale(robot.calibration.driveCmPerTick);
            diagnostics.setFollowVisibleTarget(!usesPinpoint());
            diagnostics.setCoordinateTracking(!usesPinpoint());
            if (!usesPinpoint()) robot.initCoordinateTracking(hardwareMap);
            robot.startCamera();
            int color = 0, goal = 1;
            boolean a = false, up = false, down = false;
            while (opModeInInit()) {
                if (gamepad1.a && !a) { color = (color + 1) % 3; robot.tracker.setAllowedClasses(color); }
                if (usesPinpoint() && gamepad1.dpad_up && !up) goal = Math.min(3, goal + 1);
                if (usesPinpoint() && gamepad1.dpad_down && !down) goal = Math.max(1, goal - 1);
                diagnostics.setGoal(goal);
                diagnostics.navigate(gamepad1.dpad_left,gamepad1.dpad_right);
                robot.tracker.update();
                String issue = usesPinpoint() ? robot.calibration.fieldProblem() : robot.coordinateProblem();
                String selected = color==0?"yellow":color==1?"red":"blue";
                diagnostics.capture(null,"INIT",issue!=null?issue:robot.source.healthy()
                        ? usesPinpoint() ? "Ready: "+selected+"; "+goal+" pickup attempts. Press START."
                                : "Ready: "+selected+" coordinate search using ESTIMATES. Keep still for INIT; press START."
                        : "Waiting for camera: "+robot.source.getStatus());
                diagnostics.render(telemetry);
                emit(diagnostics,false);
                telemetry.update();
                a=gamepad1.a; up=gamepad1.dpad_up; down=gamepad1.dpad_down;
                sleep(20);
            }
            if (!isStopRequested()) {
                String issue = usesPinpoint() ? robot.calibration.fieldProblem() : robot.coordinateProblem();
                robot.tracker.update();
                if (issue != null || !robot.source.healthy()) {
                    stopReason = "Run blocked: " + (issue != null ? issue : robot.source.getStatus());
                    diagnostics.capture(null,"BLOCKED",stopReason);
                } else {
                    diagnostics.beginRun();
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
                        direct.start();
                    }
                    try {
                        while (opModeIsActive() && !gamepad1.b) {
                            diagnostics.navigate(gamepad1.dpad_left,gamepad1.dpad_right);
                            if (planned != null) {
                                planned.update();
                                follower.update();
                                diagnostics.capturePlanner(planned);
                            } else {
                                direct.update();
                                diagnostics.capture(direct,null,null);
                            }
                            diagnostics.render(telemetry);
                            emit(diagnostics,false);
                            telemetry.update();
                            if (planned!=null?planned.isDone():direct.isDone()) break;
                            sleep(10);
                        }
                        stopReason = isStopRequested() ? "Driver Station STOP"
                                : gamepad1.b ? "Driver B"
                                : direct != null ? direct.getStopReason() : "Pinpoint hunt ended";
                    } finally {
                        diagnostics.endRun();
                        if (planned != null) planned.abort();
                        if (direct != null) direct.abort();
                    }
                }
            }
        } catch (RuntimeException error) {
            stopReason="ERROR: "+error.getClass().getSimpleName()+": "+error.getMessage();
            throw error; // SDK displays the real error; cleanup and a final log still run.
        } finally {
            if (follower != null) follower.breakFollowing();
            if (diagnostics != null) {
                diagnostics.stopped(stopReason);
                emit(diagnostics,true);
                retainStoppedTelemetry(diagnostics);
            }
        }
        if (diagnostics==null) return;
        // Hardware has stopped. The full timeline stays fixed while the driver scrolls it.
        diagnostics.render(telemetry);
        telemetry.update();
        while (opModeIsActive()) {
            diagnostics.render(telemetry);
            telemetry.update();
            sleep(100);
        }
    }
}
