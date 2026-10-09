package org.firstinspires.ftc.teamcode.Auto;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Hardware.DrivetrainHardware;
import org.firstinspires.ftc.teamcode.Hardware.LimelightGPDetection;

@Autonomous
public class Auto_BALL_SEARCH extends LinearOpMode {
    @Override
    public void runOpMode() {

        DrivetrainHardware drivetrain = new DrivetrainHardware(hardwareMap);
        LimelightGPDetection gamePieceDetection = new LimelightGPDetection(hardwareMap);

        waitForStart();

        while (opModeIsActive()) {

            // yellow_pollen.py confirms the ball; Limelight measures its angle.
            // Use the same camera reading for the decision, steering and telemetry.
            LLResult result = gamePieceDetection.getResult();
            if (LimelightGPDetection.hasTarget(result)) {

                double tx = result.getTx();
                double kP = 0.0015;
                double turn = tx * kP;
                double forward = 0.25;
                turn = Math.max(-0.4, Math.min(0.4, turn));

                double leftFrontPower = forward + turn;
                double rightFrontPower = forward - turn;
                double leftBackPower = forward + turn;
                double rightBackPower = forward - turn;

                drivetrain.leftfront.setPower(leftFrontPower);
                drivetrain.rightfront.setPower(rightFrontPower);
                drivetrain.leftback.setPower(leftBackPower);
                drivetrain.rightback.setPower(rightBackPower);

                telemetry.addData("Target", "FOUND");
                telemetry.addData("TX", tx);

            } else {

                // Tank-style rotation in place, with three times the previous 0.15 power.
                double searchTurn = 0.45;
                drivetrain.leftfront.setPower(searchTurn);
                drivetrain.rightfront.setPower(-searchTurn);
                drivetrain.leftback.setPower(searchTurn);
                drivetrain.rightback.setPower(-searchTurn);

                telemetry.addData("Target", "SEARCHING RIGHT");
            }

            telemetry.addData("Limelight valid", result != null && result.isValid());
            telemetry.addData("Detector", "yellow_pollen.py v2");
            telemetry.addData("Pollen evidence", result != null && org.firstinspires.ftc.teamcode.Hardware.PollenTargetFilter.accepts(result.getPythonOutput()));
            telemetry.addData("Result age (ms)", result == null ? -1 : result.getStaleness());
            telemetry.addData("Pipeline", result == null ? -1 : result.getPipelineIndex());
            telemetry.addData("Pipeline type", result == null ? "NO DATA" : result.getPipelineType());
            telemetry.addData("TA (%)", result == null ? 0 : result.getTa());
            telemetry.addData("Left power", drivetrain.leftfront.getPower());
            telemetry.addData("Right power", drivetrain.rightfront.getPower());
            telemetry.addData("Drive setup", "RIGHT MOTORS REVERSED");
            telemetry.addData("Left direction", drivetrain.leftfront.getDirection());
            telemetry.addData("Right direction", drivetrain.rightfront.getDirection());
            telemetry.addData("Left rear power", drivetrain.leftback.getPower());
            telemetry.addData("Right rear power", drivetrain.rightback.getPower());
            telemetry.update();
        }

        drivetrain.leftfront.setPower(0);
        drivetrain.rightfront.setPower(0);
        drivetrain.leftback.setPower(0);
        drivetrain.rightback.setPower(0);

        gamePieceDetection.stop();
    }
}

