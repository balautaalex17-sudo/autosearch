package org.firstinspires.ftc.teamcode.hive.robot;

import com.pedropathing.control.FilteredPIDFCoefficients;
import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.control.PredictiveBrakingCoefficients;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.constants.PinpointConstants;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class DecodeFollowerFactory {
    public static FollowerConstants followerConstants = new FollowerConstants()
            .mass(16.4)
            /*.forwardZeroPowerAcceleration(-30.71)
            .lateralZeroPowerAcceleration(-70.07)*/
            /*.useSecondaryTranslationalPIDF(true)
            .translationalPIDFCoefficients(new PIDFCoefficients(0.09,0,0.005,0.02))
            .secondaryTranslationalPIDFCoefficients(new PIDFCoefficients(0.2,0,0.02,0))*/
            .useSecondaryHeadingPIDF(true)
            .headingPIDFCoefficients(new PIDFCoefficients(1,0,0.05,0.02))
            .secondaryHeadingPIDFCoefficients(new PIDFCoefficients(3,0,0.3,0))
            /*.drivePIDFCoefficients(new FilteredPIDFCoefficients(0.008,0,0.0005,0.6,0.05))
            .secondaryDrivePIDFCoefficients(new FilteredPIDFCoefficients(0.006,0,0.0005,0.6,0))
            .useSecondaryDrivePIDF(true)*/
            .predictiveBrakingCoefficients(new PredictiveBrakingCoefficients(0.15, 0.0880108182542742, 0.0021710111139285073))
            .centripetalScaling(0);

    public static PathConstraints pathConstraints = new PathConstraints(0.9, 100, 1, 1);

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(followerConstants, hardwareMap)
                .pathConstraints(pathConstraints)
                .pinpointLocalizer(localizerConstants)
                .mecanumDrivetrain(driveConstants)
                .build();
    }


    public static MecanumConstants driveConstants = new MecanumConstants()
            .maxPower(0.3)
            .xVelocity(80.308)
            .yVelocity(59.15)
            .rightFrontMotorName("rightfront")
            .rightRearMotorName("rightrear")
            .leftRearMotorName("leftrear")
            .leftFrontMotorName("leftfront")
            .leftFrontMotorDirection(DcMotorSimple.Direction.REVERSE)
            .leftRearMotorDirection(DcMotorSimple.Direction.REVERSE)
            .rightFrontMotorDirection(DcMotorSimple.Direction.FORWARD)
            .rightRearMotorDirection(DcMotorSimple.Direction.FORWARD);

    public static PinpointConstants localizerConstants = new PinpointConstants()
            .forwardPodY(-7.36)
            .strafePodX(1.276)
            .distanceUnit(DistanceUnit.INCH)
            .hardwareMapName("pinpoint")
            .encoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD)
            .forwardEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD)
            .strafeEncoderDirection(GoBildaPinpointDriver.EncoderDirection.REVERSED);
}
