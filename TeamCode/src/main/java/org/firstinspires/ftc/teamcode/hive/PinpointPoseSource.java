package org.firstinspires.ftc.teamcode.hive;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/** Reads Pinpoint only; all motor commands remain in BallChaseController. */
public final class PinpointPoseSource implements RobotPoseSource {
    // Copied from the working DECODE pedroPathing/Constants; matches the retained Pedro factory.
    public static final double FORWARD_POD_Y_IN=-7.36, STRAFE_POD_X_IN=1.276;
    public static final String NAME="pinpoint";
    private GoBildaPinpointDriver device;
    private String setupProblem;

    public PinpointPoseSource(HardwareMap map) {
        try {
            device=map.get(GoBildaPinpointDriver.class,NAME);
            device.setOffsets(FORWARD_POD_Y_IN,STRAFE_POD_X_IN,DistanceUnit.INCH);
            device.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            device.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                    GoBildaPinpointDriver.EncoderDirection.REVERSED);
            // INIT only, while the drivetrain is stopped. No absolute field starting pose is needed.
            device.resetPosAndIMU();
        } catch (RuntimeException e) { setupProblem="Pinpoint setup: "+e.getMessage(); }
    }

    @Override public Sample read() {
        long before=System.nanoTime();
        if (setupProblem!=null) return new Sample(0,0,0,before,setupProblem);
        try {
            device.update();
            GoBildaPinpointDriver.DeviceStatus status=device.getDeviceStatus();
            if (status!=GoBildaPinpointDriver.DeviceStatus.READY)
                return new Sample(0,0,0,before,"Pinpoint "+status);
            Pose2D pose=device.getPosition();
            return new Sample(pose.getX(DistanceUnit.INCH),pose.getY(DistanceUnit.INCH),
                    pose.getHeading(AngleUnit.RADIANS),before,null);
        } catch (RuntimeException e) {
            return new Sample(0,0,0,before,"Pinpoint read: "+e.getMessage());
        }
    }
}
