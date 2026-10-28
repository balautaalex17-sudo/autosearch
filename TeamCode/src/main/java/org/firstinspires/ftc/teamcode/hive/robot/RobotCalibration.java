package org.firstinspires.ftc.teamcode.hive.robot;

import org.firstinspires.ftc.teamcode.hive.HiveConfig;

/** This robot's calibration. Edit here, rebuild the APK and install it on the Control Hub. */
public final class RobotCalibration {
    public static final double DEFAULT_CAMERA_HEIGHT_CM = 27.5;

    // Measurements are centimetres and degrees unless a field says otherwise.
    // Temporary Hive v2 defaults requested by the owner while measurements are unknown.
    // These three estimates are NOT physical calibration. Replace them after measuring.
    public double cameraHeightCm = DEFAULT_CAMERA_HEIGHT_CM;
    public boolean heightMeasured = true;
    public double cameraPitchDeg = 25.0; // ESTIMATE: down from horizontal.
    public double ballCenterCm = 7.62; // ESTIMATE: upstream 3 inches, floor to ball centre.
    public double pickupDistanceCm = 40.64; // ESTIMATE: upstream 16 inches, horizontal lens to ball.
    public boolean geometryEstimated = true; // Set false only after measuring all three above.
    public boolean driveVerified = true; // Match owner-confirmed working DECODE TeleOp, 2026-10-22.
    // Diagnostic scale only. Measure straight floor distance / average forward encoder ticks.
    // Unknown wheel diameter/motor gearing: never invent a centimetre conversion.
    public double driveCmPerTick = Double.NaN;

    // Owner-approved estimates for relative coordinate approach. Measure before field collection.
    public double cameraForwardCm = 0; // ESTIMATE: camera at robot centre.
    public double cameraLeftCm = 0;
    public boolean cameraOffsetsEstimated = true;
    public boolean pinpointVerified;
    public double startXIn = Double.NaN, startYIn = Double.NaN, startHeadingDeg = Double.NaN;
    public String beamName = "";

    /** Angle-only following needs the drivetrain mapping, not a distance calibration. */
    public String followProblem() {
        return driveVerified ? null : "RobotCalibration.java: verify wheel directions and set driveVerified";
    }

    public String driveProblem() {
        String problem = followProblem();
        if (problem != null) return problem;
        if (!Double.isFinite(cameraHeightCm) || cameraHeightCm <= 0) return "RobotCalibration.java: measure cameraHeightCm";
        if (!Double.isFinite(cameraPitchDeg) || Math.abs(cameraPitchDeg) >= 85)
            return "RobotCalibration.java: set measured cameraPitchDeg (-85..85, down positive)";
        if (!Double.isFinite(ballCenterCm) || ballCenterCm <= 0 || ballCenterCm >= cameraHeightCm)
            return "RobotCalibration.java: set measured ballCenterCm below lens height";
        if (!Double.isFinite(pickupDistanceCm) || pickupDistanceCm <= 0)
            return "RobotCalibration.java: set measured pickupDistanceCm";
        return null;
    }

    public String fieldProblem() {
        String problem = driveProblem();
        if (problem != null) return problem;
        if (geometryEstimated) return "Measure tilt, ball centre and pickup distance before Pinpoint navigation";
        if (!pinpointVerified) return "Verify DECODE Pinpoint offsets, directions and follower tuning";
        if (cameraOffsetsEstimated || !Double.isFinite(cameraForwardCm) || !Double.isFinite(cameraLeftCm)) return "Measure camera offsets";
        if (!Double.isFinite(startXIn) || !Double.isFinite(startYIn)
                || startXIn < HiveConfig.FIELD_MIN || startXIn > HiveConfig.FIELD_MAX
                || startYIn < HiveConfig.FIELD_MIN || startYIn > HiveConfig.FIELD_MAX
                || !Double.isFinite(startHeadingDeg)) return "Set measured starting field pose";
        return null;
    }

    /** Relative approach explicitly allows the owner's estimates; live Pinpoint readiness is checked separately. */
    public String coordinateProblem() {
        String problem = driveProblem();
        if (problem != null) return problem;
        return Double.isFinite(cameraForwardCm) && Double.isFinite(cameraLeftCm)
                ? null : "RobotCalibration.java: set camera offsets";
    }

    public void apply() {
        HiveConfig.CAM_H = cameraHeightCm / 2.54;
        HiveConfig.CAM_PITCH_DEG = cameraPitchDeg;
        HiveConfig.BALL_H = ballCenterCm / 2.54;
        HiveConfig.STOP_DIST = pickupDistanceCm / 2.54;
        HiveConfig.CAM_X_OFFSET = cameraForwardCm / 2.54;
        HiveConfig.CAM_Y_OFFSET = cameraLeftCm / 2.54;
        HiveConfig.COAST_MAX_DIST = HiveConfig.STOP_DIST + 4;
    }

}
