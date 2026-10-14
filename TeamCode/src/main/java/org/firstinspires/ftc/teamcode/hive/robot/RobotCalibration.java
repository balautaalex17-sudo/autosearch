package org.firstinspires.ftc.teamcode.hive.robot;

import android.content.SharedPreferences;
import org.firstinspires.ftc.teamcode.hive.HiveConfig;

/** Centimetres in the operator screen, inches inside Hive/Pedro. Estimates stay labelled. */
public final class RobotCalibration {
    public double cameraHeightCm = 24.0; // Photo estimate, 2026-10-14, approximately +/-5 cm.
    public boolean heightMeasured;
    public double cameraPitchDeg = 0.0; // Provisional level mount; check or solve from a known distance.
    public double ballCenterCm = Double.NaN;
    public double pickupDistanceCm = Double.NaN;
    public double cameraForwardCm = Double.NaN;
    public double cameraLeftCm = Double.NaN;
    public boolean driveVerified;
    public boolean pinpointVerified;
    public double startXIn = Double.NaN, startYIn = Double.NaN, startHeadingDeg = Double.NaN;
    public String beamName = "";

    public String driveProblem() {
        if (!driveVerified) return "Verify wheel directions; set driveVerified in calibration";
        if (!Double.isFinite(cameraHeightCm) || cameraHeightCm <= 0) return "Measure camera height";
        if (!Double.isFinite(cameraPitchDeg) || Math.abs(cameraPitchDeg) >= 85)
            return "Set camera tilt (-85..85 degrees; down positive)";
        if (!Double.isFinite(ballCenterCm) || ballCenterCm <= 0 || ballCenterCm >= cameraHeightCm)
            return "Measure target ball centre height below the camera";
        if (!Double.isFinite(pickupDistanceCm) || pickupDistanceCm <= 0) return "Measure camera-to-ball pickup distance";
        return null;
    }

    public String fieldProblem() {
        String problem = driveProblem();
        if (problem != null) return problem;
        if (!pinpointVerified) return "Verify DECODE Pinpoint offsets, directions and follower tuning";
        if (!Double.isFinite(cameraForwardCm) || !Double.isFinite(cameraLeftCm)) return "Measure camera offsets";
        if (!Double.isFinite(startXIn) || !Double.isFinite(startYIn)
                || startXIn < HiveConfig.FIELD_MIN || startXIn > HiveConfig.FIELD_MAX
                || startYIn < HiveConfig.FIELD_MIN || startYIn > HiveConfig.FIELD_MAX
                || !Double.isFinite(startHeadingDeg)) return "Set measured starting field pose";
        return null;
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

    public static RobotCalibration load(SharedPreferences preferences) {
        RobotCalibration c = new RobotCalibration();
        c.cameraHeightCm = read(preferences, "cameraHeightCm", 24.0);
        c.cameraPitchDeg = read(preferences, "cameraPitchDeg", 0.0);
        c.heightMeasured = preferences.getBoolean("heightMeasured", false);
        c.ballCenterCm = read(preferences, "ballCenterCm");
        c.pickupDistanceCm = read(preferences, "pickupDistanceCm");
        c.cameraForwardCm = read(preferences, "cameraForwardCm");
        c.cameraLeftCm = read(preferences, "cameraLeftCm");
        c.startXIn = read(preferences, "startXIn");
        c.startYIn = read(preferences, "startYIn");
        c.startHeadingDeg = read(preferences, "startHeadingDeg");
        c.driveVerified = preferences.getBoolean("driveVerified", false);
        c.pinpointVerified = preferences.getBoolean("pinpointVerified", false);
        c.beamName = preferences.getString("beamName", "");
        return c;
    }

    private static double read(SharedPreferences p, String key) {
        return read(p, key, Double.NaN);
    }

    private static double read(SharedPreferences p, String key, double fallback) {
        try { return Double.parseDouble(p.getString(key, Double.toString(fallback))); }
        catch (NumberFormatException malformed) { return Double.NaN; }
    }

    public boolean save(SharedPreferences preferences) {
        return preferences.edit()
                .putString("cameraHeightCm", Double.toString(cameraHeightCm))
                .putString("cameraPitchDeg", Double.toString(cameraPitchDeg))
                .putString("ballCenterCm", Double.toString(ballCenterCm))
                .putString("pickupDistanceCm", Double.toString(pickupDistanceCm))
                .putString("cameraForwardCm", Double.toString(cameraForwardCm))
                .putString("cameraLeftCm", Double.toString(cameraLeftCm))
                .putString("startXIn", Double.toString(startXIn))
                .putString("startYIn", Double.toString(startYIn))
                .putString("startHeadingDeg", Double.toString(startHeadingDeg))
                .putBoolean("driveVerified", driveVerified)
                .putBoolean("heightMeasured", heightMeasured)
                .putBoolean("pinpointVerified", pinpointVerified)
                .putString("beamName", beamName).commit();
    }
}
