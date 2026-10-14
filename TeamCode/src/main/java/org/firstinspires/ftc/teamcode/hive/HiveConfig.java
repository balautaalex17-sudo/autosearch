package org.firstinspires.ftc.teamcode.hive;

public final class HiveConfig {

    public static double MAX_WHEEL_POWER = 0.30;

    public static boolean driveGeometryValid() {
        return Double.isFinite(CAM_H) && Double.isFinite(BALL_H) && CAM_H > BALL_H && BALL_H > 0
                && Double.isFinite(CAM_PITCH_DEG) && Math.abs(CAM_PITCH_DEG) < 85
                && Double.isFinite(STOP_DIST) && STOP_DIST > 0;
    }

    private HiveConfig() {
    }

    public static String LIMELIGHT_NAME = "limelight";
    public static int    LIMELIGHT_PIPELINE = 1;
    public static int    LIMELIGHT_POLL_RATE_HZ = 100;
    public static String MOTOR_LEFT_FRONT  = "leftfront";
    public static String MOTOR_RIGHT_FRONT = "rightfront";
    public static String MOTOR_LEFT_BACK   = "leftrear";
    public static String MOTOR_RIGHT_BACK  = "rightrear";
    public static String MOTOR_INTAKE      = "motor_intake";
    public static String PICKUP_BEAM_NAME  = "";

    public static double CAM_PITCH_DEG = 0.0;
    public static double CAM_H         = 24.0 / 2.54;
    public static double BALL_H        = Double.NaN;
    public static double CAM_X_OFFSET  = Double.NaN;
    public static double CAM_Y_OFFSET  = Double.NaN;
    public static double HFOV_DEG      = 54.5;
    public static double VFOV_DEG      = 42.0;
    public static double FOV_MARGIN_DEG = 4.0;

    public static int CLASS_YELLOW_NEUTRAL = 0;
    public static int CLASS_RED            = 1;
    public static int CLASS_BLUE           = 2;

    public static double MIN_CONF          = 0.85;
    public static long   MAX_STALENESS_MS  = 200;

    public static double LOCK_GATE_DEG     = 12.0;
    public static long   LOCK_LOST_MS      = 300;
    public static int    CONFIRM_FRAMES    = 3;
    public static double CONFIRM_GATE_DEG  = 12.0;

    public static double STOP_DIST          = Double.NaN;
    public static double AIM_TOL_DEG        = 5.0;
    public static double DRIVE_MIN_TX       = 15.0;
    public static double DRIVE_KP           = 0.03;
    public static double MIN_FWD            = 0.07;
    public static double MAX_FWD            = 0.15;
    public static double TURN_KP            = 0.0015;
    public static double MIN_TURN           = 0.08;
    public static double MAX_TURN           = 0.25;
    public static double SEARCH_TURN        = 0.20;
    public static double SEARCH_SWEEP_DEG   = 360.0;
    public static double TURN_RATE_RAD_PER_POWER_SEC = 3.5;
    public static double COAST_MAX_DIST     = 26.0;
    public static double COAST_POWER        = 0.12;
    public static long   COAST_MS           = 300;
    public static long   CHASE_LOST_MS      = 500;
    public static long   PICKUP_DWELL_MS    = 600;
    public static long   PICKUP_CONFIRM_MS  = 800;

    public static double INTAKE_POWER       = 1.0;
    public static long   PREDICT_TURN_MS    = 150;

    public static double MAX_PLAN_RANGE      = 40.0;
    public static double MERGE_RADIUS        = 4.0;
    public static double FOLLOWER_APPROACH_DIST = 24.0;
    public static double CLEAR_RADIUS        = 12.0;
    public static double FIELD_MIN           = 6.0;
    public static double FIELD_MAX           = 138.0;
    public static long   TRAVEL_TIMEOUT_MS   = 4000;
    public static double HUNT_BUDGET_SEC     = 20.0;

    public static long   SETTLE_MS           = 250;
    public static long   SCAN_MS             = 400;
    public static double SEARCH_STEP_DEG     = 45.0;
    public static int    SEARCH_MAX_STEPS    = 8;

    public static double TURN_TO_KP          = 0.8;
    public static double TURN_TO_MIN         = 0.05;

    public static double TURN_TO_MAX         = 0.25;
    public static double TURN_TO_TOL_DEG     = 4.0;
    public static long   TURN_TIMEOUT_MS     = 2500;

    public static double GRAB_TIMEOUT_SEC    = 6.0;
    public static int    GRAB_FAIL_LIMIT     = 2;
    public static double WRAPPER_APPROACH_DIST = 28.0;
    public static double NUDGE_DIST          = 12.0;
    public static double ALIGN_TOL_DEG       = 4.0;
    public static double ALIGN_TIMEOUT_SEC   = 2.5;
    public static double ALIGN_TURN_KP       = 0.05;
    public static double SCAN_SWEEP_DEG      = 120.0;
    public static double SCAN_TIMEOUT_SEC    = 3.0;
    public static double BACK_POWER          = 0.15;
    public static double MAX_FWD_IN_PER_SEC  = 18.0;
    public static double SCORE_OFF_AXIS_PENALTY = 0.25;
    public static double SCORE_CONF_BONUS    = 0.20;
    public static double OFF_AXIS_SCALE_DEG  = 45.0;
    public static double GO_TO_TIMEOUT_SEC   = 8.0;
    public static double GO_TO_POWER         = 0.25;
    public static long   LOOP_MS             = 10;
}
