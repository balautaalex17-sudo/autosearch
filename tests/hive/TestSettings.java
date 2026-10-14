package org.firstinspires.ftc.teamcode.hive.tests;
import org.firstinspires.ftc.teamcode.hive.HiveConfig;

/** Upstream regression fixtures use their ORIGINAL synthetic geometry and tuning.
 * IntegrationSafetyTest separately exercises the actual new defaults. */
public final class TestSettings {
    public static void upstreamDefaults() {
        HiveConfig.CAM_H=9.2; HiveConfig.BALL_H=3; HiveConfig.CAM_PITCH_DEG=25;
        HiveConfig.CAM_X_OFFSET=0; HiveConfig.CAM_Y_OFFSET=0; HiveConfig.STOP_DIST=16;
        HiveConfig.CONFIRM_FRAMES=0; HiveConfig.MIN_CONF=.44;
        HiveConfig.MAX_FWD=.7; HiveConfig.MIN_FWD=.15; HiveConfig.TURN_KP=.025;
        HiveConfig.MAX_TURN=.6; HiveConfig.SEARCH_TURN=.3; HiveConfig.MAX_WHEEL_POWER=1;
        HiveConfig.COAST_POWER=.25; HiveConfig.COAST_MS=450;
        HiveConfig.BACK_POWER=.35; HiveConfig.TURN_TO_MAX=.5;
    }
}
