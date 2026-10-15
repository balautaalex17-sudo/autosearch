package org.firstinspires.ftc.teamcode.hive.robot;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.HardwareMap;
/** The direct camera OpMode must never request a field-navigation follower. */
public final class DecodeFollowerFactory {
    public static Follower createFollower(HardwareMap map) {
        throw new AssertionError("Direct Hive Ball Search must not initialize Pinpoint");
    }
}
