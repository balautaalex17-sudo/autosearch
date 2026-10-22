package org.firstinspires.ftc.teamcode.hive.robot;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

@Disabled
@Autonomous(name = "Hive Pinpoint Collect", group = "Hive")
public final class HivePinpointAuto extends HiveAuto {
    @Override protected boolean usesPinpoint() { return true; }
}
