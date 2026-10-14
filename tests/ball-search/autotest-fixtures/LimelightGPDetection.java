package org.firstinspires.ftc.teamcode.Hardware;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

public class LimelightGPDetection {
    public static boolean[] valid;
    public static double[] tx;
    public static boolean stopped;
    public LimelightGPDetection(HardwareMap map) { stopped = false; }
    public boolean hasTarget() { return valid[LinearOpMode.index]; }
    public double getTx() { return tx[LinearOpMode.index]; }
    public void stop() { stopped = true; }
}
