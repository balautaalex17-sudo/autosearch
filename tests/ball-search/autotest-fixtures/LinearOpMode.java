package com.qualcomm.robotcore.eventloop.opmode;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
/** Test-only lifecycle. Never included in the Android app. */
public abstract class LinearOpMode {
    public static HardwareMap testMap;
    public static Telemetry testTelemetry;
    public static int index, iterations;
    public static boolean started;
    public HardwareMap hardwareMap = testMap;
    public Telemetry telemetry = testTelemetry;
    public void waitForStart() { started = true; }
    public boolean opModeIsActive() { return ++index < iterations; }
    public abstract void runOpMode();
}
