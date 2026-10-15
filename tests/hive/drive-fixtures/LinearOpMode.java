package com.qualcomm.robotcore.eventloop.opmode;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import java.util.function.Consumer;

/** Disposable lifecycle for Hive Ball Search. Never included in the APK. */
public abstract class LinearOpMode {
    public HardwareMap hardwareMap;
    public Telemetry telemetry;
    public Gamepad gamepad1 = new Gamepad();
    public static boolean started, stopBeforeStart;
    public static int index, iterations, initLoops;
    public static double seconds;
    public static Consumer<LinearOpMode> nextFrame;
    public boolean opModeInInit() {
        if (initLoops-- > 0) return true;
        started = !stopBeforeStart;
        return false;
    }
    public boolean isStopRequested() { return stopBeforeStart || (started && index >= iterations); }
    public void resetRuntime() { seconds = 0; }
    public double getRuntime() { return seconds; }
    public boolean opModeIsActive() {
        if (!started || ++index >= iterations) return false;
        nextFrame.accept(this);
        return true;
    }
    public void sleep(long millis) {
        // Exercise the real pickup timers, but do not wait on the final result screen.
        if (millis < 100) {
            try { Thread.sleep(millis); } catch (InterruptedException e) { throw new RuntimeException(e); }
        }
    }
    public abstract void runOpMode();
}
