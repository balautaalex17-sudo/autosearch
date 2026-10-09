package org.firstinspires.ftc.teamcode.Auto;

/** Hold LB for one automatic attempt; release it to discard the attempt and drive manually. */
public final class BallSearchButtonControl {
    private final LimelightBallSearchController.Settings settings;
    private LimelightBallSearchController controller;
    private double startedSeconds;

    public BallSearchButtonControl(LimelightBallSearchController.Settings settings) {
        this.settings = settings;
    }

    public LimelightBallSearchController getController() { return controller; }

    /** A null result selects manual joystick control in the OpMode. */
    public LimelightBallSearchController.Command update(double seconds, boolean held,
            LimelightBallFrame.Frame frame) {
        if (!held) {
            controller = null;
            return null;
        }
        if (controller == null) {
            controller = new LimelightBallSearchController(settings);
            startedSeconds = seconds;
        }
        // The 28-second limit belongs to this button press, not time spent driving manually.
        return controller.update(seconds - startedSeconds, frame);
    }
}
