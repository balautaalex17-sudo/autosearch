package org.firstinspires.ftc.teamcode.Auto;

public final class BallSearchButtonControl {
    private final LimelightBallSearchController.Settings settings;
    private LimelightBallSearchController controller;
    private double startedSeconds;

    public BallSearchButtonControl(LimelightBallSearchController.Settings settings) {
        this.settings = settings;
    }

    public LimelightBallSearchController getController() { return controller; }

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

        return controller.update(seconds - startedSeconds, frame);
    }
}
