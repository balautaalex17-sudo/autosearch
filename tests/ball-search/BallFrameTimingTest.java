import org.firstinspires.ftc.teamcode.Auto.BallFrameTiming;
import org.firstinspires.ftc.teamcode.Auto.LimelightBallSearchController;
import org.firstinspires.ftc.teamcode.Auto.LimelightBallFrame;

public final class BallFrameTimingTest {
    private static int checks;

    public static void main(String[] args) {
        BallFrameTiming timing = new BallFrameTiming();
        check(!timing.isFresh(0, 10000, 0, 20, 30, 200), "first frame cannot prove camera is running");
        check(timing.isFresh(33, 10033, 0, 20, 30, 200), "advancing camera is healthy");
        check(timing.isFresh(100, 10033, 0, 20, 30, 200), "duplicate poll within frame budget allowed");
        check(Math.abs(timing.getAgeMillis() - 117) < 0.001, "repeated HTTP polls do not reset image age");
        check(!timing.isFresh(184, 10033, 0, 20, 30, 200), "frozen frame expires despite fresh HTTP response");
        check(timing.isFresh(200, 10200, 0, 20, 30, 200), "new image restores freshness");
        check(!timing.isFresh(210, 10210, 0, 20, 190, 200), "processing delay included in age");
        check(!timing.isFresh(220, 10220, 180, 20, 30, 200), "stale network result rejected");
        check(!timing.isFresh(230, 0, 0, 0, 0, 200), "SDK synthetic empty startup result rejected");
        check(!timing.isFresh(240, Double.NaN, 0, 0, 0, 200), "invalid image timestamp rejected");
        check(!timing.isFresh(250, 10250, 0, -1, 0, 200), "negative latency rejected");
        check(!timing.isFresh(260, 10260, 0, 0, Double.NaN, 200), "invalid latency rejected");
        check(!timing.isFresh(270, 5, 0, 20, 30, 200), "camera restart requires advancing frames again");
        check(timing.isFresh(303, 38, 0, 20, 30, 200), "camera restart can recover");
        check(!timing.isFresh(302, 40, 0, 20, 30, 200), "backward robot clock rejected");
        check(!timing.isFresh(304, 41, 0, 20, 30, 200), "clock reset requires a new baseline");

        timing = new BallFrameTiming();
        timing.isFresh(0, 1000, 0, 20, 30, 200);
        check(timing.isFresh(40, 1040, 150, 20, 30, 200), "new image at exact age limit allowed");
        check(!timing.isFresh(50, 1040, 0, 20, 30, 200), "repeat poll preserves earlier receipt delay");
        check(Math.abs(timing.getAgeMillis() - 210) < 0.001, "known image age cannot become younger");

        timing = new BallFrameTiming();
        LimelightBallSearchController.Settings settings = new LimelightBallSearchController.Settings();
        settings.stopAreaPercent = 2; // Measured-area fixture in percent, not pixels.
        LimelightBallSearchController controller = new LimelightBallSearchController(settings);
        boolean drove = false, sawExpired = false;
        for (int ms = 0; ms <= 1600; ms += 10) {
            // Camera freezes at 300 ms, but the HTTP server keeps serving that same result.
            double imageTime = 10000 + Math.min(ms / 40 * 40, 280);
            boolean healthy = timing.isFresh(ms, imageTime, 0, 20, 30, 200);
            LimelightBallSearchController.Command command = controller.update(ms / 1000.0,
                    new LimelightBallFrame.Frame(healthy, true, 0, 0, 1, "timing fixture"));
            drove |= command.forward > 0;
            if (ms >= 440) {
                sawExpired = true;
                check(command.forward == 0 && command.turn == 0, "frozen-image command must remain zero");
            }
        }
        check(drove && sawExpired, "integration actually approached before image froze");
        check(controller.getState() == LimelightBallSearchController.State.STOPPED, "persistent frozen image latches stop");
        System.out.println("PASS: " + checks + " camera timing and frozen-image integration checks.");
    }

    private static void check(boolean ok, String message) {
        if (!ok) throw new AssertionError(message);
        checks++;
    }
}
