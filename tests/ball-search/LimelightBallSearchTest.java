import com.qualcomm.hardware.limelightvision.LLResult;
import org.json.JSONObject;
import org.firstinspires.ftc.teamcode.Auto.LimelightBallFrame;
import org.firstinspires.ftc.teamcode.Auto.LimelightBallFrame.Frame;
import org.firstinspires.ftc.teamcode.Auto.LimelightBallSearchController;
import org.firstinspires.ftc.teamcode.Auto.LimelightBallSearchController.Command;
import org.firstinspires.ftc.teamcode.Auto.LimelightBallSearchController.Settings;
import org.firstinspires.ftc.teamcode.Auto.LimelightBallSearchController.State;

/** Real FTC12 LLResult parsing with disposable JSON and deterministic control time. No robot access. */
public final class LimelightBallSearchTest {
    private static int checks;
    private static class Result extends LLResult {
        long stale;
        Result(String json) throws Exception { super(new JSONObject(json)); }
        @Override public long getStaleness() { return stale; }
    }
    public static void main(String[] args) throws Exception {
        testFrames();
        testStopPriority();
        testControl();
        testGeneratedSequences();
        System.out.println("PASS: " + checks + " FTC12 Limelight parsing, calibration and control checks.");
    }
    private static Result result(double timestamp, boolean valid, double tx, double area, int pipeline, int candidates) throws Exception {
        JSONObject data = new JSONObject();
        data.put("ts", timestamp); data.put("v", valid ? 1 : 0);
        data.put("tx", tx); data.put("ty", -3.5); data.put("ta", area);
        data.put("pID", pipeline); data.put("cl", 5); data.put("tl", 10);
        org.json.JSONArray colors = new org.json.JSONArray();
        for (int i=0; i<candidates; i++) colors.put(new JSONObject());
        data.put("Retro", colors); // FTC12 parses ColorResult from the Limelight Retro array.
        return new Result(data.toString());
    }
    private static void testFrames() throws Exception {
        LimelightBallFrame frames = new LimelightBallFrame();
        Frame first = frames.read(result(1, true, 12, 0.4, 0, 1), true, 0, 200);
        check(!first.healthy, "first image waits for advancement");
        Result image = result(2, true, 12, 0.4, 0, 1);
        Frame accepted = frames.read(image, true, 30, 200);
        check(accepted.healthy && accepted.targetPresent, "second fresh image accepted");
        near(accepted.txDegrees, 12, "degrees retained");
        near(accepted.tyDegrees, -3.5, "vertical degrees retained");
        near(accepted.areaPercent, 0.4, "percentage retained without pixel conversion");
        check(frames.read(image, true, 100, 200).healthy, "fresh repeated image accepted temporarily");
        check(!frames.read(image, true, 231, 200).healthy, "repeated timestamp expires even with refreshed receipt");
        Result oldReceipt = result(3, true, 0, 1, 0, 1); oldReceipt.stale = 300;
        check(!frames.read(oldReceipt, true, 250, 200).healthy, "old receipt rejected");
        Frame noTarget = frames.read(result(4, false, 0, 0, 0, 0), true, 280, 200);
        check(noTarget.healthy && !noTarget.targetPresent, "fresh empty scene allows bounded search");
        check(!frames.read(result(5, true, 0, 1, 1, 1), true, 310, 200).healthy, "wrong pipeline rejected");
        check(!frames.read(result(6, true, 0, 1, 0, 2), true, 340, 200).healthy, "multiple candidates rejected");
        check(!frames.read(result(7, true, 0, 0, 0, 1), true, 370, 200).healthy, "zero valid area rejected");
        check(!frames.read(result(8, true, 0, 101, 0, 1), true, 400, 200).healthy, "percentage above 100 rejected");
        check(!frames.read(result(9, true, 181, 1, 0, 1), true, 430, 200).healthy, "malformed angle rejected");
        check(!frames.read(null, true, 460, 200).healthy, "null result rejected");
        check(!frames.read(image, false, 460, 200).healthy, "disconnect rejected");
        check(!frames.read(image, true, 460, 501).healthy, "invalid maximum age rejected");
        check(!frames.read(result(1, true, 0, 1, 0, 1), true, 490, 200).healthy, "camera restart requires new image");
        check(frames.read(result(2, true, 0, 1, 0, 1), true, 520, 200).healthy, "camera restart recovers");
        check(!frames.read(result(3, true, 0, 1, 0, 1), true, 500, 200).healthy, "backwards local clock rejected");
    }
    private static Frame target(double tx, double area) { return new Frame(true, true, tx, 0, area, "fixture"); }
    private static void testStopPriority() {
        for (double angle : new double[]{-30, -6, 0, 6, 30}) {
            LimelightBallSearchController c = new LimelightBallSearchController(measured());
            zero(c.update(0, target(angle, 2.5)), "threshold overrides initial alignment at " + angle);
            check(c.getState() == State.ARRIVED, "initial threshold latches arrival");
            c = new LimelightBallSearchController(measured());
            c.update(0, target(0, .5)); c.update(.16, target(0, .5));
            zero(c.update(.2, target(angle, 2.5)), "threshold overrides approach realignment at " + angle);
            check(c.getState() == State.ARRIVED, "approach threshold latches arrival");
        }
    }
    private static Frame empty() { return new Frame(true, false, 0, 0, 0, "fixture"); }
    private static Settings measured() { Settings s = new Settings(); s.stopAreaPercent = 2.5; return s; }
    private static void testControl() {
        zero(new LimelightBallSearchController(new Settings()).update(0, target(0, 0.5)), "unmeasured cannot move");
        for (double bad : new double[]{Double.NaN, Double.POSITIVE_INFINITY, -1, 0, 101}) {
            Settings s = measured(); s.stopAreaPercent = bad;
            zero(new LimelightBallSearchController(s).update(0, target(0, 0.5)), "invalid measured threshold");
        }
        check(Double.isNaN(LimelightBallSearchController.measureStopArea(target(3, 1), 2)), "uncentered measurement rejected");
        check(Double.isNaN(LimelightBallSearchController.measureStopArea(empty(), 2)), "missing target measurement rejected");
        check(Double.isNaN(LimelightBallSearchController.measureStopArea(new Frame(false,true,0,0,1,"bad"),2)), "stale measurement rejected");
        near(LimelightBallSearchController.measureStopArea(target(2, 1.2), 2), 1.2, "centered measurement in percentage");
        LimelightBallSearchController c = new LimelightBallSearchController(measured());
        Command scan = c.update(0, empty());
        check(scan.forward == 0 && scan.turn == 0.15, "search rotates in place");
        zero(c.update(12, empty()), "search timeout");
        check(c.getState() == State.STOPPED, "search timeout latched");
        c = new LimelightBallSearchController(measured());
        Command right = c.update(0, target(20, .4));
        check(right.forward == 0 && right.turn > 0, "right target rotates before driving");
        near(right.turn, .03, "source kP used directly in degrees");
        Command left = c.update(.01, target(-20, .4));
        check(left.forward == 0 && left.turn < 0, "left target turns left");
        zero(c.update(.1, target(0, .4)), "alignment begins");
        zero(c.update(.2, target(0, .4)), "alignment confirmation");
        Command far = c.update(.26, target(0, .4));
        check(far.forward > 0 && far.forward <= .2, "approach starts after alignment");
        Command close = c.update(.3, target(0, 2));
        check(close.forward > 0 && close.forward < far.forward, "approach slows near measured size");
        Command drift = c.update(.4, target(6, 2));
        check(drift.forward == 0, "large error realigns without forward motion");
        zero(c.update(.5, target(0, 2.5)), "threshold stops before realignment hold");
        zero(c.update(.66, target(0, 2.5)), "measured threshold stops all commands");
        check(c.getState() == State.ARRIVED, "arrival latched");
        zero(c.update(.7, target(0, .4)), "arrival remains stopped while held");
        c = new LimelightBallSearchController(measured());
        c.update(0, target(0, .5)); c.update(.16, target(0, .5));
        zero(c.update(.2, empty()), "selected target loss stops immediately");
        zero(c.update(.3, target(0, .5)), "new target cannot replace lost one without fresh attempt");
        c = new LimelightBallSearchController(measured());
        c.update(0, target(0, .5));
        zero(c.update(.1, new Frame(false,false,0,0,0,"multiple",true)), "ambiguous scene stops immediately");
        zero(c.update(.2, target(0,.5)), "ambiguous scene cannot replace target until release");
        c = new LimelightBallSearchController(measured());
        c.update(0,target(0,.5)); c.update(.16,target(0,.5));
        Frame fault = new Frame(false,false,0,0,0,"frozen");
        zero(c.update(.2,fault), "stale camera stops immediately");
        zero(c.update(1.21,fault), "persistent fault stops attempt");
        check(c.getState() == State.STOPPED, "persistent fault latched");
        c = new LimelightBallSearchController(measured());
        c.update(0,target(0,.5)); c.update(.16,target(0,.5));
        zero(c.update(.2,fault), "transient fault stops");
        zero(c.update(.3,target(0,.5)), "recovery must realign");
        check(c.update(.46,target(0,.5)).forward > 0, "fresh recovery after confirmation");
        zero(c.update(28,target(0,.5)), "attempt timeout even with valid target");
        c = new LimelightBallSearchController(measured());
        c.update(1,empty()); zero(c.update(.9,empty()), "backwards time stops");
        zero(new LimelightBallSearchController(measured()).update(Double.NaN,empty()), "invalid time stops");
        zero(new LimelightBallSearchController(measured()).update(0,target(Double.NaN,1)), "invalid angle stops");
        Settings badSettings = measured(); badSettings.maxForwardPower = Double.NaN;
        zero(new LimelightBallSearchController(badSettings).update(0,target(0,1)), "invalid power stops");
        // Synthetic closed loop: fixture gains are not physical measurements.
        c = new LimelightBallSearchController(measured());
        double area = .4; int steps = 0;
        for (;steps<2800 && c.getState()!=State.ARRIVED;steps++) {
            Command cmd=c.update(steps*.01,target(0,area));
            check(cmd.forward>=0 && cmd.forward<=.2 && Math.abs(cmd.turn)<=.4,"bounded synthetic output");
            area += cmd.forward * .01 * 5;
        }
        check(c.getState()==State.ARRIVED && area>=2.5, "synthetic approach reaches measured threshold");
        zero(c.update(steps*.01,target(0,area)), "synthetic arrival stopped");
    }
    private static void zero(Command command, String label) { check(command.forward==0 && command.turn==0,label); }
    private static void testGeneratedSequences() {
        for (int angle = -180; angle <= 180; angle++) {
            if (Math.abs(angle) <= 2) continue;
            Command command = new LimelightBallSearchController(measured()).update(0, target(angle,.5));
            near(command.turn, Math.max(-.4,Math.min(.4,angle*.0015)), "source steering formula over angle sweep");
            check(command.forward == 0, "alignment never advances");
        }
        java.util.Random random = new java.util.Random(12009);
        for (int scenario = 0; scenario < 100; scenario++) {
            LimelightBallSearchController c = new LimelightBallSearchController(measured());
            double time = 0;
            for (int step = 0; step < 400; step++) {
                time += .01 + random.nextDouble() * .1;
                int kind = random.nextInt(20);
                Frame frame = kind == 0 ? null : kind == 1 ? empty()
                        : new Frame(kind != 2, true, random.nextDouble()*16-8, 0,
                            random.nextDouble()*3+.01, "generated", kind == 3);
                State before = c.getState();
                Command command = c.update(time, frame);
                boolean stopped = command.forward == 0 && command.turn == 0;
                if (!Double.isFinite(command.forward) || !Double.isFinite(command.turn)
                        || command.forward < 0 || command.forward > .2 || Math.abs(command.turn) > .4)
                    throw new AssertionError("unbounded generated command");
                if ((before == State.ARRIVED || before == State.STOPPED || frame == null
                        || !frame.healthy || frame.ambiguous) && !stopped)
                    throw new AssertionError("fault or terminal state moved");
                if (frame != null && frame.healthy && frame.targetPresent && frame.areaPercent >= 2.5 && !stopped)
                    throw new AssertionError("measured stop threshold did not stop");
                if (frame != null && frame.targetPresent && Math.abs(frame.txDegrees)>5 && command.forward!=0)
                    throw new AssertionError("large alignment error advanced");
            }
        }
        System.out.println("PASS: 100 deterministic fault sequences / 40000 controller updates.");
    }
    private static void near(double a,double b,String label) { check(Math.abs(a-b)<1e-9,label); }
    private static void check(boolean valid,String label) { if(!valid)throw new AssertionError(label);checks++; }
}
