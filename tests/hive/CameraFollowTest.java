package org.firstinspires.ftc.teamcode.hive.tests;

import com.qualcomm.hardware.limelightvision.LLResult;
import java.lang.reflect.Proxy;
import java.util.LinkedHashMap;
import java.util.Map;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hive.*;
import org.firstinspires.ftc.teamcode.hive.robot.RobotCalibration;
import org.json.JSONArray;
import org.json.JSONObject;

/** Downloads drive law on real Hive parsing/tracking, with disposable motors only. */
public final class CameraFollowTest {
    static int checks;
    static void check(boolean ok, String message) { checks++; if (!ok) throw new AssertionError(message); }
    static void near(double value, double expected, String message) {
        check(Math.abs(value - expected) < 1e-9, message + ": " + value);
    }
    static final class Result extends LLResult {
        long age;
        Result(JSONObject json) { super(json); }
        @Override public long getStaleness() { return age; }
    }
    static JSONObject ball(int colour, double tx, double ty, double confidence) {
        return new JSONObject().put("classID", colour)
                .put("class", new String[]{"yellow_pollen", "red_nectar", "blue_nectar"}[colour])
                .put("tx", tx).put("ty", ty).put("conf", confidence).put("ta", 2);
    }
    static final class Rig {
        Result raw;
        int frame, reads;
        long now = 1_000_000_000L;
        final LimelightDetectionSource source = new LimelightDetectionSource(() -> { reads++; return raw; });
        final BallTracker tracker = new BallTracker(source);
        final MockMotor lf = new MockMotor(), rf = new MockMotor(), lb = new MockMotor(), rb = new MockMotor(), intake = new MockMotor();
        final BallChaseController control = new BallChaseController(tracker, lf, rf, lb, rb, intake, () -> now);
        final HiveDiagnostics diagnostics = new HiveDiagnostics(source, tracker, lf, rf, lb, rb, intake, false, true, () -> now);
        Rig() {
            tracker.setAllowedClasses(0);
            control.setFollowVisibleTarget(true);
            control.start();
            diagnostics.beginRun();
        }
        void frame(JSONObject... balls) {
            raw = new Result(new JSONObject().put("pID", 1).put("pTYPE", "pipe_neuralDetector")
                    .put("ts", ++frame).put("v", balls.length == 0 ? 0 : 1).put("Detector", new JSONArray(balls)));
            update();
        }
        void update() { control.update(); diagnostics.capture(control, null, null); }
        void acquire(JSONObject... balls) {
            frame(balls); wheels(0, 0, "First candidate holds all outputs");
            check(tracker.getConfirmStreak() == 1 && !tracker.hasConfirmedTarget(), "First distinct frame is a candidate");
            for (int i = 0; i < 5; i++) update();
            wheels(0, 0, "Repeated frame cannot authorize following");
            check(tracker.getConfirmStreak() == 1, "Repeated reads do not advance confirmation");
            now += 80_000_000L;
            frame(balls); wheels(0, 0, "Second distinct frame still holds");
            now += 80_000_000L;
            frame(balls);
            check(tracker.hasConfirmedTarget() && tracker.getConfirmStreak() == 3, "Third distinct frame confirms the ball");
        }
        void wheels(double left, double right, String why) {
            near(lf.power, left, why + " LF"); near(lb.power, left, why + " LB");
            near(rf.power, right, why + " RF"); near(rb.power, right, why + " RB");
            near(intake.power, 0, why + " intake stays off");
        }
        Map<String, String> display() {
            Map<String, String> rows = new LinkedHashMap<>();
            Telemetry telemetry = (Telemetry) Proxy.newProxyInstance(Telemetry.class.getClassLoader(), new Class<?>[]{Telemetry.class}, (p, m, a) -> {
                if (m.getName().equals("clearAll")) { rows.clear(); return null; }
                if (m.getName().equals("addData")) { rows.put((String) a[0], String.valueOf(a[1])); return null; }
                throw new UnsupportedOperationException(m.getName());
            });
            diagnostics.render(telemetry);
            return rows;
        }
    }
    public static void main(String[] args) throws Exception {
        new RobotCalibration().apply();
        check(HiveConfig.MIN_CONF == .85 && HiveConfig.CONFIRM_FRAMES == 3, "Restore 85% and three-frame defaults");
        Rig r = new Rig();
        r.frame(); r.wheels(.45, -.45, "Empty scene initially searches clockwise without forward power");
        check(r.control.getState() == BallChaseController.State.SEARCHING, "Initial search state");
        check(r.display().get("State").contains("No yellow ball detected, rotate right"), "Search action names the selected colour");
        r.acquire(ball(0, 20.8, 17, .97));
        r.wheels(.2812, .2188, "Photographed off-axis ball drives forward with Downloads steering");
        int reads = r.reads;
        for (int i = 0; i < 5; i++) { r.update(); r.wheels(.2812, .2188, "Repeated fresh frame does not pulse"); }
        check(r.reads == reads + 5, "Exactly one camera read per control update");
        r.frame(ball(0, 10, 17, .97)); r.wheels(.265, .235, "No old minimum-turn boost");
        r.frame(ball(0, 0, 17, .97)); r.wheels(.25, .25, "Centred ball drives straight");
        r.frame(ball(0, -10, 17, .97)); r.wheels(.235, .265, "Left correction");
        r.frame(ball(0, -20, 17, .97)); r.wheels(.22, .28, "Larger left correction");
        check(!r.display().containsKey("Attempts / sensor / failed"), "Follow mode does not present pickup goals");
        check(r.display().get("Check").contains("No distance-based arrival stop"), "Live display explains the stopping rule");

        Rig close = new Rig();
        close.acquire(ball(0, 0, -20, .95)); close.wheels(.25, .25, "Close ball still visible: no arrival stop");
        check(close.tracker.getLast().distIn < HiveConfig.STOP_DIST, "Fixture really is within the old pickup distance");
        close.frame(); close.wheels(0, 0, "First missing frame stops even a nearby target");
        check(close.tracker.getLast() != null && close.tracker.getLast().predicted, "A remembered lock cannot authorize coast or turn");
        check(close.display().get("State").contains("Yellow ball lost, stop and wait"), "Loss is labelled with the ball colour");
        long lock = HiveConfig.LOCK_LOST_MS;
        try { HiveConfig.LOCK_LOST_MS = 0; close.frame(); close.wheels(0, 0, "Expired lock stays stopped"); }
        finally { HiveConfig.LOCK_LOST_MS = lock; }
        close.acquire(ball(0, 0, -20, .95)); close.wheels(.25, .25, "An expired lock requires three new observations");
        check(close.control.getPickups() == 0 && close.control.getConfirmedPickups() == 0, "Loss and return never fabricate a pickup");

        Rig threshold = new Rig();
        threshold.frame(ball(1, 0, 10, .99));
        threshold.wheels(.45, -.45, "Wrong colour cannot end the initial search");
        threshold.frame(ball(0, 0, 10, .50));
        threshold.wheels(.45, -.45, "The former 50% threshold no longer accepts a target");
        threshold.frame(ball(0, 0, 10, .849));
        threshold.wheels(.45, -.45, "Below 85% cannot end the initial search");
        threshold.acquire(ball(0, 0, 10, .85));
        threshold.wheels(.25, .25, "Three detections at exactly 85% permit following");
        threshold.frame(ball(0, 0, 10, .849));
        threshold.wheels(0, 0, "Below 85% stops even with a remembered target");
        threshold.frame(ball(0, 0, 10, .85));
        threshold.wheels(.25, .25, "A fresh confirmed lock may resume on a real matching detection");

        for (JSONObject rejected : new JSONObject[]{ball(1, 0, 10, .99), ball(0, 0, 10, .84)}) {
            Rig gated = new Rig(); gated.acquire(ball(0, 0, 10, .95)); gated.frame(rejected);
            gated.wheels(0, 0, "Wrong colour or low confidence stops a running chase");
            gated.frame(ball(0, 0, 10, .95)); gated.wheels(.25, .25, "Accepted detection resumes after rejection");
        }
        Rig red = new Rig(); red.tracker.setAllowedClasses(1); red.acquire(ball(1, 0, 10, .96));
        check(red.display().get("State").contains("Red ball confirmed 3/3, drive toward it"), "Selected red target is named correctly");

        Rig many = new Rig();
        many.acquire(ball(0, 20, 10, .99), ball(0, -10, 0, .96)); many.wheels(.235, .265, "Hive chooses closest-looking ball, not the first row");
        many.frame(ball(0, 20, -5, .99), ball(0, -9, 1, .96)); many.wheels(.2365, .2635, "Hive keeps its original target when another appears closer");
        many.frame(ball(0, 20, -5, .99)); many.wheels(0, 0, "Losing the locked ball stops rather than following its prediction");

        RobotCalibration calibration = new RobotCalibration();
        calibration.cameraHeightCm = calibration.cameraPitchDeg = calibration.ballCenterCm = calibration.pickupDistanceCm = Double.NaN;
        check(calibration.followProblem() == null && calibration.driveProblem() != null, "Angle following needs no range calibration; distance modes still do");
        calibration.apply();
        try {
            Rig unknownRange = new Rig(); unknownRange.acquire(ball(0, 0, 30, .95));
            check(Double.isNaN(unknownRange.tracker.getLast().distIn), "Fixture has no usable distance estimate");
            unknownRange.wheels(.25, .25, "Valid angle detection works without distance geometry");
        } finally { new RobotCalibration().apply(); }
        calibration.driveVerified = false;
        check(calibration.followProblem() != null, "Motor direction verification is still required");

        Rig stale = new Rig(); stale.acquire(ball(0, 0, 10, .95)); stale.raw.age = 201; stale.update();
        stale.wheels(0, 0, "Stale camera stops all outputs");
        check(stale.control.isDone() && stale.control.getStopReason().equals("Camera fault"), "Camera failure ends the run");
        stale.frame(ball(0, 0, 10, .95)); stale.wheels(0, 0, "Camera recovery cannot restart a finished run");
        Rig scanFault = new Rig(); scanFault.frame(); scanFault.raw.age = 201; scanFault.update();
        scanFault.wheels(0, 0, "Stale camera also stops the initial search");
        check(scanFault.control.isDone() && scanFault.control.getStopReason().equals("Camera fault"), "Search camera fault ends the run");
        scanFault.frame(); scanFault.wheels(0, 0, "Camera recovery cannot restart the search");
        Rig missing = new Rig(); missing.acquire(ball(0, 0, 10, .95)); missing.raw = null; missing.update();
        missing.wheels(0, 0, "Missing camera result stops all outputs");
        Rig aborted = new Rig(); aborted.acquire(ball(0, 0, 10, .95)); aborted.control.abort();
        aborted.frame(ball(0, 0, 10, .95)); aborted.wheels(0, 0, "Caller STOP cannot restart on another detection");
        Rig scanAbort = new Rig(); scanAbort.frame(); scanAbort.control.abort();
        scanAbort.frame(); scanAbort.wheels(0, 0, "Caller STOP cancels the initial search");
        scanAbort.control.start(); scanAbort.frame(); scanAbort.wheels(.45, -.45, "Explicit fresh start restores search");
        aborted.control.start(); aborted.frame(); aborted.wheels(.45, -.45, "Fresh start clears the previous run's followed-ball flag");
        double sweep = HiveConfig.SEARCH_SWEEP_DEG;
        try {
            HiveConfig.SEARCH_SWEEP_DEG = 10;
            Rig limited = new Rig(); limited.frame();
            limited.now += 100_000_000L; limited.frame();
            limited.wheels(.45, -.45, "Initial search continues within its estimated sweep budget");
            limited.now += 20_000_000L; limited.frame();
            limited.wheels(0, 0, "Initial search stops when its estimated sweep budget expires");
            check(limited.control.isDone() && limited.control.getStopReason().equals("Search sweep finished without a target"), "Empty search has a bounded finish");
            limited.frame(ball(0, 0, 10, .95)); limited.wheels(0, 0, "New ball cannot restart a finished sweep");
        } finally { HiveConfig.SEARCH_SWEEP_DEG = sweep; }
        double budget = HiveConfig.HUNT_BUDGET_SEC;
        try {
            HiveConfig.HUNT_BUDGET_SEC = .001;
            Rig timeout = new Rig(); Thread.sleep(5); timeout.frame(ball(0, 0, 10, .95));
            timeout.wheels(0, 0, "Whole-run deadline overrides a visible target");
            check(timeout.control.getStopReason().equals("Hunt time limit reached"), "Time-limit cause retained");
            Rig scanTimeout = new Rig(); Thread.sleep(5); scanTimeout.frame();
            scanTimeout.wheels(0, 0, "Whole-run deadline also overrides initial search");
            check(scanTimeout.control.getStopReason().equals("Hunt time limit reached"), "Search time-limit cause retained");
        } finally { HiveConfig.HUNT_BUDGET_SEC = budget; }
        for (int seconds : new int[]{5, 10}) timeline(seconds);
        System.out.println("CameraFollowTest: " + checks + " checks passed; real Hive parser/tracker, no robot access");
    }
    static void timeline(int seconds) {
        Rig r = new Rig();
        for (int i = 0; i < seconds; i++) {
            r.now = 1_000_000_000L + i * 1_000_000_000L;
            if (i == 0 || i == 2) r.frame();
            else if (i == 1) r.acquire(ball(0, 0, 10, .95));
            else r.frame(ball(0, 0, 10, .95));
        }
        r.now = 1_000_000_000L + seconds * 1_000_000_000L;
        r.diagnostics.endRun(); r.control.abort(); r.diagnostics.stopped("Driver Station STOP");
        Map<String, String> rows = r.display();
        check(rows.keySet().stream().filter(k -> k.startsWith("s=")).count() == seconds, "Full " + seconds + "-second timeline retained");
        check(rows.get("s=1").contains("No yellow ball detected, rotate right"), "Initial search second preserved");
        check(rows.get("s=2").contains("Yellow ball candidate 1/3") && rows.get("s=2").contains("Yellow ball confirmed 3/3, drive toward it"), "Confirmation and approach preserved");
        check(rows.get("s=3").contains("Yellow ball lost, stop and wait"), "Loss preserved");
        check(rows.get("s=4").contains("Yellow ball reacquired, confirmed lock retained, drive toward it"), "Reacquisition preserved");
        r.wheels(0, 0, "Viewing the saved timeline keeps outputs zero");
    }
}
