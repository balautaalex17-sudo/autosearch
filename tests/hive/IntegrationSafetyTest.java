package org.firstinspires.ftc.teamcode.hive.tests;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import org.json.JSONArray;
import org.json.JSONObject;
import org.firstinspires.ftc.teamcode.hive.*;
import org.firstinspires.ftc.teamcode.hive.robot.RobotCalibration;
import org.firstinspires.ftc.teamcode.hive.wrapper.*;
import java.util.Collections;
import java.util.concurrent.atomic.AtomicInteger;

/** Actual robot defaults + real FTC12 result parsing; no network or physical devices. */
public final class IntegrationSafetyTest {
    static int checks;
    static void check(boolean ok, String message) {
        checks++;
        if (!ok) throw new AssertionError(message);
    }
    static class Result extends LLResult {
        long age;
        Result(JSONObject json) { super(json); }
        @Override public long getStaleness() { return age; }
    }
    static class ConnectivityCamera extends Limelight3A {
        boolean connected;
        int reads;
        LLResult latest;
        ConnectivityCamera() { super(null, "disposable-camera", java.net.InetAddress.getLoopbackAddress()); }
        @Override public boolean isConnected() { return connected; }
        @Override public LLResult getLatestResult() {
            if (!connected) throw new AssertionError("Disconnected SDK placeholder must not be parsed");
            reads++;
            return latest;
        }
    }
    static JSONObject frame(double timestamp, boolean ball) throws Exception {
        JSONObject raw = new JSONObject().put("pID", 1).put("pTYPE", "pipe_neuralDetector")
                .put("ts", timestamp).put("v", ball ? 1 : 0).put("Detector", new JSONArray());
        if (ball) raw.getJSONArray("Detector").put(new JSONObject().put("class", "yellow_pollen")
                .put("classID", 0).put("conf", .95).put("tx", 5).put("ty", -20).put("ta", 2));
        return raw;
    }
    static void geometry() {
        HiveConfig.CAM_H=27.5/2.54; HiveConfig.CAM_PITCH_DEG=0; HiveConfig.BALL_H=3.5/2.54;
        HiveConfig.STOP_DIST=20/2.54; HiveConfig.COAST_MAX_DIST=30/2.54;
        HiveConfig.CAM_X_OFFSET=0; HiveConfig.CAM_Y_OFFSET=0;
    }
    public static void main(String[] args) throws Exception {
        defaultsAndCalibration();
        packetValidation();
        confirmationAndLock();
        motorBehavior();
        wrapperAndProjection();
        followerProtection();
        pickupSensorEdges();
        wrapperConfirmedRun();
        calibrationFromCode();
        cameraConnectivity();
        System.out.println("IntegrationSafetyTest: " + checks + " checks passed (no robot access)");
    }
    static void defaultsAndCalibration() {
        RobotCalibration c = new RobotCalibration();
        check(c.cameraHeightCm==27.5 && c.heightMeasured, "user-measured lens height is the default");
        check(Math.abs(HiveConfig.CAM_H-27.5/2.54)<1e-9, "Hive starts with measured lens height in inches");
        check(c.driveVerified,"owner-confirmed working DECODE direction mapping is enabled");
        check(c.geometryEstimated && c.cameraPitchDeg==25 && c.ballCenterCm==7.62 && c.pickupDistanceCm==40.64,
                "owner-requested upstream estimates are explicit and not labelled measured");
        check(c.driveProblem()==null && c.fieldProblem()!=null, "temporary geometry enables direct chase but not field navigation");
        c.cameraPitchDeg=Double.NaN;
        check(c.driveProblem().contains("cameraPitchDeg"),"missing tilt points to the editable code field");
        c.cameraPitchDeg=0;
        c.ballCenterCm=Double.NaN;
        check(c.driveProblem().contains("ballCenterCm"),"missing ball height points to the editable code field");
        c.ballCenterCm=3.5;
        c.pickupDistanceCm=Double.NaN;
        check(c.driveProblem().contains("pickupDistanceCm"),"missing pickup distance points to the editable code field");
        c.pickupDistanceCm=20;
        check(c.driveProblem()==null, "level camera geometry is allowed");
        c.apply();
        check(Math.abs(HiveConfig.CAM_H-27.5/2.54)<1e-9, "cm converted to inches once");
        check(HiveConfig.MAX_FWD==.25 && HiveConfig.SEARCH_TURN==.45 && HiveConfig.MAX_WHEEL_POWER==.45,
                "normal current-robot autonomous power with bounded wheel commands");
        check(HiveConfig.CONFIRM_FRAMES==1 && HiveConfig.MIN_CONF==.50, "first valid frame accepted at the requested 50% confidence threshold");
        check(HiveConfig.LIMELIGHT_PIPELINE==1, "Hive uses separate camera pipeline");
        check(c.fieldProblem()!=null, "field navigation needs Pinpoint calibration");
        c.pinpointVerified=true; c.cameraForwardCm=0; c.cameraLeftCm=0;
        c.startXIn=24; c.startYIn=24; c.startHeadingDeg=0;
        check(c.fieldProblem()!=null,"estimated geometry cannot enable Pinpoint even with other fields filled");
        c.geometryEstimated=false;
        check(c.fieldProblem()==null, "complete field configuration accepted");
        c.startXIn=Double.NaN;
        check(c.fieldProblem()!=null, "NaN pose rejected");
        geometry();
    }
    static void packetValidation() throws Exception {
        Result[] current={new Result(frame(1,true))};
        AtomicInteger reads=new AtomicInteger();
        LimelightDetectionSource source=new LimelightDetectionSource(() -> {reads.incrementAndGet();return current[0];});
        source.refresh();
        check(source.healthy() && source.latest().size()==1, "SDK12 neural packet accepted");
        source.frame(); source.stalenessMs(); source.latest(); source.healthy();
        check(reads.get()==1, "snapshot metadata does not reread camera");
        JSONObject sdkType=frame(1.5,true);sdkType.remove("pTYPE");sdkType.put("pipelineType","Neural Detector");
        current[0]=new Result(sdkType);source.refresh();check(source.healthy(),"SDK pipelineType spelling also accepted");
        String[] missing={"pID","ts","v","pTYPE"};
        for(String key:missing) {
            JSONObject raw=frame(2,true); raw.remove(key); current[0]=new Result(raw); source.refresh();
            check(!source.healthy(), "missing "+key+" rejected instead of SDK default");
        }
        for(Object[] pair:new Object[][]{{"pID",0},{"pID","1"},{"pTYPE","pipe_python"},{"pTYPE","pipe_neuralClassifier"},{"ts",0},{"ts","NaN"},{"v",2}}) {
            current[0]=new Result(frame(3,true).put((String)pair[0],pair[1])); source.refresh();
            check(!source.healthy(), "malformed envelope "+pair[0]);
        }
        for(String key:new String[]{"class","classID","conf","tx","ty","ta"}) {
            JSONObject raw=frame(4,true); raw.getJSONArray("Detector").getJSONObject(0).remove(key);
            current[0]=new Result(raw); source.refresh();
            check(!source.healthy() && source.latest().isEmpty(), "missing row "+key+" rejected");
        }
        for(Object[] pair:new Object[][]{{"class","person"},{"classID",.5},{"classID",3},{"conf",1.1},{"conf","NaN"},{"tx",90},{"ty","Infinity"},{"ta",0}}) {
            JSONObject raw=frame(5,true); raw.getJSONArray("Detector").getJSONObject(0).put((String)pair[0],pair[1]);
            current[0]=new Result(raw); source.refresh(); check(!source.healthy(), "invalid row "+pair[0]);
        }
        current[0]=new Result(frame(6,true)); current[0].age=-1; source.refresh(); check(!source.healthy(), "negative age");
        current[0].age=201; source.refresh(); check(!source.healthy(), "expired receipt");
        current[0]=new Result(frame(7,false)); source.refresh(); check(source.healthy() && source.latest().isEmpty(), "fresh empty scene remains healthy");
        Thread.sleep(220); source.refresh(); check(!source.healthy(), "unchanged frame with fresh receipt times out");
        current[0]=new Result(frame(8,false)); source.refresh(); check(source.healthy(), "advancing camera recovers");
        current[0]=null; source.refresh(); check(!source.healthy(), "disconnected camera");
    }
    static void confirmationAndLock() {
        RobotHarness.ScriptedSource source=new RobotHarness.ScriptedSource();
        BallTracker tracker=new BallTracker(source); tracker.requireConfirmation(3); tracker.setAllowedClasses(0);
        BallTracker.RawDet ball=new BallTracker.RawDet(0,5,-20,.95,2);
        source.feed(Collections.singletonList(ball)); check(tracker.update()==null, "frame one held");
        for(int i=0;i<20;i++) check(tracker.update()==null, "repeated frame cannot confirm");
        source.feed(Collections.singletonList(ball)); check(tracker.update()==null, "frame two held");
        source.feed(Collections.singletonList(ball)); check(tracker.update()!=null, "frame three confirms");
        source.staleness=201; check(tracker.update()==null && !tracker.hasConfirmedTarget(), "stale packet immediately drops lock");
        source.staleness=0; tracker.lockOn(0,5,-20,.95);
        check(tracker.update()==null, "wrapper lock selection cannot bypass confirmation");
        for(int i=0;i<3;i++) {source.feed(Collections.singletonList(ball)); tracker.update();}
        check(tracker.hasConfirmedTarget(), "selected target confirms on new frames");
        tracker.reset(); source.feed(Collections.singletonList(new BallTracker.RawDet(0,5,-20,Double.NaN,2)));
        check(tracker.update()==null && tracker.getConfirmStreak()==0, "NaN confidence rejected in generic sources");
        check(Double.isNaN(tracker.groundRange(20)), "above horizon cannot become a drive distance");
        check(Double.isNaN(tracker.groundRange(-90)), "invalid ground ray rejected");
    }
    static final class Rig {
        final RobotHarness.ScriptedSource source=new RobotHarness.ScriptedSource();
        final BallTracker tracker=new BallTracker(source);
        final MockMotor lf=new MockMotor(),rf=new MockMotor(),lb=new MockMotor(),rb=new MockMotor(),intake=new MockMotor();
        final BallChaseController controller=new BallChaseController(tracker,lf,rf,lb,rb,intake);
        Rig(){tracker.setAllowedClasses(0);controller.setMaxPickups(1);controller.start();}
        void see(double tx,double ty) {source.feed(Collections.singletonList(new BallTracker.RawDet(0,tx,ty,.95,2)));controller.update();}
        void confirm(double tx,double ty) {for(int i=0;i<Math.max(1,tracker.getConfirmationFrames());i++) see(tx,ty);}
        boolean stopped(){return lf.power==0&&rf.power==0&&lb.power==0&&rb.power==0&&intake.power==0;}
    }
    static void motorBehavior() throws Exception {
        Rig r=new Rig();
        BallChaseController.configureMecanumDirections(r.lf,r.rf,r.lb,r.rb);
        check(r.lf.direction==DcMotorSimple.Direction.REVERSE && r.rf.direction==DcMotorSimple.Direction.FORWARD
                && r.lb.direction==DcMotorSimple.Direction.REVERSE && r.rb.direction==DcMotorSimple.Direction.FORWARD, "working DECODE direction mapping");
        r.source.feed(Collections.emptyList());r.controller.update();
        check(r.lf.power>0 && r.rf.power<0 && r.lb.power>0 && r.rb.power<0, "empty scene searches clockwise");
        for(BallTracker.RawDet rejected:new BallTracker.RawDet[]{
                new BallTracker.RawDet(0,5,-20,.49,2),new BallTracker.RawDet(1,5,-20,.95,2),
                new BallTracker.RawDet(0,Double.NaN,-20,.95,2)}) {
            r.source.feed(Collections.singletonList(rejected));r.controller.update();
            check(!r.tracker.hasConfirmedTarget()&&r.controller.getCommandedForward()==0&&r.intake.power==0,
                    "one-frame detection still rejects low confidence, wrong colour and malformed angles");
        }
        r.see(5,-20);check(r.tracker.hasConfirmedTarget()&&r.lf.power>r.rf.power&&r.rf.power>0,
                "first valid detection immediately replaces search with approach");
        r.controller.update();check(r.lf.power>r.rf.power&&r.rf.power>0,"re-reading a healthy frame does not re-enter a confirmation hold");
        check(Math.max(r.lf.power,r.rf.power)<=HiveConfig.MAX_WHEEL_POWER, "wheel power cap");
        r.source.staleness=201;r.controller.update();check(r.stopped() && r.controller.isDone(), "camera fault stops chassis and intake");
        check(r.controller.getStopReason().equals("Camera fault"), "camera stop is distinguished from normal completion");
        r.controller.abort();
        check(r.controller.getStopReason().equals("Camera fault") && r.stopped(), "cleanup preserves the stop cause");
        r.source.staleness=0;r.controller.start();r.confirm(0,-40);
        check(r.controller.getStopReason().equals("Running"), "new run clears the previous stop cause");
        r.source.feed(Collections.emptyList());r.controller.update();
        check(r.controller.getState()==BallChaseController.State.COASTING && r.lf.power>0, "brief real loss near intake coasts");
        r.source.staleness=201;r.controller.update();
        check(r.stopped() && r.controller.getPickups()==0, "camera failure during coast is not pickup evidence");
        long dwell=HiveConfig.PICKUP_DWELL_MS; HiveConfig.PICKUP_DWELL_MS=5;
        try {
            Rig pickup=new Rig();pickup.confirm(0,-55);Thread.sleep(8);pickup.see(0,-55);
            check(pickup.controller.isDone() && pickup.controller.getPickups()==1, "bounded pickup dwell completes");
            check(pickup.controller.getConfirmedPickups()==0 && pickup.stopped(), "no sensor means unconfirmed attempt; final output zero");
            check(pickup.controller.getStopReason().equals("Pickup attempt goal reached"), "pickup stop is labelled as an attempt");
            Rig confirmed=new Rig();confirmed.controller.setPickupConfirmer(() -> true);confirmed.confirm(0,-55);
            Thread.sleep(8);confirmed.see(0,-55);
            check(confirmed.controller.getConfirmedPickups()==1, "sensor confirms pickup separately");
        } finally {HiveConfig.PICKUP_DWELL_MS=dwell;}
        double budget=HiveConfig.HUNT_BUDGET_SEC;HiveConfig.HUNT_BUDGET_SEC=.005;
        try {Rig timeout=new Rig();Thread.sleep(8);timeout.see(0,-20);check(timeout.stopped()&&timeout.controller.isDone(),"whole-run time budget");
            check(timeout.controller.getStopReason().equals("Hunt time limit reached"), "time limit has a distinct reason");}
        finally {HiveConfig.HUNT_BUDGET_SEC=budget;}
        HiveConfig.STOP_DIST=Double.NaN;Rig bad=new Rig();bad.see(0,-20);check(bad.stopped()&&bad.controller.isDone(),"invalid calibration stops driving");
        check(bad.controller.getStopReason().equals("Invalid camera / pickup geometry"), "geometry fault has a distinct reason");geometry();
        Rig manual=new Rig();manual.controller.abort();
        check(manual.stopped() && manual.controller.getStopReason().equals("Stopped by caller"), "manual abort is labelled and stops all motors");
    }
    static class Drive extends MecanumWrangler {
        Drive(Rig r){super(r.tracker,r.lf,r.rf,r.lb,r.rb,r.intake);}
        void command(double f,double s,double t){driveRobot(f,s,t);}
    }
    static void wrapperAndProjection() {
        Rig r=new Rig();Drive w=new Drive(r);w.command(1,1,1);
        check(Math.abs(r.lf.power-HiveConfig.MAX_WHEEL_POWER)<1e-9, "saturated mix preserves configured cap");
        check(Math.abs(r.rf.power+r.lf.power/3)<1e-9, "wheel ratios preserved while clamping");
        w.command(Double.NaN,0,0);check(r.stopped(),"nonfinite motor command becomes zero");
        w.yellows().grabUpTo(2);w.start();r.source.staleness=201;w.update();
        check(w.isDone()&&r.stopped()&&w.getPickups()==0, "wrapper aborts on stale camera");
        check(BallWrangler.projectBall(0,-20,new RobotPose(24,24,0))!=null, "valid field projection");
        check(BallWrangler.projectBall(Double.NaN,-20,new RobotPose(24,24,0))==null, "nonfinite field projection rejected");
    }
    static void followerProtection() throws Exception {
        RobotHarness rig=new RobotHarness();
        BallChaseFollower hunt=new BallChaseFollower(rig.follower,rig.newTracker(),null);
        hunt.start();rig.source.staleness=201;hunt.update();
        check(hunt.isDone()&&rig.drivetrain.breakCalls>0,"Pedro cancels path on camera fault");
        long settle=HiveConfig.SETTLE_MS,scan=HiveConfig.SCAN_MS;
        int confirmation=HiveConfig.CONFIRM_FRAMES;
        HiveConfig.CONFIRM_FRAMES=3; // Exercise the follower's optional multi-frame configuration.
        HiveConfig.SETTLE_MS=0;HiveConfig.SCAN_MS=20;
        try {
            RobotHarness repeated=new RobotHarness();BallChaseFollower h=new BallChaseFollower(repeated.follower,repeated.newTracker(),null);
            h.setAllowedClasses(0);
            BallTracker.RawDet box=new BallTracker.RawDet(0,0,-20,.95,2);
            repeated.source.dets=java.util.Arrays.asList(box,box,box);
            h.start();for(int i=0;i<30;i++){h.update();Thread.sleep(1);}
            check(h.getState()!=BallChaseFollower.State.TRAVEL && h.getState()!=BallChaseFollower.State.CHASE,
                    "one repeated frame cannot create a confirmed field target");
            h.abort();
        } finally {HiveConfig.SETTLE_MS=settle;HiveConfig.SCAN_MS=scan;HiveConfig.CONFIRM_FRAMES=confirmation;}
    }
    static void pickupSensorEdges() {
        boolean[] blocked={true};
        BeamPickupConfirmer beam=new BeamPickupConfirmer(() -> blocked[0]);
        beam.sample();check(!beam.isBallInIntake(),"ball already present at START is not a new pickup");
        blocked[0]=false;beam.sample();blocked[0]=true;beam.sample();blocked[0]=false;beam.sample();
        check(beam.isBallInIntake(),"entry is latched even if beam clears before dwell check");
        check(!beam.isBallInIntake(),"same entry cannot count twice");
        blocked[0]=true;beam.sample();check(beam.isBallInIntake(),"next clear-to-blocked edge can confirm another ball");
        beam.reset();check(!beam.isBallInIntake(),"new run discards old confirmation");
    }
    static void wrapperConfirmedRun() throws Exception {
        Rig r=new Rig();r.tracker.requireConfirmation(3);Drive w=new Drive(r);
        w.yellows().grabUpTo(1).within(2);w.start();
        BallTracker.RawDet ball=new BallTracker.RawDet(0,0,-55,.95,2);
        r.source.feed(Collections.singletonList(ball));w.update();
        check(r.stopped() && w.getPickups()==0,"wrapper selects without bypassing frame gate");
        for(int i=0;i<2;i++) {r.source.feed(Collections.singletonList(ball));w.update();check(r.stopped(),"wrapper holds before confirmation");}
        long dwell=HiveConfig.PICKUP_DWELL_MS;HiveConfig.PICKUP_DWELL_MS=5;
        try {
            r.source.feed(Collections.singletonList(ball));w.update();
            Thread.sleep(8);r.source.feed(Collections.emptyList());w.update();w.update();
            check(w.getPickups()==1 && w.getConfirmedPickups()==0,"wrapper dwell finishes even after target disappears");
            check(w.isDone()&&r.stopped(),"completed wrapper stops outputs");
        } finally {HiveConfig.PICKUP_DWELL_MS=dwell;w.abort();}
    }
    static void calibrationFromCode() {
        RobotCalibration c=new RobotCalibration();
        c.apply();
        check(HiveConfig.driveGeometryValid() && c.geometryEstimated,"requested temporary code geometry enables direct camera chase");
        // Disposable fixture measurements only, not values for the physical robot.
        c.cameraHeightCm=31.2; c.cameraPitchDeg=12; c.ballCenterCm=4.5; c.pickupDistanceCm=23;
        c.cameraForwardCm=8; c.cameraLeftCm=-2;
        c.apply();
        check(c.driveProblem()==null && HiveConfig.driveGeometryValid(),"complete code calibration reaches the runtime guard");
        check(Math.abs(HiveConfig.CAM_H-31.2/2.54)<1e-9 && HiveConfig.CAM_PITCH_DEG==12,
                "code lens geometry replaces runtime values");
        check(Math.abs(HiveConfig.BALL_H-4.5/2.54)<1e-9 && Math.abs(HiveConfig.STOP_DIST-23/2.54)<1e-9,
                "code ball and pickup measurements are converted to inches");
        check(Math.abs(HiveConfig.CAM_X_OFFSET-8/2.54)<1e-9 && Math.abs(HiveConfig.CAM_Y_OFFSET+2/2.54)<1e-9,
                "optional field offsets keep their signs and units");
        c.driveVerified=false;
        check(c.driveProblem().contains("driveVerified"),"a code wheel-check reversal is respected");
        c.driveVerified=true; c.cameraPitchDeg=85;
        check(c.driveProblem()!=null,"invalid camera tilt remains blocked");
        c.cameraPitchDeg=12; c.ballCenterCm=c.cameraHeightCm;
        check(c.driveProblem()!=null,"ball centre at lens height remains blocked");
        c.ballCenterCm=4.5; c.pickupDistanceCm=0;
        check(c.driveProblem()!=null,"zero pickup distance remains blocked");
        RobotCalibration nextRun=new RobotCalibration();
        check(nextRun.cameraHeightCm==27.5 && nextRun.driveVerified && nextRun.geometryEstimated
                && nextRun.cameraPitchDeg==25 && nextRun.ballCenterCm==7.62 && nextRun.pickupDistanceCm==40.64,
                "new runs use the code template without inheriting previous runtime edits");
        geometry();
    }
    static void cameraConnectivity() throws Exception {
        LimelightDetectionSource missing=new LimelightDetectionSource((Limelight3A)null);
        missing.refresh();
        check(!missing.healthy() && missing.getStatus().equals("No camera reading"),"missing camera has a clear status");
        ConnectivityCamera camera=new ConnectivityCamera();
        camera.latest=new Result(frame(1,true));
        LimelightDetectionSource source=new LimelightDetectionSource(camera);
        source.refresh();
        check(!source.healthy() && camera.reads==0 && source.getStatus().equals("No camera reading"),
                "disconnected camera is not mislabelled as wrong pipeline");
        camera.connected=true; source.refresh();
        check(source.healthy() && source.latest().size()==1 && camera.reads==1,"reconnected camera supplies fresh detections");
        camera.connected=false; source.refresh();
        check(!source.healthy() && source.latest().isEmpty(),"disconnect clears old detections");
        camera.connected=true; camera.latest=new Result(frame(2,true).put("pID",0)); source.refresh();
        check(!source.healthy() && source.getStatus().equals("Wrong or missing pipeline"),
                "a connected camera on a wrong pipeline still reports the real configuration fault");
    }
}
