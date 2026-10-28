package org.firstinspires.ftc.teamcode.hive.tests;

import com.qualcomm.hardware.limelightvision.LLResult;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hive.*;
import org.firstinspires.ftc.teamcode.hive.robot.RobotCalibration;
import org.json.JSONArray;
import org.json.JSONObject;
import java.lang.reflect.Proxy;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.concurrent.atomic.AtomicInteger;

/** Disposable diagnostics tests: real parser/controller, no network or physical motors. */
public final class DiagnosticsTest {
    static int checks;
    static void check(boolean ok,String message) { checks++; if(!ok)throw new AssertionError(message); }
    static class Result extends LLResult {
        long age;
        Result(JSONObject json) { super(json); }
        @Override public long getStaleness() { return age; }
    }
    static JSONObject packet(int ts,double rangeCm,double tx) throws Exception {
        return packet(ts,rangeCm,tx,0);
    }
    static JSONObject packet(int ts,double rangeCm,double tx,int colour) throws Exception {
        RobotCalibration c=new RobotCalibration();
        double ty=c.cameraPitchDeg-Math.toDegrees(Math.atan((c.cameraHeightCm-c.ballCenterCm)/rangeCm));
        return new JSONObject().put("pID",1).put("pTYPE","pipe_neuralDetector").put("ts",ts).put("v",1)
                .put("Detector",new JSONArray().put(new JSONObject().put("class",new String[]{"yellow_pollen","red_nectar","blue_nectar"}[colour]).put("classID",colour)
                        .put("conf",.95).put("tx",tx).put("ty",ty).put("ta",2)));
    }
    static Map<String,String> render(HiveDiagnostics diag) {
        Map<String,String> values=new LinkedHashMap<>();
        Telemetry t=(Telemetry)Proxy.newProxyInstance(Telemetry.class.getClassLoader(),new Class<?>[]{Telemetry.class},(p,m,a)->{
            if(m.getName().equals("clearAll")) { values.clear();return null; }
            if(m.getName().equals("addData")) {
                check(!values.containsKey((String)a[0]),"No duplicate captions");
                values.put((String)a[0],String.valueOf(a[1]));return null;
            }
            throw new UnsupportedOperationException(m.getName());
        });
        diag.render(t);
        check(values.containsKey("Stopped")||values.size()<=11,"Live diagnostics keep the readable page row budget");
        return values;
    }
    static void next(HiveDiagnostics diag) { diag.navigate(false,false);diag.navigate(false,true); }
    public static void main(String[]args) throws Exception {
        new RobotCalibration().apply();
        Result[] raw={new Result(packet(1,100,0))};
        AtomicInteger reads=new AtomicInteger();
        LimelightDetectionSource source=new LimelightDetectionSource(()->{reads.incrementAndGet();return raw[0];});
        BallTracker tracker=new BallTracker(source);
        tracker.requireConfirmation(3); // Retain coverage of optional multi-frame diagnostics.
        tracker.setAllowedClasses(0);
        MockMotor lf=new MockMotor(),rf=new MockMotor(),lb=new MockMotor(),rb=new MockMotor(),intake=new MockMotor();
        BallChaseController.configureMecanumDirections(lf,rf,lb,rb);
        BallChaseController control=new BallChaseController(tracker,lf,rf,lb,rb,intake);
        long[] clock={1_000_000_000L};
        HiveDiagnostics diag=new HiveDiagnostics(source,tracker,lf,rf,lb,rb,intake,false,true,()->clock[0]);
        diag.beginRun();
        control.start();
        control.update();diag.capture(control,null,null);
        check(render(diag).get("Decision").contains("confirming"),"First candidate holds with explicit cause");
        check(render(diag).get("Check").startsWith("Holding"),"A confirming hold must not be described as a search turn");
        int count=reads.get(),writes=lf.setPowerCalls;
        for(int i=0;i<4;i++) {render(diag);next(diag);}
        check(reads.get()==count && lf.setPowerCalls==writes,"Rendering and navigation never poll camera or write motors");
        diag.navigate(false,true); // held, already pressed by next()
        check(render(diag).get("View").contains("SUMMARY"),"Holding right advances only once");
        check(source.diagnostics().distinctFrames==1,"Page changes cannot inflate distinct frames");
        control.update();diag.capture(control,null,null);
        check(tracker.getConfirmStreak()==1,"Repeated SDK result cannot confirm a target");
        for(int i=2;i<=3;i++) {
            raw[0]=new Result(packet(i,100,0));clock[0]+=100_000_000L;
            control.update();diag.capture(control,null,null);
        }
        Map<String,String> summary=render(diag);
        check(summary.get("Decision").startsWith("Approach:"),"Approach reason explains its geometry gate");
        check(summary.get("Wheel power LF/RF/LB/RB").startsWith("+0.25 / +0.25 / +0.25 / +0.25"),"Correct forward commands displayed");
        check(summary.get("Target (cm / deg)").contains("REAL")&&summary.get("Target (cm / deg)").contains("100.0cm"),"Target is identified as real with centimetre range");
        String log=diag.pollLog(false);
        check(log.contains("pipeline=1.0")&&log.contains("lastTarget=tx="),"Run log contains camera and historical movement evidence");
        check(diag.pollLog(false)==null,"Unchanged logs are throttled");
        clock[0]+=1_600_000_000L;raw[0]=new Result(packet(4,100,0));
        control.update();diag.capture(control,null,null);
        check(render(diag).get("Check").startsWith("Range not falling"),"Advisory catches forward motion without camera range progress");
        check(lf.power==.25 && rf.power==.25,"Advisory does not retune or stop motion");
        clock[0]+=100_000_000L;raw[0]=new Result(packet(5,90,0));
        control.update();diag.capture(control,null,null);
        check(!render(diag).get("Check").startsWith("Range not falling"),"Range progress clears advisory");
        next(diag);
        Map<String,String> camera=render(diag);
        check(camera.get("Frame evidence").contains("distinct=5"),"Camera page counts distinct timestamps");
        check(camera.get("Confirmation / candidate").contains("3/3"),"Confirmation evidence is visible");
        next(diag);
        check(render(diag).get("leftfront").contains("REVERSE")&&render(diag).get("leftfront").contains("ticks="),"Drive page exposes real motor direction and passive encoder read");
        next(diag);
        String lastMove=render(diag).get("last movement"),lastTarget=render(diag).get("target at last movement");
        String lastWheels=render(diag).get("last moving wheels LF/RF/LB/RB");
        control.abort();diag.stopped("Driver B");
        Map<String,String> timeline=render(diag);
        check(timeline.get("View").contains("full timeline"),"Stopping immediately shows the full timeline without a gamepad");
        check(timeline.get("s=1").contains("Yellow ball candidate 1/3, stop and check")
                &&timeline.get("s=1").contains("Yellow ball candidate 2/3, stop and check")
                &&timeline.get("s=1").contains("Yellow ball confirmed 3/3, drive toward it"),"All confirmation steps survive in their second");
        check(timeline.get("s=2 (partial)").equals("Yellow ball confirmed 3/3, drive toward it"),"A continuing approach fills the partial final second");
        check(timeline.get("Stopped").equals("Driver B"),"Stop cause is separate from historical commands");
        check(!timeline.containsKey("Selected target")&&!timeline.containsKey("Wheel power LF/RF/LB/RB"),"Finished view omits the detailed pages");
        String finalLog=diag.pollLog(true);
        check(finalLog.contains(lastMove)&&finalLog.contains(lastTarget)&&finalLog.contains(lastWheels),"Detailed last movement remains in logs after cleanup");
        check(finalLog.contains("wheels=+0.00 / +0.00 / +0.00 / +0.00")&&finalLog.contains("attempts/sensor/failed=0/0/0"),"Final log retains zero outputs and truthful counts");
        int frozenReads=reads.get();
        raw[0]=new Result(packet(6,10,30));
        clock[0]+=20_000_000_000L;next(diag);
        check(reads.get()==frozenReads&&render(diag).equals(timeline),"Time, navigation and changing camera data cannot replace the saved timeline");
        parserEvidence();
        unavailableEncoder();
        automaticPages();
        travelMath();
        timelineColours();
        singleFrameDetection();
        candidateGapColour();
        System.out.println("DiagnosticsTest: "+checks+" checks passed; no robot access");
    }
    static void singleFrameDetection() throws Exception {
        Result[] raw={new Result(packet(1,100,23,2))};
        LimelightDetectionSource source=new LimelightDetectionSource(()->raw[0]);
        BallTracker tracker=new BallTracker(source);tracker.setAllowedClasses(2);
        MockMotor lf=new MockMotor(),rf=new MockMotor(),lb=new MockMotor(),rb=new MockMotor(),intake=new MockMotor();
        long[] time={1_000_000_000L};
        BallChaseController control=new BallChaseController(tracker,lf,rf,lb,rb,intake,()->time[0]);
        HiveDiagnostics diag=new HiveDiagnostics(source,tracker,lf,rf,lb,rb,intake,false,true,()->time[0]);
        diag.beginRun();control.start();control.update();diag.capture(control,null,null);
        check(tracker.getConfirmationFrames()==1&&tracker.hasConfirmedTarget(),"Default accepts the very first valid camera observation");
        check(control.getCommandedForward()==0&&lf.power>0&&rf.power<0,"Off-axis ball immediately requests aiming, not forward search motion");
        check(render(diag).get("State").contains("Blue ball detected, turn right"),"Live state names the detected ball without candidate or count");
        next(diag);
        check(render(diag).get("Detection rule").equals("One valid frame accepts a ball")
                &&!render(diag).containsKey("Confirmation / candidate"),"Camera page explains single-frame acceptance without a misleading 0/1 counter");
        time[0]+=100_000_000L;raw[0]=new Result(packet(2,100,23,2).put("Detector",new JSONArray()));
        control.update();diag.capture(control,null,null);
        String loss=render(diag).get("State");
        check(loss.contains("Blue ball lost")&&!loss.contains("count reset")&&!loss.contains("detected"),"Missing observation is reported as loss, not a newly detected ball");
        time[0]+=100_000_000L;raw[0]=new Result(packet(3,100,23,2));
        control.update();diag.capture(control,null,null);
        check(render(diag).get("State").contains("Blue ball detected, turn right"),"One returning observation immediately reacquires the ball");
        time[0]+=100_000_000L;diag.endRun();control.abort();diag.stopped("Driver Station STOP");
        String row=render(diag).get("s=1 (partial)");
        String detection="Blue ball detected, turn right";
        int lost=row.indexOf("Blue ball lost");
        check(row.startsWith(detection)&&lost>0&&row.indexOf(detection,lost)>lost,"Saved timeline keeps detection, loss and reacquisition in order");
        check(!row.contains("candidate")&&!row.contains("1/1")&&!row.contains("3/3")&&!row.contains("count reset"),"Default finished view has simple ball labels throughout");
    }
    static void candidateGapColour() throws Exception {
        Result[] raw={new Result(packet(1,100,0,1))};
        LimelightDetectionSource source=new LimelightDetectionSource(()->raw[0]);
        BallTracker tracker=new BallTracker(source);tracker.requireConfirmation(3);tracker.setAllowedClasses(1);
        MockMotor motor=new MockMotor();long[] time={1_000_000_000L};
        BallChaseController control=new BallChaseController(tracker,motor,motor,motor,motor,motor,()->time[0]);
        HiveDiagnostics diag=new HiveDiagnostics(source,tracker,motor,motor,motor,motor,motor,false,true,()->time[0]);
        diag.beginRun();control.start();control.update();diag.capture(control,null,null);
        check(render(diag).get("State").contains("Red ball candidate 1/3"),"Live telemetry names the first candidate frame");
        time[0]+=100_000_000L;raw[0]=new Result(packet(2,100,0,1).put("Detector",new JSONArray()));
        control.update();diag.capture(control,null,null);
        check(motor.power==0&&tracker.getConfirmClass()==null,"Candidate gap holds motors even after confirmation clears");
        check(render(diag).get("State").contains("candidate lost, count reset 0/3"),"Live telemetry explicitly reports lost candidate and reset");
        time[0]+=100_000_000L;raw[0]=new Result(packet(3,100,0,1));
        control.update();diag.capture(control,null,null);
        check(render(diag).get("State").contains("candidate 1/3"),"Returning candidate restarts at one");
        time[0]+=100_000_000L;control.update();diag.capture(control,null,null);
        check(render(diag).get("State").contains("candidate 1/3"),"Re-reading the same frame does not advance the displayed count");
        time[0]+=100_000_000L;raw[0]=new Result(packet(4,100,0,1));
        control.update();diag.capture(control,null,null);
        check(render(diag).get("State").contains("candidate 2/3"),"Second fresh frame displays two");
        time[0]+=100_000_000L;raw[0]=new Result(packet(5,100,0,1));
        control.update();diag.capture(control,null,null);
        check(render(diag).get("State").contains("confirmed 3/3"),"Third fresh frame displays confirmed");
        time[0]+=100_000_000L;raw[0]=new Result(packet(6,100,0,1).put("Detector",new JSONArray()));
        control.update();diag.capture(control,null,null);
        check(render(diag).get("State").contains("lost")&&render(diag).get("State").contains("count reset 0/3"),"Loss after confirmation also shows the actual reset");
        time[0]+=100_000_000L;raw[0]=new Result(packet(7,100,0,1));
        control.update();diag.capture(control,null,null);
        check(render(diag).get("State").contains("confirmed lock retained")&&!render(diag).get("State").contains("confirmed 3/3"),"Retained lock reacquisition does not invent three new confirmation frames");
        time[0]+=100_000_000L;diag.endRun();control.abort();diag.stopped("Driver Station STOP");
        String row=render(diag).get("s=1 (partial)");
        String first="Red ball candidate 1/3, stop and check";
        int loss=row.indexOf("Red ball candidate lost, count reset 0/3, stay stopped and recheck");
        int restarted=row.indexOf(first,loss);
        check(row.indexOf(first)<loss&&loss<restarted&&restarted<row.indexOf("candidate 2/3")
                &&row.indexOf("candidate 2/3")<row.indexOf("confirmed 3/3"),"Saved timeline keeps candidate, loss, reset, restart and confirmation in chronological order");
        check(row.indexOf(first)==row.lastIndexOf(first,loss)&&row.indexOf(first,restarted+first.length())<0,"Repeated control reads add no duplicate progress entries");
    }
    static void timelineColours() throws Exception {
        String[] names={"Yellow","Red","Blue"};
        for(int colour=0;colour<names.length;colour++) {
            Result[] raw={new Result(packet(1,100,0,colour).put("Detector",new JSONArray()))};
            LimelightDetectionSource source=new LimelightDetectionSource(()->raw[0]);
            BallTracker tracker=new BallTracker(source);tracker.setAllowedClasses(colour);
            MockMotor motor=new MockMotor();
            BallChaseController control=new BallChaseController(tracker,motor,motor,motor,motor,motor);
            long[] time={1_000_000_000L};
            HiveDiagnostics diag=new HiveDiagnostics(source,tracker,motor,motor,motor,motor,motor,false,true,()->time[0]);
            diag.beginRun();control.start();control.update();diag.capture(control,null,null);
            for(int frame=2;frame<=4;frame++) {
                time[0]=2_000_000_000L+(frame-2)*100_000_000L;
                raw[0]=new Result(packet(frame,100,23,colour));
                control.update();diag.capture(control,null,null);
            }
            // Gradual angle/range changes keep the real track inside its normal association gate.
            double[][] approach={{2900,100,12},{3000,100,0},{3800,60,0},{3900,45,0},{4000,30,0}};
            int frame=5;
            for(double[] step:approach) {
                time[0]=(long)(step[0]*1_000_000L);raw[0]=new Result(packet(frame++,step[1],step[2],colour));
                control.update();diag.capture(control,null,null);
            }
            tracker.reset(); // During intake the original target may vanish from the camera.
            time[0]+=100_000_000L;
            raw[0]=new Result(packet(frame,100,0,(colour+1)%3));
            control.update();diag.capture(control,null,null);
            time[0]=5_000_000_000L;diag.endRun();control.abort();diag.stopped("Driver Station STOP");
            Map<String,String> saved=render(diag);
            String ball=names[colour]+" ball";
            check(saved.get("s=1").equals("No "+names[colour].toLowerCase(java.util.Locale.US)+" ball detected, rotate right"),"Search names the requested colour without claiming to see it");
            check(saved.get("s=2").startsWith(ball+" detected, turn right"),"First valid detection immediately names the ball and turn");
            check(saved.get("s=3").equals(ball+" detected, drive toward it"),"Forward row names the actual detected colour");
            check(!saved.toString().contains("candidate")&&!saved.toString().contains("3/3"),"Default timeline has no candidate stage or frame counter");
            check(saved.get("s=4").contains(ball+": stop wheels, run intake (pickup attempt)"),"Intake keeps the approached colour after its camera lock clears");
            tracker.setAllowedClasses((colour+1)%3);
            check(render(diag).equals(saved),"Later colour selection cannot rewrite earlier seconds");
        }
        // With several allowed colours, use the tracker candidate, not the first detector row.
        Result[] raw={new Result(packet(1,100,0,0))};
        LimelightDetectionSource source=new LimelightDetectionSource(()->raw[0]);
        BallTracker tracker=new BallTracker(source);tracker.setAllowedClasses(0,1,2);
        MockMotor motor=new MockMotor();
        BallChaseController control=new BallChaseController(tracker,motor,motor,motor,motor,motor);
        long[] time={1_000_000_000L};
        HiveDiagnostics diag=new HiveDiagnostics(source,tracker,motor,motor,motor,motor,motor,false,true,()->time[0]);
        diag.beginRun();control.start();
        for(int frame=1;frame<=3;frame++) {
            JSONObject mixed=packet(frame,150,0,0);
            mixed.getJSONArray("Detector").put(packet(frame,100,0,2).getJSONArray("Detector").getJSONObject(0));
            raw[0]=new Result(mixed);control.update();diag.capture(control,null,null);time[0]+=300_000_000L;
        }
        diag.endRun();control.abort();diag.stopped("Driver B");
        String actions=render(diag).get("s=1 (partial)");
        check(actions.equals("Blue ball detected, drive toward it"),"Actual chosen blue target wins over the first yellow detector row without a candidate stage");
    }
    static void parserEvidence() throws Exception {
        Result[] raw={new Result(packet(1,100,0).put("pID",0))};
        LimelightDetectionSource source=new LimelightDetectionSource(()->raw[0]);
        source.refresh();
        check(!source.diagnostics().healthy && source.diagnostics().pipeline==0,"Wrong pipeline retained, not reported as unknown");
        JSONObject mixed=packet(2,100,0);
        mixed.getJSONArray("Detector").put(new JSONObject().put("classID",0));
        raw[0]=new Result(mixed);source.refresh();
        check(source.diagnostics().rows==2&&source.diagnostics().parsed==1&&source.diagnostics().rejected==1,"Malformed row counts exclude accepted rows");
        raw[0].age=201;
        check(!source.diagnostics().healthy&&source.diagnostics().ageMs==201,"Diagnostics retain stale frame age rather than sentinel value");
        raw[0]=null;source.refresh();
        check(source.diagnostics().ageMs==-1&&Double.isNaN(source.diagnostics().pipeline),"Disconnected result clears old camera metadata");
    }
    static void unavailableEncoder() {
        LimelightDetectionSource source=new LimelightDetectionSource(()->null);
        BallTracker tracker=new BallTracker(source);
        MockMotor missing=new MockMotor(){ @Override public int getCurrentPosition(){throw new UnsupportedOperationException("no encoder");} };
        HiveDiagnostics diag=new HiveDiagnostics(source,tracker,missing,missing,missing,missing,null,false,true);
        source.refresh();diag.capture(null,"BLOCKED","No camera");next(diag);next(diag);
        check(render(diag).get("leftfront").contains("encoder unavailable"),"Unavailable encoder cannot break diagnostics or authorize motion");
    }
    static void automaticPages() {
        AtomicInteger reads=new AtomicInteger();
        LimelightDetectionSource source=new LimelightDetectionSource(()->{reads.incrementAndGet();return null;});
        BallTracker tracker=new BallTracker(source);
        MockMotor m=new MockMotor();
        long[] time={1_000_000_000L};
        HiveDiagnostics diag=new HiveDiagnostics(source,tracker,m,m,m,m,null,false,true,()->time[0]);
        source.refresh();diag.capture(null,"INIT","Ready: yellow; 1 attempt");
        String[] pages={"SUMMARY","CAMERA","DRIVE","HISTORY","SUMMARY"};
        for(String page:pages) {
            Map<String,String> view=render(diag);
            check(view.get("View").contains(page)&&view.get("View").contains("auto 2s"),"All pages cycle automatically without navigation input");
            check(view.containsKey("Travel since START"),"Travel stays visible on every page");
            time[0]+=2_000_000_000L;
        }
        check(reads.get()==1 && m.setPowerCalls==0,"Automatic cycling never polls camera or writes motors");
        diag.beginRun();
        m.targetPosition=100;
        time[0]+=300_000_000L;
        diag.capture(null,"RUN","Testing encoder movement");
        time[0]+=300_000_000L;
        diag.endRun();
        time[0]+=5_000_000_000L; // Simulated cleanup must not extend the run.
        diag.stopped("Driver Station STOP");
        Map<String,String> frozen=render(diag);
        check(frozen.get("Run").startsWith("0.60s")&&frozen.get("s=1 (partial)").contains("Testing encoder movement"),"Timeline excludes INIT dwell and cleanup delay");
        String log=diag.pollLog(true);
        check(log.contains("fwd=+100")&&log.contains("UNCALIBRATED"),"Logs retain truthful encoder units after the view is simplified");
        for(String page:pages) {
            Map<String,String> view=render(diag);
            check(view.equals(frozen),"Stopped timeline stays fixed instead of cycling through detailed pages");
            m.targetPosition+=100;
            time[0]+=2_000_000_000L;
        }
    }
    static void travelMath() {
        check(Double.isNaN(new RobotCalibration().driveCmPerTick),"Unknown physical travel scale is not guessed");
        DriveTravel travel=new DriveTravel(.1);
        travel.begin();travel.sample(new int[]{1000,1000,1000,1000});
        check(travel.describe().contains("path=0.0cm"),"Nonzero initial encoder counts do not count as travel");
        travel.sample(new int[]{1100,1100,1100,1100});
        check(travel.describe().contains("path=10.0cm fwd=+10.0cm right=+0.0cm"),"Forward distance uses measured cm per encoder tick");
        travel.sample(new int[]{1200,1000,1000,1200});
        check(travel.describe().contains("path=20.0cm fwd=+10.0cm right=+10.0cm"),"Mecanum strafe contributes to the translation path");
        travel.sample(new int[]{1250,950,1050,1150});
        check(travel.describe().contains("path=20.0cm"),"In-place rotation is not reported as translation");
        travel.sample(new int[]{1150,850,950,1050});
        check(travel.describe().contains("path=30.0cm fwd=+0.0cm"),"Returning backwards adds travel even when net forward displacement is zero");
        travel.missing();travel.sample(new int[]{1200,900,1000,1100});
        check(travel.describe().startsWith("INCOMPLETE")&&!travel.describe().contains("cm"),"Missing encoder intervals cannot be presented as a complete cm distance");
        travel.begin();travel.sample(new int[]{0,0,0,0});
        check(!travel.describe().contains("INCOMPLETE")&&travel.describe().contains("path=0.0cm"),"New run resets diagnostic history without resetting hardware");
        travel.begin();travel.sample(new int[]{Integer.MAX_VALUE-5,Integer.MAX_VALUE-5,Integer.MAX_VALUE-5,Integer.MAX_VALUE-5});
        travel.sample(new int[]{Integer.MIN_VALUE+4,Integer.MIN_VALUE+4,Integer.MIN_VALUE+4,Integer.MIN_VALUE+4});
        check(travel.describe().contains("path=1.0cm"),"Encoder rollover does not fabricate a huge distance");
        for(double scale:new double[]{Double.NaN,Double.POSITIVE_INFINITY,0,-1}) {
            DriveTravel unknown=new DriveTravel(scale);unknown.begin();unknown.sample(new int[]{0,0,0,0});unknown.sample(new int[]{100,100,100,100});
            check(unknown.describe().contains("UNCALIBRATED")&&unknown.describe().contains("path=100 ticks"),"Invalid scale keeps truthful encoder units");
        }
    }
}
