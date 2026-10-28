import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import org.firstinspires.ftc.robotcore.external.navigation.*;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hive.robot.HiveAuto;
import org.firstinspires.ftc.teamcode.hive.robot.RobotCalibration;
import org.json.JSONArray;
import org.json.JSONObject;
import java.lang.reflect.Proxy;
import java.net.InetAddress;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.HashSet;
import java.util.Set;
import java.util.ArrayList;
import java.util.List;
import org.firstinspires.ftc.teamcode.hive.HiveDiagnostics;
import org.firstinspires.ftc.teamcode.hive.HiveConfig;

/** Runs actual HiveAuto, HiveRobot, camera parser, tracker, chase controller and motor mapping. */
public final class HiveAutoBehaviorTest {
    static int checks;
    enum Scenario { FOLLOW, NO_GAMEPAD, BALL_LOSS, LONG_LOSS, NEAR_TARGET, TIMEOUT, DISCONNECTED, WRONG_PIPELINE, LOSS, STALE, FROZEN, SEARCH_LOSS, SEARCH_STALE, SEARCH_FROZEN, EMPTY, LOW_CONF, WRONG_COLOUR, ABOVE_HORIZON, PINPOINT_MISSING, PINPOINT_NOT_READY, PINPOINT_LOSS, PINPOINT_NAN, PINPOINT_JUMP, PINPOINT_READ_ERROR, INIT_STOP, B, STOP, ERROR }
    static boolean rejectedScene(Scenario s) {
        return s==Scenario.EMPTY || s==Scenario.LOW_CONF || s==Scenario.WRONG_COLOUR || s==Scenario.ABOVE_HORIZON
                || s==Scenario.SEARCH_LOSS || s==Scenario.SEARCH_STALE || s==Scenario.SEARCH_FROZEN;
    }
    static class Result extends LLResult {
        final long age;
        Result(JSONObject json,long age) { super(json); this.age=age; }
        @Override public long getStaleness() { return age; }
    }
    static class Camera extends Limelight3A {
        final Scenario scenario;
        boolean started,stopped;
        int pipeline=-1,pollRate,lastReadIndex=-99;
        Camera(Scenario scenario) { super(null,"disposable-camera",InetAddress.getLoopbackAddress());this.scenario=scenario; }
        @Override public boolean isConnected() {
            return scenario!=Scenario.DISCONNECTED && !(scenario==Scenario.LOSS && LinearOpMode.index>=9)
                    && !(scenario==Scenario.SEARCH_LOSS && LinearOpMode.index>=1);
        }
        @Override public LLResult getLatestResult() {
            check(isConnected() && !stopped,"Only read live camera during hunt");
            int i=LinearOpMode.index;
            lastReadIndex=i;
            if(i>2 && !rejectedScene(scenario))throw new AssertionError("Camera polled after destination should be saved");
            boolean visible=i>=2 && scenario!=Scenario.EMPTY && !(scenario==Scenario.BALL_LOSS && i>=9 && i<13)
                    && !(scenario==Scenario.LONG_LOSS && i>=9);
            try {
                JSONObject raw=new JSONObject().put("pID",scenario==Scenario.WRONG_PIPELINE?0:1)
                        .put("pTYPE","pipe_neuralDetector").put("ts",scenario==Scenario.SEARCH_FROZEN&&i>=0?100:100+i)
                        .put("v",visible?1:0).put("Detector",new JSONArray());
                if(visible) {
                    // Independent projection of a world target. All later camera reads are forbidden.
                    RobotCalibration c=new RobotCalibration();
                    double x=scenario==Scenario.NEAR_TARGET?10:50,y=scenario==Scenario.NEAR_TARGET?0:-20;
                    double z=(c.ballCenterCm-c.cameraHeightCm)/2.54,pitch=Math.toRadians(c.cameraPitchDeg);
                    double cameraForward=x*Math.cos(pitch)-z*Math.sin(pitch);
                    double tx=Math.toDegrees(Math.atan2(-y,cameraForward));
                    double ty=Math.toDegrees(Math.atan2(x*Math.sin(pitch)+z*Math.cos(pitch),cameraForward));
                    if(scenario==Scenario.ABOVE_HORIZON)ty=40;
                    raw.getJSONArray("Detector").put(new JSONObject().put("class",scenario==Scenario.WRONG_COLOUR?"red_nectar":"yellow_pollen")
                            .put("classID",scenario==Scenario.WRONG_COLOUR?1:0).put("conf",scenario==Scenario.LOW_CONF?.49:.50)
                            .put("tx",tx).put("ty",ty).put("ta",2));
                }
                if(scenario==Scenario.SEARCH_FROZEN)raw.put("v",0).put("Detector",new JSONArray());
                return new Result(raw,scenario==Scenario.SEARCH_STALE && i>=1?201:0) {
                    @Override public long getStaleness() {
                        return scenario==Scenario.STALE && LinearOpMode.index>=9?1_000:super.getStaleness();
                    }
                };
            } catch(Exception e) { throw new AssertionError(e); }
        }
        @Override public void setPollRateHz(int rate) { pollRate=rate; }
        @Override public boolean pipelineSwitch(int index) { pipeline=index;return true; }
        @Override public synchronized void start() { started=true; }
        @Override public synchronized void stop() { stopped=true; }
    }
    static class Pinpoint extends GoBildaPinpointDriver {
        final Scenario scenario;
        int resets,updates;
        boolean offsets,resolution,directions;
        Pinpoint(Scenario scenario) {
            super((I2cDeviceSynchSimple)Proxy.newProxyInstance(I2cDeviceSynchSimple.class.getClassLoader(),
                    new Class<?>[]{I2cDeviceSynchSimple.class},(p,m,a)->{
                        if(m.getName().equals("enableWriteCoalescing") || m.getName().equals("setI2cAddress"))return null;
                        throw new AssertionError("Unexpected I2C access: "+m.getName());
                    }),false);
            this.scenario=scenario;
        }
        @Override public void setOffsets(double x,double y,DistanceUnit unit) {
            offsets=x==-7.36 && y==1.276 && unit==DistanceUnit.INCH;
        }
        @Override public void setEncoderResolution(GoBildaOdometryPods pod) {resolution=pod==GoBildaOdometryPods.goBILDA_4_BAR_POD;}
        @Override public void setEncoderDirections(EncoderDirection x,EncoderDirection y) {
            directions=x==EncoderDirection.FORWARD && y==EncoderDirection.REVERSED;
        }
        @Override public void resetPosAndIMU() {check(!LinearOpMode.started,"Pinpoint reset occurs only in INIT");resets++;}
        @Override public void update() {
            updates++;
            if(scenario==Scenario.PINPOINT_READ_ERROR && LinearOpMode.index>=9)throw new IllegalStateException("disposable read failure");
        }
        @Override public DeviceStatus getDeviceStatus() {
            if(scenario==Scenario.PINPOINT_NOT_READY)return DeviceStatus.CALIBRATING;
            if(scenario==Scenario.PINPOINT_LOSS && LinearOpMode.index>=9)return DeviceStatus.FAULT_NO_PODS_DETECTED;
            return DeviceStatus.READY;
        }
        @Override public Pose2D getPosition() {
            int i=LinearOpMode.index;
            double heading=i<=2?0:i==3?Math.toRadians(-10):i==4?Math.toRadians(-20):Math.atan2(-20,50);
            double travel=scenario==Scenario.TIMEOUT?0:Math.max(0,i-5)*1.25;
            double x=travel*Math.cos(heading),y=travel*Math.sin(heading);
            if(scenario==Scenario.PINPOINT_NAN && i>=9)x=Double.NaN;
            if(scenario==Scenario.PINPOINT_JUMP && i>=9)x=100;
            return new Pose2D(DistanceUnit.INCH,x,y,AngleUnit.RADIANS,heading);
        }
    }
    static class Motor {
        double power;
        DcMotorSimple.Direction direction;
        DcMotor.ZeroPowerBehavior brake;
        DcMotor.RunMode mode;
        final DcMotorEx device=(DcMotorEx)Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(),new Class<?>[]{DcMotorEx.class},(p,m,a)->{
            switch(m.getName()) {
                case "setPower": power=(Double)a[0];check(LinearOpMode.started||power==0,"No power in INIT");return null;
                case "getPower":return power;
                case "setDirection":direction=(DcMotorSimple.Direction)a[0];return null;
                case "getDirection":return direction;
                case "setZeroPowerBehavior":brake=(DcMotor.ZeroPowerBehavior)a[0];return null;
                case "setMode":mode=(DcMotor.RunMode)a[0];return null;
                case "getMode":return mode;
                case "getCurrentPosition":return LinearOpMode.index*10;
                default:throw new UnsupportedOperationException(m.getName());
            }
        });
    }
    static void run(Scenario scenario) {
        LinearOpMode.started=false;LinearOpMode.stopBeforeStart=scenario==Scenario.INIT_STOP;LinearOpMode.initLoops=1;
        LinearOpMode.index=-1;LinearOpMode.iterations=scenario==Scenario.STOP?9:160;
        Map<String,Motor> motors=new LinkedHashMap<>();
        for(String name:new String[]{"leftfront","rightfront","leftrear","rightrear","motor_intake"}) motors.put(name,new Motor());
        Camera camera=new Camera(scenario);
        Pinpoint pinpoint=new Pinpoint(scenario);
        List<String> logs=new ArrayList<>();
        boolean[] retained={false};
        HiveAuto auto=new HiveAuto() {
            @Override protected void logDiagnostic(String line) { logs.add(line); }
            @Override protected void retainStoppedTelemetry(HiveDiagnostics diagnostics) {
                for(Motor motor:motors.values())check(motor.power==0,"Saved display is installed only after motor cleanup");
                check(camera.stopped,"Saved display is installed only after camera cleanup");
                retained[0]=true;
            }
        };
        auto.hardwareMap=new HardwareMap(null,null) {
            @Override public <T>T get(Class<? extends T> type,String name) {
                if(type==Limelight3A.class && name.equals("limelight"))return type.cast(camera);
                if(type==GoBildaPinpointDriver.class && name.equals("pinpoint")) {
                    if(scenario==Scenario.PINPOINT_MISSING)throw new IllegalArgumentException("missing pinpoint");
                    return type.cast(pinpoint);
                }
                check(type==DcMotorEx.class && motors.containsKey(name),"Only configured motors, camera and Pinpoint requested");
                return type.cast(motors.get(name).device);
            }
        };
        Map<String,Object> display=new LinkedHashMap<>();
        Set<String> pendingCaptions=new HashSet<>();
        boolean[] observed=new boolean[7]; // waiting, approach, search, final result, prolonged no-camera approach, unused, arrival
        Set<String> pages=new HashSet<>();
        auto.telemetry=(Telemetry)Proxy.newProxyInstance(Telemetry.class.getClassLoader(),new Class<?>[]{Telemetry.class},(p,m,a)->{
            switch(m.getName()) {
                case "addData":
                    check(pendingCaptions.add((String)a[0]),"No conflicting duplicate captions in one telemetry update");
                    display.put((String)a[0],a.length==3?String.format((String)a[1],(Object[])a[2]):a[1]);return null;
                case "addLine":case "setAutoClear":return null;
                case "clearAll":display.clear();pendingCaptions.clear();return null;
                case "update":
                    double lf=motors.get("leftfront").power,rf=motors.get("rightfront").power,intake=motors.get("motor_intake").power;
                    if(!display.containsKey("Stopped")) {
                        check(display.size()<=11,"Live diagnostic pages fit eleven telemetry rows including travel");
                        check(display.containsKey("Travel since START"),"Live encoder travel is visible independently of the selected page");
                    }
                    if(display.containsKey("Wheel power LF/RF/LB/RB")) {
                        String actual=String.format(java.util.Locale.US,"%+.2f / %+.2f / %+.2f / %+.2f | intake=%+.2f",lf,rf,
                                motors.get("leftrear").power,motors.get("rightrear").power,intake);
                        check(actual.equals(display.get("Wheel power LF/RF/LB/RB")),"Displayed power matches current hardware commands");
                    }
                    if(!LinearOpMode.started || display.containsKey("Stopped")) {
                        for(Motor motor:motors.values())check(motor.power==0,"All outputs zero in INIT and after completion");
                    } else {
                        check(intake==0,"Coordinate approach never runs the intake");
                        if(lf==0 && rf==0)observed[0]=true;
                        if(lf>0 && rf>0)observed[1]=true;
                        if(lf==.25 && rf==-.25) {
                            observed[2]=true;
                            check(motors.get("leftrear").power==.25 && motors.get("rightrear").power==-.25,
                                    "Search commands the slower pure clockwise turn on all four wheels");
                        }
                        int i=LinearOpMode.index;
                        if(!rejectedScene(scenario) && scenario!=Scenario.NEAR_TARGET) {
                            if(i==2) check(lf==.08 && rf==-.08,"First accepted frame replaces search with steering toward coordinate target");
                            if(i==5)check(lf>0 && rf>0,"Forward motion starts once target is inside drive angle");
                            if(i==30 && !String.valueOf(display.get("State")).startsWith("DONE")) {
                                check(lf>0 && rf>0 && camera.lastReadIndex==2,"Continue over 250ms and three inches with no further camera read");
                                observed[4]=true;
                            }
                        }
                        if(String.valueOf(display.get("State")).contains("estimated position reached")) {
                            check(lf==0 && rf==0,"Arrival stops all wheels");observed[6]=true;
                        }
                        if(i>2 && !rejectedScene(scenario))check(camera.lastReadIndex==2,"No camera revalidation during approach");
                        if(display.containsKey("Camera") && i>=2 && !rejectedScene(scenario))
                            check(String.valueOf(display.get("Camera")).contains("Acquisition snapshot only"),"Saved camera evidence is not presented as live");
                        for(String name:new String[]{"leftfront","rightfront","leftrear","rightrear"})
                            check(Math.abs(motors.get(name).power)<=.45,"Drive stays within normal autonomous power cap");
                        if(scenario==Scenario.ERROR && LinearOpMode.index==9)throw new IllegalStateException("Disposable telemetry failure");
                    }
                    if(display.containsKey("Stopped")) {
                        observed[3]=true;check(camera.stopped,"Camera closes before final screen");
                        pages.add(String.valueOf(display.get("View")));
                        check(String.valueOf(display.get("View")).contains("full timeline"),"Every completed run shows the simple full timeline");
                        check(!display.containsKey("Travel since START")&&!display.containsKey("Selected target"),"Detailed numbers do not crowd the finished timeline");
                        check(logs.get(logs.size()-1).contains("wheels=+0.00 / +0.00 / +0.00 / +0.00 intake=+0.00"),"Final log records zero outputs after hardware cleanup");
                    }
                    pendingCaptions.clear();
                    return true;
                default:throw new UnsupportedOperationException(m.getName());
            }
        });
        LinearOpMode.nextFrame=op->{
            op.gamepad1.b=scenario==Scenario.B && LinearOpMode.index>=9;
            op.gamepad1.dpad_right=scenario!=Scenario.NO_GAMEPAD && (observed[3] ? LinearOpMode.index%2==0
                    : LinearOpMode.index==8 || LinearOpMode.index==10 || LinearOpMode.index==12);
            if(observed[3])for(Motor motor:motors.values())check(motor.power==0,"No automatic restart after stop");
        };
        boolean failed=false;
        try{auto.runOpMode();}catch(IllegalStateException e){if(!e.getMessage().equals("Disposable telemetry failure"))throw e;failed=true;}
        check(failed==(scenario==Scenario.ERROR),"Expected exception path");
        for(Map.Entry<String,Motor> entry:motors.entrySet()) {
            Motor motor=entry.getValue();
            check(motor.power==0,"Every exit stops drive and intake");
            check(motor.direction==(entry.getKey().startsWith("left")?DcMotorSimple.Direction.REVERSE:DcMotorSimple.Direction.FORWARD),"Working DECODE motor directions retained");
            check(motor.brake==DcMotor.ZeroPowerBehavior.BRAKE && motor.mode==DcMotor.RunMode.RUN_WITHOUT_ENCODER,"Hardware initialized");
        }
        check(camera.started&&camera.stopped&&camera.pipeline==1&&camera.pollRate==100,"Real Hive hardware setup and cleanup");
        if(scenario!=Scenario.PINPOINT_MISSING)check(pinpoint.offsets && pinpoint.resolution && pinpoint.directions
                && pinpoint.resets==1 && pinpoint.updates>0,"Pinpoint uses DECODE settings and one INIT reset");
        check(retained[0],"Every exit retains diagnostics for the SDK stopped screen");
        String reason=String.valueOf(display.get("Stopped"));
        if(scenario!=Scenario.ERROR) {
            check(String.valueOf(display.get("Build")).equals(HiveDiagnostics.BUILD_LABEL),"Installed diagnostic build can be identified");
            String lastLog=logs.get(logs.size()-1);
            check(lastLog.contains("STOP="+reason),"Final log retains actual stop cause");
            check(lastLog.contains("attempts/sensor/failed=") && lastLog.contains("lastTarget="),"Logs retain counts and historical target independently of the selected page");
            check(pages.size()==1,"Finished timeline remains fixed even with D-pad input");
        }
        if(scenario==Scenario.FOLLOW||scenario==Scenario.NO_GAMEPAD||scenario==Scenario.BALL_LOSS||scenario==Scenario.LONG_LOSS
                ||scenario==Scenario.LOSS||scenario==Scenario.STALE||scenario==Scenario.FROZEN) {
            check(observed[2]&&observed[1]&&observed[3],"Search, follow and STOP sequence");
            check(reason.equals("Estimated target reached"),"Saved coordinate arrival ends run without a camera or driver stop");
            check(logs.get(logs.size()-1).contains("attempts/sensor/failed=0/0/0"),"Following never fabricates pickup attempts");
            check(display.keySet().stream().anyMatch(key->key.startsWith("s=1")),"Timeline retains the beginning of the autonomous run");
            check(display.values().stream().anyMatch(value->String.valueOf(value).contains("No yellow ball detected, rotate right")),"Saved timeline retains the initial search");
            check(display.values().stream().anyMatch(value->String.valueOf(value).contains("Yellow ball position saved")),"Saved timeline records committed destination");
            check(observed[4]&&observed[6],"Uninterrupted approach without camera finishes at target");
            check(logs.get(logs.size()-1).contains("SAVED ESTIMATE cls=0"),"Arrival log retains saved target and class");
            if(scenario==Scenario.NO_GAMEPAD)check(String.valueOf(display.get("View")).contains("full timeline"),"Full finished timeline needs no gamepad");
        } else if(scenario==Scenario.TIMEOUT) {
            check(observed[1]&&reason.equals("Hunt time limit reached"),"Whole-run deadline still ends visible-target following");
        } else if(scenario==Scenario.DISCONNECTED || scenario==Scenario.WRONG_PIPELINE
                || scenario==Scenario.PINPOINT_MISSING || scenario==Scenario.PINPOINT_NOT_READY) {
            check(!observed[0]&&!observed[1]&&!observed[2]&&reason.startsWith("Run blocked:"),"Camera gate prevents all automatic motion");
            check("No run started".equals(display.get("Run")),"Blocked start does not fabricate a run timeline");
        } else if(scenario==Scenario.NEAR_TARGET) {
            check(reason.equals("Estimated target reached") && !observed[1],"Ball already at standoff finishes immediately without driving forward");
            check(display.values().stream().anyMatch(value->String.valueOf(value).contains("Yellow ball estimated position reached")),"Immediate arrival still identifies target colour");
        } else if(scenario==Scenario.SEARCH_LOSS || scenario==Scenario.SEARCH_STALE || scenario==Scenario.SEARCH_FROZEN) {
            check(observed[2] && !observed[1] && reason.equals("Camera fault"),"Camera fault before saving a destination stops search");
        } else if(scenario==Scenario.EMPTY||scenario==Scenario.LOW_CONF||scenario==Scenario.WRONG_COLOUR||scenario==Scenario.ABOVE_HORIZON) {
            check(observed[2]&&!observed[1],"Empty/rejected detections search without forward approach");
            check(display.values().stream().anyMatch(value->String.valueOf(value).contains("No yellow ball detected, rotate right")),"Rejected detections retain the search action in the timeline");
            check(logs.get(logs.size()-1).contains("lastTarget=No usable coordinate target"),"Search history cannot report rejected detections as chase targets");
        } else if(scenario==Scenario.PINPOINT_LOSS || scenario==Scenario.PINPOINT_NAN || scenario==Scenario.PINPOINT_JUMP || scenario==Scenario.PINPOINT_READ_ERROR) {
            check(observed[1] && reason.contains("Pinpoint"),"Odometry fault stops actual OpMode after approach");
        } else if(scenario==Scenario.INIT_STOP) {
            check(!observed[0]&&!observed[1]&&!observed[2]&&reason.equals("Stopped before START"),"STOP in INIT never commands motion and retains its reason");
            check("No run started".equals(display.get("Run")),"Time waiting in INIT is excluded from run seconds");
        } else if(scenario==Scenario.B)check(reason.equals("Driver B"),"B stops full hunt");
        else if(scenario==Scenario.STOP)check(reason.equals("Driver Station STOP"),"Driver Station STOP stops full hunt");
        if(scenario==Scenario.ERROR)check(logs.get(logs.size()-1).contains("ERROR: IllegalStateException: Disposable telemetry failure")
                && logs.get(logs.size()-1).contains("wheels=+0.00 / +0.00 / +0.00 / +0.00 intake=+0.00"),"Exception cleanup preserves the error and records zero outputs");
    }
    public static void main(String[]args) {
        double budget=HiveConfig.HUNT_BUDGET_SEC;
        try {
            for(Scenario scenario:Scenario.values()) {
                HiveConfig.HUNT_BUDGET_SEC=scenario==Scenario.TIMEOUT?.12:budget;
                run(scenario);
            }
        } finally {HiveConfig.HUNT_BUDGET_SEC=budget;}
        System.out.println("PASS: "+checks+" full HiveAuto coordinate approach and shutdown checks; no physical robot.");
    }
    static void check(boolean ok,String message){checks++;if(!ok)throw new AssertionError(message);}
}
