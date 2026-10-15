import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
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

/** Runs actual HiveAuto, HiveRobot, camera parser, tracker, chase controller and motor mapping. */
public final class HiveAutoBehaviorTest {
    static int checks;
    enum Scenario { COLLECT, DISCONNECTED, WRONG_PIPELINE, LOSS, STALE, B, STOP, ERROR }
    static class Result extends LLResult {
        final long age;
        Result(JSONObject json,long age) { super(json); this.age=age; }
        @Override public long getStaleness() { return age; }
    }
    static class Camera extends Limelight3A {
        final Scenario scenario;
        boolean started,stopped;
        int pipeline=-1,pollRate;
        Camera(Scenario scenario) { super(null,"disposable-camera",InetAddress.getLoopbackAddress());this.scenario=scenario; }
        @Override public boolean isConnected() {
            return scenario!=Scenario.DISCONNECTED && !(scenario==Scenario.LOSS && LinearOpMode.index>=9);
        }
        @Override public LLResult getLatestResult() {
            check(isConnected() && !stopped,"Only read live camera during hunt");
            int i=LinearOpMode.index;
            try {
                JSONObject raw=new JSONObject().put("pID",scenario==Scenario.WRONG_PIPELINE?0:1)
                        .put("pTYPE","pipe_neuralDetector").put("ts",100+i)
                        .put("v",i>=2?1:0).put("Detector",new JSONArray());
                if(i>=2) {
                    double tx=i<5?20:i<8?10:0;
                    double distanceCm=i<5?100:i<8?80:i<11?60:i<14?45:30;
                    // Synthetic observations consistent with the production temporary profile.
                    RobotCalibration c=new RobotCalibration();
                    double ty=c.cameraPitchDeg-Math.toDegrees(Math.atan((c.cameraHeightCm-c.ballCenterCm)/distanceCm));
                    raw.getJSONArray("Detector").put(new JSONObject().put("class","yellow_pollen")
                            .put("classID",0).put("conf",.95).put("tx",tx).put("ty",ty).put("ta",2));
                }
                return new Result(raw,scenario==Scenario.STALE && i>=9?201:0);
            } catch(Exception e) { throw new AssertionError(e); }
        }
        @Override public void setPollRateHz(int rate) { pollRate=rate; }
        @Override public boolean pipelineSwitch(int index) { pipeline=index;return true; }
        @Override public synchronized void start() { started=true; }
        @Override public synchronized void stop() { stopped=true; }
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
                case "setZeroPowerBehavior":brake=(DcMotor.ZeroPowerBehavior)a[0];return null;
                case "setMode":mode=(DcMotor.RunMode)a[0];return null;
                default:throw new UnsupportedOperationException(m.getName());
            }
        });
    }
    static void run(Scenario scenario) {
        LinearOpMode.started=false;LinearOpMode.stopBeforeStart=false;LinearOpMode.initLoops=1;
        LinearOpMode.index=-1;LinearOpMode.iterations=scenario==Scenario.STOP?9:160;
        Map<String,Motor> motors=new LinkedHashMap<>();
        for(String name:new String[]{"leftfront","rightfront","leftrear","rightrear","motor_intake"}) motors.put(name,new Motor());
        Camera camera=new Camera(scenario);
        HiveAuto auto=new HiveAuto();
        auto.hardwareMap=new HardwareMap(null,null) {
            @Override public <T>T get(Class<? extends T> type,String name) {
                if(type==Limelight3A.class && name.equals("limelight"))return type.cast(camera);
                check(type==DcMotorEx.class && motors.containsKey(name),"Only configured drive/intake motors and camera requested");
                return type.cast(motors.get(name).device);
            }
        };
        Map<String,Object> display=new LinkedHashMap<>();
        boolean[] observed=new boolean[4]; // searching, approach with intake, stopped pickup dwell, final result
        auto.telemetry=(Telemetry)Proxy.newProxyInstance(Telemetry.class.getClassLoader(),new Class<?>[]{Telemetry.class},(p,m,a)->{
            switch(m.getName()) {
                case "addData":display.put((String)a[0],a.length==3?String.format((String)a[1],(Object[])a[2]):a[1]);return null;
                case "addLine":case "setAutoClear":return null;
                case "clearAll":display.clear();return null;
                case "update":
                    double lf=motors.get("leftfront").power,rf=motors.get("rightfront").power,intake=motors.get("motor_intake").power;
                    if(!LinearOpMode.started || display.containsKey("Stopped")) {
                        for(Motor motor:motors.values())check(motor.power==0,"All outputs zero in INIT and after completion");
                    } else {
                        if(lf==.45 && rf==-.45)observed[0]=true;
                        if(lf>0 && rf>0 && intake==1)observed[1]=true;
                        if(lf==0 && rf==0 && intake==1)observed[2]=true;
                        for(String name:new String[]{"leftfront","rightfront","leftrear","rightrear"})
                            check(Math.abs(motors.get(name).power)<=.45,"Drive stays within normal autonomous power cap");
                        if(scenario==Scenario.ERROR && LinearOpMode.index==9)throw new IllegalStateException("Disposable telemetry failure");
                    }
                    if(display.containsKey("Stopped")) {observed[3]=true;check(camera.stopped,"Camera closes before final screen");}
                    return true;
                default:throw new UnsupportedOperationException(m.getName());
            }
        });
        LinearOpMode.nextFrame=op->{
            op.gamepad1.b=scenario==Scenario.B && LinearOpMode.index>=9;
            if(observed[3])for(Motor motor:motors.values())check(motor.power==0,"No automatic restart after stop");
        };
        boolean failed=false;
        try{auto.runOpMode();}catch(IllegalStateException e){if(!e.getMessage().equals("Disposable telemetry failure"))throw e;failed=true;}
        check(failed==(scenario==Scenario.ERROR),"Expected exception path");
        for(Map.Entry<String,Motor> entry:motors.entrySet()) {
            Motor motor=entry.getValue();
            check(motor.power==0,"Every exit stops drive and intake");
            check(motor.direction==(entry.getKey().equals("motor_intake")?DcMotorSimple.Direction.FORWARD:DcMotorSimple.Direction.REVERSE),"Current hardware directions retained");
            check(motor.brake==DcMotor.ZeroPowerBehavior.BRAKE && motor.mode==DcMotor.RunMode.RUN_WITHOUT_ENCODER,"Hardware initialized");
        }
        check(camera.started&&camera.stopped&&camera.pipeline==1&&camera.pollRate==100,"Real Hive hardware setup and cleanup");
        String reason=String.valueOf(display.get("Stopped"));
        if(scenario==Scenario.COLLECT) {
            check(observed[0]&&observed[1]&&observed[2]&&observed[3],"Full search, approach, intake dwell and completion sequence");
            check(reason.equals("Pickup attempt goal reached"),"Pickup attempt completes, not a three-second rotation");
            check(String.valueOf(display.get("chase")).contains("completed attempts=1/1"),"Requested attempt goal reported");
            check(((Number)display.get("sensor-confirmed pickups")).intValue()==0,"No fabricated sensor-confirmed pickup");
        } else if(scenario==Scenario.DISCONNECTED || scenario==Scenario.WRONG_PIPELINE) {
            check(!observed[0]&&!observed[1]&&!observed[2]&&reason.startsWith("Run blocked:"),"Camera gate prevents all automatic motion");
        } else if(scenario==Scenario.LOSS || scenario==Scenario.STALE) {
            check(observed[1]&&reason.equals("Camera fault"),"Camera fault during approach stops full hunt");
        } else if(scenario==Scenario.B)check(reason.equals("Driver B"),"B stops full hunt");
        else if(scenario==Scenario.STOP)check(reason.equals("Driver Station STOP"),"Driver Station STOP stops full hunt");
    }
    public static void main(String[]args) {
        for(Scenario scenario:Scenario.values())run(scenario);
        System.out.println("PASS: "+checks+" full HiveAuto search/approach/intake and shutdown checks; no physical robot.");
    }
    static void check(boolean ok,String message){checks++;if(!ok)throw new AssertionError(message);}
}
