import java.lang.reflect.Proxy;
import java.net.InetAddress;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Paths;
import java.util.*;
import org.json.JSONObject;
import org.json.JSONArray;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.*;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Hardware.LimelightGPDetection;
import org.firstinspires.ftc.teamcode.Auto.Auto_BALL_SEARCH;
import org.firstinspires.ftc.teamcode.Auto.ReferenceAutoTest;

/** Production OpMode and camera wrapper, real SDK12 JSON results, disposable camera/lifecycle/motors. */
public final class AutoTestBehaviorTest {
    private static int checks;
    private static class Result extends LLResult {
        final long ageMs;
        final double tx, ty;
        Result(boolean valid, double tx, double ty, long ageMs, int pipeline) throws Exception {
            this(valid, tx, ty, ageMs, pipeline, new double[]{5851,2,1,10,.9,1.05,.8,.2});
        }
        Result(boolean valid, double tx, double ty, long ageMs, int pipeline, double[] packet) throws Exception {
            super(new JSONObject().put("v",valid?1:0).put("pID",pipeline)
                    .put("ta",valid?0.5:0).put("pipelineType","Python")
                    .put("PythonOut",new JSONArray(packet)));
            this.tx=tx; this.ty=ty; this.ageMs=ageMs;
        }
        @Override public long getStaleness(){return ageMs;}
        @Override public double getTx(){return tx;}
        @Override public double getTy(){return ty;}
    }
    private static class Camera extends Limelight3A {
        final LLResult[] frames;
        boolean started, stopped;
        int reads, pipeline=-1;
        Camera(LLResult[] frames){
            super(null,"disposable-camera",InetAddress.getLoopbackAddress());
            this.frames=frames;
        }
        // Every camera operation used by production is replaced; no network calls or polling tasks.
        @Override public boolean pipelineSwitch(int index){pipeline=index; return true;}
        @Override public synchronized void start(){started=true;}
        @Override public synchronized void stop(){stopped=true;}
        @Override public LLResult getLatestResult(){reads++; return frames[LinearOpMode.index];}
    }
    private static class Motor {
        double power;
        DcMotorSimple.Direction direction;
        DcMotor.ZeroPowerBehavior brake;
        // Empirical mounting model: old REVERSE left / FORWARD right directions
        // with +0.15 left / -0.15 right moved this robot forward, per the user.
        // Raw shaft rotation therefore maps to wheel-forward with sign -1 on both sides.
        double wheelForwardSpeed() {
            return power * (direction == DcMotorSimple.Direction.REVERSE ? -1 : 1) * -1;
        }
        DcMotorEx device = (DcMotorEx) Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(),
            new Class<?>[]{DcMotorEx.class}, (p,m,a) -> {
                switch(m.getName()) {
                    case "setPower": power=(Double)a[0]; return null;
                    case "getPower": return power;
                    case "setDirection": direction=(DcMotorSimple.Direction)a[0]; return null;
                    case "getDirection": return direction;
                    case "setZeroPowerBehavior": brake=(DcMotor.ZeroPowerBehavior)a[0]; return null;
                    default: throw new UnsupportedOperationException(m.getName());
                }
            });
    }
    private static List<double[]> run(boolean reference, LLResult[] frames) {
        Camera camera=new Camera(frames);
        LinkedHashMap<String,Motor> motors = new LinkedHashMap<>();
        for(String name:new String[]{"leftfront","rightfront","leftrear","rightrear"}) motors.put(name,new Motor());
        List<double[]> samples = new ArrayList<>();
        LinearOpMode.testMap=new HardwareMap(null,null) {
            @Override public <T>T get(Class<? extends T>type,String name) {
                if(name.equals("limelight"))return type.cast(camera);
                if(!motors.containsKey(name))throw new AssertionError("unexpected hardware "+name);
                return type.cast(motors.get(name).device);
            }
        };
        Map<String,Object> display=new HashMap<>();
        LinearOpMode.testTelemetry=(Telemetry)Proxy.newProxyInstance(Telemetry.class.getClassLoader(),
            new Class<?>[]{Telemetry.class},(p,m,a)->{
                if(m.getName().equals("update")){
                    check(LinearOpMode.started,"START precedes motion loop");
                    samples.add(motors.values().stream().mapToDouble(v->v.power).toArray());
                    if(!reference){
                        boolean usable=LimelightGPDetection.hasTarget(frames[LinearOpMode.index]);
                        check(display.get("Target").equals(usable?"FOUND":"SEARCHING RIGHT"),"target status matches motion");
                        check(display.get("Limelight valid").equals(frames[LinearOpMode.index]!=null && frames[LinearOpMode.index].isValid()),"raw valid flag displayed");
                        near(((Number)display.get("Left power")).doubleValue(),motors.get("leftfront").power,"displayed left command");
                        near(((Number)display.get("Right power")).doubleValue(),motors.get("rightfront").power,"displayed right command");
                        LLResult frame=frames[LinearOpMode.index];
                        check(((Number)display.get("Result age (ms)")).longValue()==(frame==null?-1:frame.getStaleness()),"result age displayed");
                        check(((Number)display.get("Pipeline")).intValue()==(frame==null?-1:frame.getPipelineIndex()),"pipeline displayed");
                        check(display.get("Drive setup").equals("RIGHT MOTORS REVERSED"),"new build identifies direction correction");
                        check(display.get("Detector").equals("yellow_pollen.py v2"),"active finder displayed");
                        check(display.get("Left direction")==motors.get("leftfront").direction,"left direction displayed");
                        check(display.get("Right direction")==motors.get("rightfront").direction,"right direction displayed");
                        near(((Number)display.get("Left rear power")).doubleValue(),motors.get("leftrear").power,"displayed left rear command");
                        near(((Number)display.get("Right rear power")).doubleValue(),motors.get("rightrear").power,"displayed right rear command");
                        // Recover body motion from wheel-forward speeds, including motor directions.
                        double lf=motors.get("leftfront").wheelForwardSpeed();
                        double rf=motors.get("rightfront").wheelForwardSpeed();
                        double lr=motors.get("leftrear").wheelForwardSpeed();
                        double rr=motors.get("rightrear").wheelForwardSpeed();
                        double turn=usable?Math.max(-.4,Math.min(.4,frame.getTx()*.0015)):.45;
                        near((lf+rf+lr+rr)/4,usable?.25:0,"body forward under reported motor mounting");
                        near((lf-rf-lr+rr)/4,0,"no sideways motion under reported motor mounting");
                        near((lf-rf+lr-rr)/4,turn,"clockwise rotation under reported motor mounting");
                    }
                    return true;
                }
                if(m.getName().equals("addData")){display.put((String)a[0],a[1]); return null;}
                throw new UnsupportedOperationException(m.getName());
            });
        LinearOpMode.index=-1; LinearOpMode.iterations=frames.length; LinearOpMode.started=false;
        if(reference)new ReferenceAutoTest().runOpMode(); else new Auto_BALL_SEARCH().runOpMode();
        check(camera.started && camera.pipeline==0,"camera starts on pipeline 0");
        check(camera.stopped,"camera stopped on normal OpMode exit");
        if(!reference)check(camera.reads==frames.length,"exactly one camera read per loop");
        for(Map.Entry<String,Motor> item:motors.entrySet()){
            Motor motor=item.getValue();
            check(motor.power==0,"motor stopped on exit");
            check(motor.brake==DcMotor.ZeroPowerBehavior.BRAKE,"reference braking");
            check(motor.direction==DcMotorSimple.Direction.REVERSE,"directions calibrated from reported straight-forward search");
        }
        return samples;
    }
    public static void main(String[]args) throws Exception {
        Random random=new Random(12009);
        boolean[] valid=new boolean[1008]; double[] tx=new double[1008];
        double[] edges={0,20,-20,1000,-1000,0,0,0};
        for(int i=0;i<valid.length;i++){ valid[i]=i<5 || (i>=8 && random.nextBoolean()); tx[i]=i<8?edges[i]:random.nextDouble()*360-180; }
        LLResult[] frames=new LLResult[valid.length];
        for(int i=0;i<frames.length;i++)frames[i]=new Result(valid[i],tx[i],0,10,0);
        List<double[]> actual=run(false,frames), original=run(true,frames);
        check(actual.size()==valid.length && original.size()==valid.length,"all frames executed");
        for(int i=0;i<valid.length;i++) for(int wheel=0;wheel<4;wheel++){
            double turn=Math.max(-.4,Math.min(.4,tx[i]*.0015));
            double expected=valid[i]?.25+(wheel%2==0?turn:-turn):(wheel%2==0?.45:-.45);
            near(actual.get(i)[wheel],expected,"forward/turn/no-target equation");
            if(valid[i]) near(actual.get(i)[wheel],original.get(i)[wheel],"corrected AutoTest target-following behavior");
            else near(original.get(i)[wheel],0,"original no-target stop deliberately replaced by search");
        }
        for(int i=0;i<valid.length;i++) if(!valid[i]){
            double[] wheels=actual.get(i);
            near((wheels[0]+wheels[1]+wheels[2]+wheels[3])/4,0,"search has no forward motion");
            near((wheels[0]-wheels[1]+wheels[2]-wheels[3])/4,.45,"tank-style search turns clockwise at triple the previous power");
        }
        testUnusableResults();
        testPollenEvidence();
        if(args.length != 1) throw new AssertionError("Pass Python-generated movement fixture JSON");
        testPythonFinderMovement(args[0]);
        testReportedMountingRegression();
        run(false,new LLResult[0]);
        System.out.println("PASS: "+checks+" AutoTest approach / clockwise search checks, including null, stale, wrong-pipeline and malformed results.");
    }
    private static void testReportedMountingRegression() {
        Motor left=new Motor(), right=new Motor();
        left.direction=DcMotorSimple.Direction.REVERSE;
        right.direction=DcMotorSimple.Direction.FORWARD;
        left.power=.15; right.power=-.15;
        near((left.wheelForwardSpeed()+right.wheelForwardSpeed())/2,.15,
                "old directions reproduce the reported forward movement while searching");
        near((left.wheelForwardSpeed()-right.wheelForwardSpeed())/2,0,
                "old directions produce no rotation under reported mounting");
        right.direction=DcMotorSimple.Direction.REVERSE;
        left.power=.45; right.power=-.45;
        near((left.wheelForwardSpeed()+right.wheelForwardSpeed())/2,0,
                "corrected directions remove forward search motion under reported mounting");
        near((left.wheelForwardSpeed()-right.wheelForwardSpeed())/2,.45,
                "corrected directions rotate clockwise at tripled power under reported mounting");
    }
    private static void testPollenEvidence() throws Exception {
        // Old generic valid color results must now trigger search, never forward.
        List<LLResult> rejected = new ArrayList<>();
        rejected.add(new Result(true,0,0,0,0) {
            @Override public double[] getPythonOutput(){return new double[32];}
        });
        double[] good={5851,2,1,10,.9,1.05,.8,.2};
        for(int i=0;i<8;i++) {
            final double[] malformed=good.clone(); malformed[i]=Double.NaN;
            rejected.add(new Result(true,0,0,0,0) {
                @Override public double[] getPythonOutput(){return malformed;}
            });
        }
        for(double[] bad:new double[][]{
                {5850,2,1,10,.9,1.05,.8,.2}, {5851,1,1,10,.9,1.05,.8,.2},
                {5851,2,0,10,.9,1.05,.8,.2}, {5851,2,1,0,.9,1.05,.8,.2},
                {5851,2,1,10,.5,1.05,.8,.2}, {5851,2,1,10,.9,2,.8,.2},
                {5851,2,1,10,.9,1.05,.99,.2}, {5851,2,1,10,.9,1.05,.8,.02},
                {5851,2,1}, {5851,2,1,1.5,.9,1.05,.8,.2}}) {
            rejected.add(new Result(true,0,0,0,0) {
                @Override public double[] getPythonOutput(){return bad;}
            });
        }
        for(LLResult result:rejected) check(!LimelightGPDetection.hasTarget(result),"reject non-pollen/malformed evidence");
        List<double[]> samples=run(false,rejected.toArray(new LLResult[0]));
        for(double[] wheels:samples) {
            near(wheels[0],.45,"rejected pollen evidence searches left forward");
            near(wheels[1],-.45,"rejected pollen evidence searches right backward");
        }
    }
    private static void testPythonFinderMovement(String path) throws Exception {
        JSONArray rows = new JSONArray(new String(Files.readAllBytes(Paths.get(path)), StandardCharsets.UTF_8));
        LLResult[] frames = new LLResult[rows.length()];
        for(int i=0;i<frames.length;i++) {
            JSONObject row=rows.getJSONObject(i);
            JSONArray numbers=row.getJSONArray("packet");
            double[] packet=new double[numbers.length()];
            for(int j=0;j<packet.length;j++) packet[j]=numbers.getDouble(j);
            frames[i]=new Result(row.getBoolean("valid"),row.getDouble("tx"),0,
                    row.getLong("age_ms"),0,packet);
            check(LimelightGPDetection.hasTarget(frames[i])==row.getBoolean("accepted"),
                    "Python pixel result eligibility: "+row.getString("name"));
        }
        List<double[]> samples=run(false,frames);
        for(int i=0;i<frames.length;i++) {
            JSONObject row=rows.getJSONObject(i);
            boolean accepted=row.getBoolean("accepted");
            double turn=accepted?row.getDouble("tx")*.0015:.45;
            for(int wheel=0;wheel<4;wheel++) near(samples.get(i)[wheel],
                    (accepted?.25:0)+(wheel%2==0?turn:-turn),
                    "Python pixels to motor command: "+row.getString("name"));
        }
    }
    private static void testUnusableResults() throws Exception {
        LLResult[] frames={
            null,
            new Result(false,0,0,0,0),
            new Result(true,20,0,0,0),
            new Result(false,0,0,0,0),
            new Result(true,20,0,200,0),
            new Result(true,20,0,201,0),
            new Result(true,20,0,5000,0),
            new Result(true,20,0,-1,0),
            new Result(true,20,0,0,1),
            new Result(true,Double.NaN,0,0,0),
            new Result(true,Double.POSITIVE_INFINITY,0,0,0),
            new Result(true,0,Double.NEGATIVE_INFINITY,0,0),
            new Result(true,-20,0,0,0)
        };
        boolean[] accepted={false,false,true,false,true,false,false,false,false,false,false,false,true};
        List<double[]> samples=run(false,frames);
        for(int i=0;i<frames.length;i++){
            check(LimelightGPDetection.hasTarget(frames[i])==accepted[i],"explicit camera eligibility at frame "+i);
            for(int wheel=0;wheel<4;wheel++){
                double turn=accepted[i]?frames[i].getTx()*.0015:0;
                near(samples.get(i)[wheel],accepted[i]?.25+(wheel%2==0?turn:-turn):(wheel%2==0?.45:-.45),"camera loss/recovery motor command");
            }
        }
    }
    private static void check(boolean value,String message){if(!value)throw new AssertionError(message);checks++;}
    private static void near(double a,double b,String message){check(Math.abs(a-b)<1e-9,message);}
}
