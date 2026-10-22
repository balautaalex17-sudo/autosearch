import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.teamcode.Hardware.DrivetrainHardware;
import org.firstinspires.ftc.teamcode.hive.*;
import org.firstinspires.ftc.teamcode.hive.robot.RobotCalibration;
import org.firstinspires.ftc.teamcode.hive.tests.RobotHarness;
import org.firstinspires.ftc.teamcode.hive.wrapper.MecanumWrangler;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.Map;

/** Command replay against the user's working DECODE TeleOp mapping, not a physical simulation. */
public final class DrivetrainReferenceTest {
    static int checks;
    static void check(boolean ok,String message) { checks++; if(!ok)throw new AssertionError(message); }
    static void near(double actual,double expected,String message) { check(Math.abs(actual-expected)<1e-9,message+": "+actual); }

    // DECODE TeleOp initdrive reverses the left pair; pedroPathing/Constants sets right FORWARD.
    // Compare direction-adjusted shaft commands with that known-working convention.
    static double wheel(HiveAutoBehaviorTest.Motor motor, boolean left) {
        double shaft=motor.power*(motor.direction==DcMotorSimple.Direction.REVERSE?-1:1);
        return shaft*(left?-1:1);
    }
    static void motion(Map<String,HiveAutoBehaviorTest.Motor> motors,double forward,double turn,String message) {
        double lf=wheel(motors.get("leftfront"),true),rf=wheel(motors.get("rightfront"),false);
        double lb=wheel(motors.get("leftrear"),true),rb=wheel(motors.get("rightrear"),false);
        near((lf+rf+lb+rb)/4,forward,message+" forward");
        near((lf-rf+lb-rb)/4,turn,message+" turn");
        near((lf-rf-lb+rb)/4,0,message+" no strafe");
    }
    static void directions(Map<String,HiveAutoBehaviorTest.Motor> motors) {
        for(Map.Entry<String,HiveAutoBehaviorTest.Motor> e:motors.entrySet())
            check(e.getValue().direction==(e.getKey().startsWith("left")?DcMotorSimple.Direction.REVERSE:DcMotorSimple.Direction.FORWARD),
                    e.getKey()+" must match working DECODE TeleOp");
    }
    public static void main(String[] args) {
        com.qualcomm.robotcore.eventloop.opmode.LinearOpMode.started=true;
        new RobotCalibration().apply();
        Map<String,HiveAutoBehaviorTest.Motor> motors=new LinkedHashMap<>();
        for(String name:new String[]{"leftfront","rightfront","leftrear","rightrear"})motors.put(name,new HiveAutoBehaviorTest.Motor());
        DrivetrainHardware drive=new DrivetrainHardware(new HardwareMap(null,null) {
            @Override public <T>T get(Class<? extends T> type,String name) {
                check(type==DcMotorEx.class && motors.containsKey(name),"Only existing drive names used");
                return type.cast(motors.get(name).device);
            }
        });
        drive.initAutonomous();
        directions(motors);
        drive.drive(.25,0,0);motion(motors,.25,0,"Forward command");
        drive.drive(0,0,.08);motion(motors,0,.08,"Photographed turn command");
        drive.stop();motion(motors,0,0,"Shutdown");

        BallChaseController.configureMecanumDirections(drive.leftfront,drive.rightfront,drive.leftback,drive.rightback);
        directions(motors);
        MecanumWrangler.configureMecanumDirections(drive.leftfront,drive.rightfront,drive.leftback,drive.rightback);
        directions(motors);
        RobotHarness.ScriptedSource source=new RobotHarness.ScriptedSource();
        BallTracker tracker=new BallTracker(source);
        tracker.setAllowedClasses(0);
        BallChaseController controller=new BallChaseController(tracker,drive.leftfront,drive.rightfront,drive.leftback,drive.rightback,null);
        controller.start();
        source.feed(java.util.Collections.emptyList());controller.update();
        motion(motors,0,.45,"Empty-scene search");
        for(int i=1;i<=30;i++) {
            // Saved camera page: two class-0 rows, one passing, one below .85; tx=20.8, ty=17, conf=.97.
            source.feed(Arrays.asList(new BallTracker.RawDet(0,20.8,17,.97,2),new BallTracker.RawDet(0,-5,10,.50,2)));
            controller.update();
            if(i<3)motion(motors,0,0,"Confirmation hold "+i);
            else {
                check(controller.getState()==BallChaseController.State.CHASING,"Confirmed target stays in CHASING");
                near(controller.getCommandedForward(),0,"Off-axis target cannot authorize forward");
                motion(motors,0,.08,"Stable photographed target "+i);
                // Extra control iterations reuse the same camera frame and must not create pulses.
                for(int repeat=0;repeat<3;repeat++) { controller.update();motion(motors,0,.08,"Repeated healthy frame"); }
            }
        }
        controller.abort();motion(motors,0,0,"Manual stop after replay");
        // Negative control: the old all-REVERSE mapping turns this exact mix into forward effort.
        drive.rightfront.setDirection(DcMotorSimple.Direction.REVERSE);
        drive.rightback.setDirection(DcMotorSimple.Direction.REVERSE);
        drive.drive(0,0,.08);motion(motors,.08,0,"Old mapping reproduces forward instead of turn");
        drive.stop();
        System.out.println("DrivetrainReferenceTest: "+checks+" checks passed against DECODE command convention; no robot access");
    }
}
