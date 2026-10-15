import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.teamcode.Hardware.DrivetrainHardware;
import org.firstinspires.ftc.teamcode.Hardware.ReferenceDrivetrainHardware;

import java.lang.reflect.Proxy;
import java.util.LinkedHashMap;
import java.util.Map;

/** Real FTC interfaces and production drivetrain, with simulated motors and no robot connection. */
public final class DrivetrainVirtualTest {
    private static int checks;

    private static final class Motor {
        double power;
        DcMotorSimple.Direction direction = DcMotorSimple.Direction.FORWARD;
        DcMotor.RunMode mode;
        DcMotor.ZeroPowerBehavior brake;
        final DcMotorEx device = (DcMotorEx) Proxy.newProxyInstance(
                DcMotorEx.class.getClassLoader(), new Class<?>[]{DcMotorEx.class}, (proxy, method, args) -> {
                    switch (method.getName()) {
                        case "setPower": power = (Double) args[0]; return null;
                        case "getPower": return power;
                        case "setDirection": direction = (DcMotorSimple.Direction) args[0]; return null;
                        case "getDirection": return direction;
                        case "setMode": mode = (DcMotor.RunMode) args[0]; return null;
                        case "setZeroPowerBehavior": brake = (DcMotor.ZeroPowerBehavior) args[0]; return null;
                        case "hashCode": return System.identityHashCode(proxy);
                        case "equals": return proxy == args[0];
                        case "toString": return "Virtual motor";
                        default: throw new UnsupportedOperationException(method.getName());
                    }
                });

        // DECODE mounts left and right motors on opposite sides. Reverse direction cancels
        // the left mounting sign, yielding wheel-surface speed positive toward robot front.
        double wheelSpeed(boolean left) {
            double shaftSign = direction == DcMotorSimple.Direction.REVERSE ? -1 : 1;
            return power * shaftSign * (left ? -1 : 1);
        }
    }

    public static void main(String[] args) {
        Map<String, Motor> motors = new LinkedHashMap<>();
        for (String name : new String[]{"leftfront", "rightfront", "leftrear", "rightrear"}) {
            motors.put(name, new Motor());
        }
        HardwareMap map = new HardwareMap(null, null) {
            @Override public <T> T get(Class<? extends T> type, String name) {
                if (!motors.containsKey(name)) throw new AssertionError("Unexpected hardware name: " + name);
                return type.cast(motors.get(name).device);
            }
        };
        DrivetrainHardware drive = new DrivetrainHardware(map);
        ReferenceDrivetrainHardware reference = new ReferenceDrivetrainHardware(map);
        Gamepad pad = new Gamepad();
        java.util.Random random = new java.util.Random(1200);
        for (int i = 0; i < 1000; i++) {
            pad.left_stick_y = random.nextFloat() * 2 - 1;
            pad.left_stick_x = random.nextFloat() * 2 - 1;
            pad.right_stick_x = random.nextFloat() * 2 - 1;
            pad.left_trigger = random.nextFloat();
            pad.left_trigger_pressed = i % 2 == 0;
            reference.drive(pad);
            double[] expected = motors.values().stream().mapToDouble(m -> m.power).toArray();
            drive.drive(pad);
            int wheel = 0;
            for (Motor motor : motors.values()) near(motor.power, expected[wheel++], "manual wheel agrees with actual FTC12 source");
        }
        for (Motor motor : motors.values()) motor.power = 0.6;
        drive.initAutonomous();
        for (Map.Entry<String, Motor> entry : motors.entrySet()) {
            Motor motor = entry.getValue();
            check(motor.power == 0, "initialization stops " + entry.getKey());
            check(motor.mode == DcMotor.RunMode.RUN_WITHOUT_ENCODER, "direct power mode");
            check(motor.brake == DcMotor.ZeroPowerBehavior.BRAKE, "braking enabled");
            check(motor.direction == (entry.getKey().startsWith("left")
                    ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD), "DECODE motor direction");
        }
        verifyMotion(drive, motors, 0.2, 0, 0);
        verifyMotion(drive, motors, 0, 0, 0.2);
        verifyMotion(drive, motors, 0, 0, -0.2);
        verifyMotion(drive, motors, 0, 0.2, 0);
        verifyMotion(drive, motors, 0.2, 0, 0.15);
        verifyMotion(drive, motors, 1, 1, 1);
        drive.stop();
        check(motors.values().stream().allMatch(m -> m.power == 0), "explicit stop removes all power");
        drive.drive(0.2, 0, 0);
        drive.drive(Double.NaN, 0, 0);
        check(motors.values().stream().allMatch(m -> m.power == 0), "invalid command removes all power");
        System.out.println("PASS: " + checks + " drivetrain checks using FTC 12 motor interfaces and corrected production source.");
    }

    private static void verifyMotion(DrivetrainHardware drive, Map<String, Motor> motors,
            double forward, double right, double clockwise) {
        drive.drive(forward, right, clockwise);
        double lf = motors.get("leftfront").wheelSpeed(true);
        double rf = motors.get("rightfront").wheelSpeed(false);
        double lr = motors.get("leftrear").wheelSpeed(true);
        double rr = motors.get("rightrear").wheelSpeed(false);
        double scale = Math.max(1, Math.abs(forward) + Math.abs(right) + Math.abs(clockwise));
        // Independently recover body motion from wheel speeds (ideal mecanum kinematics).
        near((lf + rf + lr + rr) / 4, forward / scale, "body forward");
        near((lf - rf - lr + rr) / 4, right / scale, "body right");
        near((lf - rf + lr - rr) / 4, clockwise / scale, "clockwise body rotation");
        check(motors.values().stream().allMatch(m -> Math.abs(m.power) <= 1), "all powers bounded");
    }

    private static void near(double actual, double expected, String label) {
        check(Math.abs(actual - expected) < 1e-9, label);
    }

    private static void check(boolean ok, String label) {
        if (!ok) throw new AssertionError(label);
        checks++;
    }
}
