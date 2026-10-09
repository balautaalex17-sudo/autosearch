package org.firstinspires.ftc.teamcode.Hardware;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.JavaUtil;

public class DrivetrainHardware {

    //declararea motoarelor de pe sasiu:

    private HardwareMap hardwareMap;

    public DcMotorEx leftfront;

    public DcMotorEx rightfront;

    public DcMotorEx leftback;

    public DcMotorEx rightback;

    public DrivetrainHardware(HardwareMap hardwaremap) {
        //initializarea motoarelor:

        this.hardwareMap = hardwaremap;

        this.leftfront = hardwareMap.get(DcMotorEx.class, "leftfront");
        this.rightfront = hardwareMap.get(DcMotorEx.class, "rightfront");
        this.leftback = hardwareMap.get(DcMotorEx.class, "leftrear");
        this.rightback = hardwareMap.get(DcMotorEx.class, "rightrear");

        // On this robot, the old right-side direction made +left/-right drive forward.
        // Reverse the right motors so opposite side powers command rotation in place.
        leftfront.setDirection(DcMotorSimple.Direction.REVERSE);
        rightfront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftback.setDirection(DcMotorSimple.Direction.REVERSE);
        rightback.setDirection(DcMotorSimple.Direction.REVERSE);

        leftfront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftback.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightfront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightback.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }
    public void setMotorDirection(DcMotorEx motor, DcMotorSimple.Direction dir){
        motor.setDirection(dir);
    }

    //controlul sasiului:

    public void drive(Gamepad gamepad1){
        float forward=-gamepad1.left_stick_y,
                strafe=gamepad1.left_stick_x,
                turn=gamepad1.right_stick_x;
        double slowMultiplier = 1.0 - 0.80 * gamepad1.left_trigger;
        //double denominator = JavaUtil.maxOfList(JavaUtil.createListWith(1,Math.abs(forward) + Math.abs(strafe) + Math.abs(turn)));
        double denominator = Math.max( 1.0, Math.abs(forward) + Math.abs(strafe) + Math.abs(turn) );
        double leftFrontPower = (forward + strafe + turn) / denominator;
        double rightFrontPower = (forward - strafe - turn) / denominator;
        double leftBackPower = (forward - strafe + turn) / denominator;
        double rightBackPower = (forward + strafe - turn) / denominator;
        if(gamepad1.left_trigger_pressed)
        {
            leftFrontPower *= slowMultiplier;
            rightFrontPower *= slowMultiplier;
            leftBackPower *= slowMultiplier;
            rightBackPower *= slowMultiplier;
        }
        leftfront.setPower(leftFrontPower);
        rightfront.setPower(rightFrontPower);
        leftback.setPower(leftBackPower);
        rightback.setPower(rightBackPower);
        /* if(gamepad1.left_trigger>0 && gamepad1.right_trigger>0)
        {
            leftfront.setPower((-forward - strafe + turn) * 0.17/ denominator);
            rightfront.setPower((-forward - (-strafe + turn)) * 0.17/ denominator);
            leftback.setPower((-forward - (-strafe - turn)) * 0.17/ denominator);
            rightback.setPower((-forward + (-strafe - turn)) * 0.17/ denominator);
        }
        else if(gamepad1.left_trigger>0)
        {
            leftfront.setPower((forward + strafe + turn) * 0.17/ denominator);
            rightfront.setPower((forward - (strafe + turn)) * 0.17/ denominator);
            leftback.setPower((forward - (strafe - turn)) * 0.17/ denominator);
            rightback.setPower((forward + (strafe - turn)) * 0.17/ denominator);
        }
        else if(gamepad1.right_trigger>0)
        {
            leftfront.setPower((-forward - strafe + turn) * 1 / denominator);
            rightfront.setPower((-forward - (-strafe + turn)) * 1/ denominator);
            leftback.setPower((-forward - (-strafe - turn)) * 1/ denominator);
            rightback.setPower((-forward + (-strafe - turn)) * 1/ denominator);
        }
        else{
            leftfront.setPower((forward + strafe + turn) * 1 / denominator);
            rightfront.setPower((forward - (strafe + turn)) * 1/ denominator);
            leftback.setPower((forward - (strafe - turn)) * 1/ denominator);
            rightback.setPower((forward + (strafe - turn)) * 1/ denominator);
        }*/
    }
    // Direct automatic commands use the same wheel signs as this FTC 12 drivetrain.
    public void initAutonomous() {
        stop();
        for (DcMotorEx motor : new DcMotorEx[]{leftfront, rightfront, leftback, rightback}) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }
    public void drive(double forward, double strafe, double turn) {
        if (!Double.isFinite(forward) || !Double.isFinite(strafe) || !Double.isFinite(turn)) {
            stop();
            return;
        }
        double denominator = Math.max(1.0, Math.abs(forward) + Math.abs(strafe) + Math.abs(turn));
        leftfront.setPower((forward + strafe + turn) / denominator);
        rightfront.setPower((forward - strafe - turn) / denominator);
        leftback.setPower((forward - strafe + turn) / denominator);
        rightback.setPower((forward + strafe - turn) / denominator);
    }
    public void stop() {
        leftfront.setPower(0);
        rightfront.setPower(0);
        leftback.setPower(0);
        rightback.setPower(0);
    }}



