package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "simpleTestDrive")
public class simpleTestDrive extends OpMode {

    private DcMotorEx frontLeft, backLeft, frontRight, backRight;
    private DcMotorEx intake, outtake, turret;
    private Servo servo1;
    private Servo servo2;
    //private Servo servo3;

    @Override
    public void init() {
        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        backLeft = hardwareMap.get(DcMotorEx.class, "backLeft");
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        backRight = hardwareMap.get(DcMotorEx.class, "backRight");

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        turret = hardwareMap.get(DcMotorEx.class, "turret");

        servo1 = hardwareMap.get(Servo.class, "servo1");
        servo2 = hardwareMap.get(Servo.class, "servo2");

        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        //brake
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        servo1.setPosition(0.0);

        servo2.setPosition(0.0);

        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    @Override
    public void loop() {
        double y = -gamepad1.left_stick_y; // Negated: pushing stick UP is now positive (forward)
        double x = gamepad1.left_stick_x;   // Pushing stick RIGHT is positive
        double rx = gamepad1.right_stick_x; // Pushing stick RIGHT is positive (clockwise)

        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);
        frontLeft.setPower((y + x + rx) / denominator);
        backLeft.setPower((y - x + rx) / denominator);
        frontRight.setPower((y - x - rx) / denominator);
        backRight.setPower((y + x - rx) / denominator);

        //intake
        if (gamepad1.right_trigger > 0.1) {
            intake.setPower(1.0);
        } else if (gamepad1.right_bumper) {
            intake.setPower(-1.0);
        } else {
            intake.setPower(0.0);
        }

        //outtake
        if (gamepad1.left_trigger > 0.1) {
            outtake.setPower(0.63);
        } else {
            outtake.setPower(0.0);
        }

        //turret
        if (gamepad1.dpad_left) {
            turret.setPower(0.35);
        } else if (gamepad1.dpad_right) {
            turret.setPower(-0.35);
        } else {
            turret.setPower(0.0);
        }

        if (gamepad1.y) {
            servo1.setPosition(0.5);
        } else if (gamepad1.b) {
            servo1.setPosition(0.0);
        }

        if (gamepad1.x) {
            servo2.setPosition(0.5);
        } else if (gamepad1.b) {
            servo2.setPosition(0.0);
        }

        //if (gamepad1.dpad_down) {
            //servo3.setPosition(0.5);
        //}

        telemetry.addData("Drive FL/BL/FR/BR", "%.2f / %.2f / %.2f / %.2f",
                frontLeft.getPower(), backLeft.getPower(), frontRight.getPower(), backRight.getPower());
        telemetry.update();
    }
}
