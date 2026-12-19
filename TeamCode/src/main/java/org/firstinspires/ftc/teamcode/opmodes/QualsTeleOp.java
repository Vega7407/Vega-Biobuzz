package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "QualsTeleOp")
public class QualsTeleOp extends OpMode {

    private DcMotorEx frontLeft, backLeft, frontRight, backRight;
    private DcMotorEx intake, outtake, turret;
    private ServoImplEx servoKicker, servoStopper, servoFlowerLeft, servoFlowerRight;

    // --- Outtake (6000 RPM Yellow Jacket: 28 ticks/rev -> max ~2800 TPS) ---
    private static final double OUTTAKE_TARGET_TPS = 1350;
    private static final PIDFCoefficients OUTTAKE_PIDF = new PIDFCoefficients(12.0, 0.0, 0.0, 12.8);

    // --- Intake (1620 RPM Yellow Jacket: 103.8 ticks/rev -> max ~2800 TPS) ---
    private static final double INTAKE_TARGET_TPS = 2600.0;
    private static final PIDFCoefficients INTAKE_PIDF = new PIDFCoefficients(10.0, 0.0, 0.0, 12.5);

    // --- One-Shot Auto-Return Ball Pusher (servoKicker) ---
    private static final double SERVOKICKER_REST = 0.0; // Buffered slightly off 0.41 hard stop
    private static final double SERVOKICKER_MAX = 0.25; // Pushes ball up
    private static final double PUSH_HOLD_SEC = 2; // Time spent at UP before returning to REST
    private static final double SERVOSTOPPED_REST = 0.2;
    private static final double SERVOSTOPPED_MAX = 0.8;

    private static final double SERVOFLOWERLEFT_REST = 0;
    private static final double SERVOFLOWERLEFT_MAX = 0.8;

    private static final double SERVOFLOWERRIGHT_REST = 0;
    private static final double SERVOFLOWERRIGHT_MAX = 0.8;

    private boolean isKickerUp = false;
    private boolean lastXButton = false;

    private boolean isFlowerUp = false;

    private boolean isStopperUp = true;

    private final ElapsedTime pusherTimer = new ElapsedTime();

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        //

        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        backLeft = hardwareMap.get(DcMotorEx.class, "backLeft");
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        backRight = hardwareMap.get(DcMotorEx.class, "backRight");

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        turret = hardwareMap.get(DcMotorEx.class, "turret"); //turns thingy

        servoKicker = hardwareMap.get(ServoImplEx.class, "servoKicker");
        servoStopper = hardwareMap.get(ServoImplEx.class, "servoStopper");
        servoFlowerLeft = hardwareMap.get(ServoImplEx.class, "servoFlowerLeft");
        servoFlowerRight = hardwareMap.get(ServoImplEx.class, "servoFlowerRight");

        // Open-Loop Drivetrain & Turret
        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        frontLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        frontRight.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);

        // Velocity PIDF for Intake & Outtake
        intake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        outtake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        //intake.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, INTAKE_PIDF);

        outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtake.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, OUTTAKE_PIDF);

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Unlock full 500-2500 us PWM range for goBILDA 300° Dual Mode Servo & move to REST
        servoFlowerRight.setDirection(Servo.Direction.REVERSE);
        servoKicker.setPosition(SERVOKICKER_REST);
        servoStopper.setPosition(0.0);
        servoFlowerLeft.setPosition(0.0);
        servoFlowerRight.setPosition(0.0);

        telemetry.addData("Status", "PidDrive Ready (Square = Auto-Feed on servoKicker)");
        telemetry.update();
    }

    @Override
    public void loop() {
        // 1. Open-Loop Mecanum Drive (Strafe Inverted)
        double y = -gamepad1.left_stick_y;
        double x = -gamepad1.left_stick_x; // Inverted strafing only
        double rx = gamepad1.right_stick_x;

        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);
        frontLeft.setPower((y + x + rx) / denominator);
        backLeft.setPower((y - x + rx) / denominator);
        frontRight.setPower((y - x - rx) / denominator);
        backRight.setPower((y + x - rx) / denominator);

        // 2. Intake (Velocity PIDF)
        if (gamepad1.right_trigger > 0.1) {
            intake.setPower(1.0);
        } else if (gamepad1.right_bumper) {
            intake.setPower(-1.0);
        } else {
            intake.setPower(0.0);
        }

        // 3. Outtake (Velocity PIDF)
        if (gamepad1.left_trigger > 0.1) {
            outtake.setVelocity(OUTTAKE_TARGET_TPS);
        } else {
            outtake.setVelocity(0.0);
        }

        // 4. Turret (Direct Open-Loop)
        if (gamepad1.dpad_left) {
            turret.setPower(0.25);
        } else if (gamepad1.dpad_right) {
            turret.setPower(-0.25);
        } else {
            turret.setPower(0.0);
        }

        // 5. One-Shot Ball Pusher on servoKicker (Press Square / X to push up & auto-return)
        if (gamepad1.aWasPressed()) {
            if (isKickerUp) {
                servoKicker.setPosition(SERVOKICKER_MAX);
            } else if (!isKickerUp) {
                servoKicker.setPosition(SERVOKICKER_REST);
            }
            isKickerUp = !isKickerUp;
        }

        if (gamepad1.yWasPressed()) {
            if (isFlowerUp) {
                servoFlowerLeft.setPosition(SERVOFLOWERLEFT_REST);
                servoFlowerRight.setPosition(SERVOFLOWERRIGHT_REST);
            } else if (!isFlowerUp) {
                servoFlowerLeft.setPosition(SERVOFLOWERLEFT_MAX);
                servoFlowerRight.setPosition(SERVOFLOWERRIGHT_MAX);
            }
            isFlowerUp = !isFlowerUp;
        }

        if (gamepad1.xWasPressed()) {
            if (isStopperUp) {
                servoStopper.setPosition(SERVOSTOPPED_REST);
            } else {
                servoStopper.setPosition(SERVOSTOPPED_MAX);
            }
            isStopperUp = !isStopperUp;
        }



        // 6. Telemetry
        telemetry.addData("Outtake TPS (Tgt/Act): ", "%.0f / %.0f", OUTTAKE_TARGET_TPS, outtake.getVelocity());
        telemetry.addData("Intake TPS (Act): ", "%.0f", intake.getVelocity());
        telemetry.addData("Ball Pusher (servoKicker): ", isKickerUp ? "UP (0.60)" : "REST (0.415)");
        telemetry.addData("Servo Kicker Position: ", servoKicker.getPosition());
        telemetry.addData("Servo Stopper Position: ", servoStopper.getPosition());
        telemetry.addData("ServoFlowerLeft Position: ", servoFlowerLeft.getPosition());
        telemetry.addData("ServoFlowerRight Position: ", servoFlowerRight.getPosition());
        telemetry.addData("Front Left: ", frontLeft.getPower());
        telemetry.addData("Front Right: ", frontRight.getPower());
        telemetry.addData("Back Left: ", backLeft.getPower());
        telemetry.addData("Back Right: ", backRight.getPower());

        //telemetry.addData("Servo 3 Position:", servoFlowerLeft.getPosition());
        telemetry.update();
    }
}
