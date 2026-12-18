package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "PIDtest")
public class PIDtest extends OpMode {

    private DcMotorEx frontLeft, backLeft, frontRight, backRight;
    private DcMotorEx intake, outtake, turret;
    private ServoImplEx servo1, servo2; //servo3, servo4;

    // --- Outtake (6000 RPM Yellow Jacket: 28 ticks/rev -> max ~2800 TPS) ---
    private static final double OUTTAKE_TARGET_TPS = 1764.0;
    private static final PIDFCoefficients OUTTAKE_PIDF = new PIDFCoefficients(12.0, 0.0, 0.0, 12.8);

    // --- Intake (1620 RPM Yellow Jacket: 103.8 ticks/rev -> max ~2800 TPS) ---
    private static final double INTAKE_TARGET_TPS = 2600.0;
    private static final PIDFCoefficients INTAKE_PIDF = new PIDFCoefficients(10.0, 0.0, 0.0, 12.5);

    // --- One-Shot Auto-Return Ball Pusher (servo1) ---
    private static final double SERVO1_REST = 0.41; // Buffered slightly off 0.41 hard stop
    private static final double SERVO1_MAX  = 0.6; // Pushes ball up
    private static final double PUSH_HOLD_SEC = 2; // Time spent at UP before returning to REST

    //private static final double SERVO2_REST = 0.5;
    //private static final double SERVO2_MAX  = 1.5;

    //private static final double SERVO3_REST = 0;
    //private static final double SERVO3_MAX  = 1;

    //private static final double SERVO4_REST = 0;
    //private static final double SERVO4_MAX  = 1;

    private boolean isKickerUp = false;
    private boolean lastXButton = false;

    private boolean isFlowerUp = true;

    private boolean isStopperUp = true;

    private final ElapsedTime pusherTimer = new ElapsedTime();

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        backLeft = hardwareMap.get(DcMotorEx.class, "backLeft");
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        backRight = hardwareMap.get(DcMotorEx.class, "backRight");

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        turret = hardwareMap.get(DcMotorEx.class, "turret");

        servo1 = hardwareMap.get(ServoImplEx.class, "servo1");
        servo2 = hardwareMap.get(ServoImplEx.class, "servo2");
        //servo3 = hardwareMap.get(ServoImplEx.class, "servo3");
        //servo4 = hardwareMap.get(ServoImplEx.class, "servo4");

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
        servo1.setPwmRange(new PwmControl.PwmRange(500, 2500));
        servo1.setPosition(SERVO1_REST);
        servo2.setPosition(0.0);

        telemetry.addData("Status", "PidDrive Ready (Square = Auto-Feed on servo1)");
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
            turret.setPower(0.35);
        } else if (gamepad1.dpad_right) {
            turret.setPower(-0.35);
        } else {
            turret.setPower(0.0);
        }

        // 5. One-Shot Ball Pusher on servo1 (Press Square / X to push up & auto-return)
        boolean xPressed = gamepad1.x && !lastXButton;
        lastXButton = gamepad1.b;

        if (xPressed && !isKickerUp) {
            servo1.setPosition(SERVO1_MAX);
            isKickerUp = true;
            pusherTimer.reset();
        }

        if (isKickerUp && pusherTimer.seconds() > PUSH_HOLD_SEC) {
            servo1.setPosition(SERVO1_REST);
            isKickerUp = false;
        }
        /*
        boolean circlePressed = gamepad1.circle;

        if (circlePressed && isFlowerUp) {
            servo3.setPosition(SERVO3_REST);
            servo4.setPosition(SERVO4_REST);
        }

        if (circlePressed && !isFlowerUp) {
            servo3.setPosition(SERVO3_MAX);
            servo4.setPosition(SERVO4_MAX);
        }

        boolean squarePressed = gamepad1.a;

        if (squarePressed && isStopperUp) {
            servo2.setPosition(SERVO2_REST);
        }

        if (squarePressed && !isStopperUp) {
            servo2.setPosition(SERVO2_MAX);
        }
        */


        // 6. Telemetry
        telemetry.addData("Outtake TPS (Tgt/Act)", "%.0f / %.0f", OUTTAKE_TARGET_TPS, outtake.getVelocity());
        telemetry.addData("Intake TPS (Act)", "%.0f", intake.getVelocity());
        telemetry.addData("Ball Pusher (servo1)", isKickerUp ? "UP (0.60)" : "REST (0.415)");
        telemetry.update();
    }
}
