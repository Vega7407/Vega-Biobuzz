package org.firstinspires.ftc.teamcode.opmodes;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.teamcode.MecanumDrive;

@Autonomous(name = "QualsAuton (2-Wheel Odo)", group = "Competition")
public class QualsAuton extends LinearOpMode {

    // Adjust to your field coordinates (inches) and heading (radians)
    private static final Pose2d START_POSE = new Pose2d(-36.0, -60.0, Math.toRadians(90.0));
    private static final Vector2d SCORE_POINT = new Vector2d(-36.0, -24.0);
    private static final double SCORE_HEADING = Math.toRadians(90.0);
    private static final Pose2d PARK_POSE = new Pose2d(-58.0, -12.0, Math.toRadians(180.0));

    // Match QualsTeleOp constants
    private static final double OUTTAKE_TARGET_TPS = 1350.0;
    private static final PIDFCoefficients OUTTAKE_PIDF = new PIDFCoefficients(12.0, 0.0, 0.0, 12.8);

    private static final double SERVOKICKER_REST = 0.0;
    private static final double SERVOKICKER_MAX = 0.25;
    private static final double PUSH_HOLD_SEC = 2.0;

    private static final double SERVOSTOPPER_REST = 0.2;
    private static final double SERVOSTOPPER_MAX = 0.8;

    private static final double SERVOFLOWER_REST = 0.0;
    private static final double SERVOFLOWER_MAX = 0.8;

    @Override
    public void runOpMode() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // Match your physical Control Hub mounting orientation before running auto
        IMU imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                )
        ));
        imu.resetYaw();

        // MecanumDrive uses TwoDeadWheelLocalizer ("par", "perp") + IMU heading
        MecanumDrive drive = new MecanumDrive(hardwareMap, START_POSE);

        DcMotorEx outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        outtake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtake.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, OUTTAKE_PIDF);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        ServoImplEx servoKicker = hardwareMap.get(ServoImplEx.class, "servoKicker");
        ServoImplEx servoStopper = hardwareMap.get(ServoImplEx.class, "servoStopper");
        ServoImplEx servoFlowerLeft = hardwareMap.get(ServoImplEx.class, "servoFlowerLeft");
        ServoImplEx servoFlowerRight = hardwareMap.get(ServoImplEx.class, "servoFlowerRight");
        servoFlowerRight.setDirection(Servo.Direction.REVERSE);

        servoKicker.setPosition(SERVOKICKER_REST);
        servoStopper.setPosition(SERVOSTOPPER_MAX);
        servoFlowerLeft.setPosition(SERVOFLOWER_REST);
        servoFlowerRight.setPosition(SERVOFLOWER_REST);

        Action driveToScore = drive.actionBuilder(START_POSE)
                .splineTo(SCORE_POINT, SCORE_HEADING)
                .build();

        Action driveToPark = drive.actionBuilder(new Pose2d(SCORE_POINT.x, SCORE_POINT.y, SCORE_HEADING))
                .splineToLinearHeading(PARK_POSE, Math.toRadians(180.0))
                .build();

        Action spinUpOuttake = setVelocityAction(outtake, OUTTAKE_TARGET_TPS);
        Action stopOuttake = setVelocityAction(outtake, 0.0);

        Action intakeOn = packet -> {
            intake.setVelocity(1500); // Ticks/sec for 1620 RPM motor
            return false;
        };

        Action intakeOff = packet -> {
            intake.setVelocity(0);
            return false;
        };

        Action tipAndFeedSequence = new SequentialAction(
                setServoOnce(servoStopper, SERVOSTOPPER_REST),
                setServoOnce(servoKicker, SERVOKICKER_MAX),
                new SleepAction(PUSH_HOLD_SEC),
                setServoOnce(servoKicker, SERVOKICKER_REST),
                setServoOnce(servoStopper, SERVOSTOPPER_MAX)
        );

        Action autonRoutine = new SequentialAction(
                new ParallelAction(
                        driveToScore,
                        spinUpOuttake,
                        intakeOn
                ),
                tipAndFeedSequence,
                new ParallelAction(
                        driveToPark,
                        stopOuttake,
                        intakeOff
                )
        );

        telemetry.addData("Status", "QualsAuton Ready (RR 1.0 + 2-Wheel Odo)");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        Actions.runBlocking(autonRoutine);

        outtake.setVelocity(0.0);
        telemetry.addData("Status", "Auton Complete");
        telemetry.update();
    }

    private Action setVelocityAction(DcMotorEx motor, double targetTps) {
        return new Action() {
            private boolean applied = false;

            @Override
            public boolean run(@NonNull TelemetryPacket packet) {
                if (!applied) {
                    motor.setVelocity(targetTps);
                    applied = true;
                }
                packet.put("targetTps", targetTps);
                packet.put("actualTps", motor.getVelocity());
                return false;
            }
        };
    }

    private Action setServoOnce(Servo servo, double position) {
        return new Action() {
            private boolean applied = false;

            @Override
            public boolean run(@NonNull TelemetryPacket packet) {
                if (!applied) {
                    servo.setPosition(position);
                    applied = true;
                }
                packet.put("servoTarget", position);
                return false;
            }
        };
    }
}