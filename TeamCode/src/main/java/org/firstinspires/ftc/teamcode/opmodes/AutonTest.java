package org.firstinspires.ftc.teamcode.opmodes;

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
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.MecanumDrive;

@Autonomous(name = "AutonTest", group = "Competition")
public class AutonTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        // 1. Enable Bulk Reads for fast loop times (odometry + IMU + encoders)
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // 2. Define Starting Pose (x, y in inches, heading in radians)
        Pose2d startPose = new Pose2d(-36.0, -60.0, Math.toRadians(90));
        MecanumDrive drive = new MecanumDrive(hardwareMap, startPose);

        // 3. Hardware Initialization
        IMU imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
        )));
        imu.resetYaw();

        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, "intake");
        DcMotorEx outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        DcMotorEx turret = hardwareMap.get(DcMotorEx.class, "turret");
        Servo feederServo = hardwareMap.get(Servo.class, "feeder");

        // 4. Define Reusable Mechanism Actions
        Action spinUpOuttake = packet -> {
            outtake.setVelocity(4500); // Ticks/sec for 6000 RPM motor
            return false;
        };

        Action stopOuttake = packet -> {
            outtake.setVelocity(0);
            return false;
        };

        Action intakeOn = packet -> {
            intake.setVelocity(1500); // Ticks/sec for 1620 RPM motor
            return false;
        };

        Action intakeOff = packet -> {
            intake.setVelocity(0);
            return false;
        };

        Action aimTurretGoal1 = packet -> {
            // Replace with your turret encoder target or Limelight aim helper
            turret.setTargetPosition(120);
            turret.setMode(DcMotorEx.RunMode.RUN_TO_POSITION);
            turret.setPower(0.6);
            return Math.abs(turret.getCurrentPosition() - 120) > 10; // True while moving
        };

        Action aimTurretGoal2 = packet -> {
            turret.setTargetPosition(-120);
            turret.setMode(DcMotorEx.RunMode.RUN_TO_POSITION);
            turret.setPower(0.6);
            return Math.abs(turret.getCurrentPosition() - (-120)) > 10;
        };

        Action firePayload = new SequentialAction(
                packet -> { feederServo.setPosition(0.8); return false; }, // Push ball/nectar into flywheel
                new SleepAction(0.45),
                packet -> { feederServo.setPosition(0.2); return false; }  // Retract feeder
        );

        // 5. Build Full Multi-Cycle Sequence
        Pose2d shootPose1 = new Pose2d(-36.0, -36.0, Math.toRadians(90));
        Pose2d collectPose1 = new Pose2d(-12.0, -18.0, Math.toRadians(45));
        Pose2d shootPose2 = new Pose2d(36.0, -36.0, Math.toRadians(90)); // Other side
        Pose2d collectPose2 = new Pose2d(12.0, -18.0, Math.toRadians(135));
        Pose2d parkPose = new Pose2d(48.0, -12.0, Math.toRadians(0));

        Action fullAuto = new SequentialAction(
                // --- STEP 1: Start -> Aim & Fire Preload ---
                new ParallelAction(
                        drive.actionBuilder(startPose)
                                .lineToY(shootPose1.position.y)
                                .build(),
                        spinUpOuttake,
                        aimTurretGoal1
                ),
                firePayload,

                // --- STEP 2: Collect Balls / Nectar (Cycle 1) ---
                new ParallelAction(
                        intakeOn,
                        drive.actionBuilder(shootPose1)
                                .strafeToLinearHeading(collectPose1.position, collectPose1.heading)
                                .build()
                ),
                new SleepAction(0.35), // Brief pause to finish intaking

                // --- STEP 3: Drive to Other Side & Tip Again ---
                new ParallelAction(
                        intakeOff,
                        spinUpOuttake,
                        aimTurretGoal2,
                        drive.actionBuilder(collectPose1)
                                .splineToLinearHeading(shootPose2, Math.toRadians(0))
                                .build()
                ),
                firePayload,

                // --- STEP 4: Collect Again (Cycle 2) & Fire ---
                new ParallelAction(
                        intakeOn,
                        drive.actionBuilder(shootPose2)
                                .strafeToLinearHeading(collectPose2.position, collectPose2.heading)
                                .build()
                ),
                new SleepAction(0.35),
                new ParallelAction(
                        intakeOff,
                        aimTurretGoal2,
                        drive.actionBuilder(collectPose2)
                                .strafeToLinearHeading(shootPose2.position, shootPose2.heading)
                                .build()
                ),
                firePayload,

                // --- STEP 5: Park ---
                stopOuttake,
                drive.actionBuilder(shootPose2)
                        .strafeToLinearHeading(parkPose.position, parkPose.heading)
                        .build()
        );

        waitForStart();
        if (isStopRequested()) return;

        // Run the entire routine
        Actions.runBlocking(fullAuto);
    }
}
