/*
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
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.MecanumDrive;

@Autonomous(name = "faast", group = "Competition")
public class faast extends LinearOpMode {

    @Override
    public void runOpMode() {
        DcMotor frontLeft = hardwareMap.get(DcMotor.class,"frontLeft");
        DcMotor backLeft = hardwareMap.get(DcMotor.class,"backLeft");
        DcMotor backRight = hardwareMap.get(DcMotor.class,"backRight");
        DcMotor frontRight = hardwareMap.get(DcMotor.class,"frontRight");

        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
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
*/

