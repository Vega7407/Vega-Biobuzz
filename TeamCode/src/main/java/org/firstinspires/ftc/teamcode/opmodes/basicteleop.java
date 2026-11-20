/*
package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.ControlSystem;
import com.qualcomm.robotcore.hardware.DcMotorImplEx;
import com.qualcomm.robotcore.hardware.PIDCoefficients
import org.firstinspires.ftc.teamcode.MecanumDrive;

@TeleOp(name = "basicteleop, group = "TeleOp")
public class basicteleop extends OpMode {

    // Declare the drive class at the member level
    MecanumDrive drive;
    DcMotorImplEx intakeMotor;
    DcMotorImplEx outtakeMotor;
    CRServoImplEx servo1, servo2;
    ControlSystem controller;
    boolean farOrClose;
    double motorPower;
    boolean servoOn;
    boolean servoDirection;
    double output;
    boolean adjustable;
    public static int target;
    public static PIDCoefficients pidCoefficients = new PIDCoefficients(0.01, 0.01, 0.01);
    public static double kS, kV, kA;


    @Override
    public void init() {
        // Initialize the drive with a starting pose during the init phase
        Pose2d initialPose = new Pose2d(0, 0, 0);
        drive = new MecanumDrive(hardwareMap, initialPose);

        telemetry.addData("Status", "Initialized");
    }

    @Override
    public void loop() {
        // Read gamepad inputs (negate Y because up on the joystick is negative)
        double y = -gamepad1.left_stick_y;  // Forward/Backward
        double x = gamepad1.left_stick_x;   // Strafing left/right
        double rx = gamepad1.right_stick_x; // Turning

        // Pass movement inputs directly to the drive powers
        drive.setDrivePowers(new Pose2d(new Vector2d(y, x), rx));

        // Essential: Update the localization/pose estimator on every single loop cycle
        drive.localizer.update();

        if (gamepad1.a){
            servo1.setPower(1);
        }

        if (gamepad1.b){
            servo2.setPower(1);
        }


        // Send coordinates to the Driver Station
        telemetry.addData("X Position", drive.localizer.getPose().position.x);
        telemetry.addData("Y Position", drive.localizer.getPose().position.y);
        telemetry.addData("Heading (rad)", drive.localizer.getPose().heading.toDouble());
    }
}
 */

