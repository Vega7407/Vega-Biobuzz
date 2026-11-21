package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "Motor Test Drive (RR v1 + PS5)", group = "TeamCode")
public class motorTestDrive extends OpMode {

    private MecanumDrive drive;
    private DcMotor intake;
    private DcMotor outtake;

    @Override
    public void init() {
        drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));

        intake = hardwareMap.get(DcMotor.class, "intake");
        outtake = hardwareMap.get(DcMotor.class, "outtake");

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Flip if either goBILDA motor spins the wrong way
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        outtake.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    @Override
    public void loop() {
        // PS5 sticks
        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double turn = -gamepad1.right_stick_x;

        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(forward, strafe), turn));
        drive.updatePoseEstimate();

        // PS5 Cross = intake in, Circle = reverse
        if (gamepad1.cross) {
            intake.setPower(0.85);
        } else if (gamepad1.circle) {
            intake.setPower(-0.85);
        } else {
            intake.setPower(0);
        }

        // PS5 Square = full outtake, R2 = variable trigger outtake
        if (gamepad1.square) {
            outtake.setPower(1.0);
        } else if (gamepad1.right_trigger > 0.05) {
            outtake.setPower(gamepad1.right_trigger);
        } else {
            outtake.setPower(0);
        }
    }
}