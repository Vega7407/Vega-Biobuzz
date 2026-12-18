package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "RoadRunner Test TeleOp", group = "Test")
public class turrettest extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {
        // Initialize Road Runner 1.0 MecanumDrive
        // Note: If you are using Road Runner 0.5, change MecanumDrive to SampleMecanumDrive
        MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));

        // Initialize the 1620 RPM intake and 6000 RPM outtake motors
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, "intake");
        DcMotorEx outtake = hardwareMap.get(DcMotorEx.class, "outtake");

        // Run without internal encoder PID limits so they hit full free-speed RPM
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Brake mode stops the intake quickly; float mode lets the 6000 RPM outtake coast safely
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Uncomment either line below if a motor spins backward during your test
        // intake.setDirection(DcMotorSimple.Direction.REVERSE);
        // outtake.setDirection(DcMotorSimple.Direction.REVERSE);

        telemetry.addData("Status", "Initialized - Press Play");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // 1. Drivetrain control (Left Stick = Strafe/Forward, Right Stick X = Turn)
            drive.setDrivePowers(new PoseVelocity2d(
                    new Vector2d(
                            -gamepad1.left_stick_y,
                            -gamepad1.left_stick_x
                    ),
                    -gamepad1.right_stick_x
            ));

            // 2. Left Trigger (L2) -> 1620 RPM Intake
            if (gamepad1.left_trigger > 0.1) {
                intake.setPower(1.0);
            } else {
                intake.setPower(0.0);
            }

            // 3. Right Trigger (R2) -> 6000 RPM Outtake
            if (gamepad1.right_trigger > 0.1) {
                outtake.setPower(1.0);
            } else {
                outtake.setPower(0.0);
            }

            // Live telemetry on the Driver Hub to verify PS5 trigger values and motor power
            telemetry.addData("L2 Trigger (Intake)", "%.2f | Power: %.1f", gamepad1.left_trigger, intake.getPower());
            telemetry.addData("R2 Trigger (Outtake)", "%.2f | Power: %.1f", gamepad1.right_trigger, outtake.getPower());
            telemetry.update();
        }
    }
}
