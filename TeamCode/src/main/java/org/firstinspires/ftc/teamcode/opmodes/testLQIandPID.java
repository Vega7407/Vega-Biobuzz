package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.MecanumLQIController;

@TeleOp(name = "LQI Mecanum + PIDF Mechanisms")
public class testLQIandPID extends OpMode {

    private MecanumDrive drive;
    private MecanumLQIController lqi;

    private DcMotorEx intake;
    private DcMotorEx outtake;

    // PIDF gains for 1620 RPM Intake and 6000 RPM Outtake
    private static final double INTAKE_P = 1.2, INTAKE_I = 0.0, INTAKE_D = 0.0, INTAKE_F = 11.7;
    private static final double OUTTAKE_P = 2.5, OUTTAKE_I = 0.0, OUTTAKE_D = 0.1, OUTTAKE_F = 11.7;

    private static final double INTAKE_TARGET_TPS = 2500.0;
    private static final double OUTTAKE_TARGET_TPS = 1764.0;

    // Example field target pose (x = 24 in, y = 12 in, heading = 0 rad)
    private Pose2d targetScoringPose = new Pose2d(24.0, 12.0, 0.0);
    private boolean wasAutoAligning = false;

    @Override
    public void init() {
        drive = new MecanumDrive(hardwareMap, new Pose2d(0.0, 0.0, 0.0));
        lqi = new MecanumLQIController();

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        outtake = hardwareMap.get(DcMotorEx.class, "outtake");

        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        intake.setVelocityPIDFCoefficients(INTAKE_P, INTAKE_I, INTAKE_D, INTAKE_F);
        outtake.setVelocityPIDFCoefficients(OUTTAKE_P, OUTTAKE_I, OUTTAKE_D, OUTTAKE_F);
    }

    @Override
    public void loop() {
        // 1. Update odometry pose & velocity estimate
        PoseVelocity2d currentVel = drive.updatePoseEstimate();
        Pose2d currentPose = drive.localizer.getPose();

        // 2. Drivetrain Control: Hold Cross (A) for LQI Auto-Pose, otherwise manual stick drive
        if (gamepad1.cross) {
            if (!wasAutoAligning) {
                lqi.reset();
                wasAutoAligning = true;
            }
            PoseVelocity2d lqiCmd = lqi.update(currentPose, currentVel, targetScoringPose, getRuntime());
            drive.setDrivePowers(lqiCmd);
        } else {
            wasAutoAligning = false;
            double x = -gamepad1.left_stick_y * 0.65;
            double y = -gamepad1.left_stick_x * 0.65;
            double turn = -gamepad1.right_stick_x * 0.65;
            drive.setDrivePowers(new PoseVelocity2d(new Vector2d(x, y), turn));
        }

        // 3. Intake PIDF (L2)
        if (gamepad1.left_trigger > 0.1) {
            intake.setVelocity(INTAKE_TARGET_TPS);
        } else {
            intake.setVelocity(0.0);
        }

        // 4. Outtake Flywheel PIDF (R2)
        if (gamepad1.right_trigger > 0.1) {
            outtake.setVelocity(OUTTAKE_TARGET_TPS);
        } else {
            outtake.setPower(0.0); // Coast down smoothly
        }

        // 5. Telemetry
        telemetry.addData("Pose (X, Y, H)", "%.1f, %.1f, %.2f",
                currentPose.position.x, currentPose.position.y, currentPose.heading.toDouble());
        telemetry.addData("Intake TPS", "%.0f", intake.getVelocity());
        telemetry.addData("Outtake TPS", "%.0f", outtake.getVelocity());
        telemetry.update();
    }
}
