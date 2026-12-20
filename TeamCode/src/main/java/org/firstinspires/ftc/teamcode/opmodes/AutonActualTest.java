package org.firstinspires.ftc.teamcode.opmodes;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.Trajectory;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.MecanumDrive;

@Autonomous(name = "AutonActualTest")
public class AutonActualTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        // 1. Set starting field coordinates (X, Y in inches, heading in radians)
        Pose2d startPose = new Pose2d(10, 70, Math.toRadians(0));
        Pose2d midPose = new Pose2d(70, -36, Math.toRadians(0));
        MecanumDrive drive = new MecanumDrive(hardwareMap, startPose);

        Action drivePath = drive.actionBuilder(startPose)
                .lineToX(60)
                .splineTo(new Vector2d(70, -36), Math.toRadians(0))
                .build();

        Action drivePath2 = drive.actionBuilder(midPose)
                .turn(Math.toRadians(90))
                .splineTo(new Vector2d(48, 36), Math.toRadians(0))
                .build();

        waitForStart();

        if (isStopRequested()) return;

        Actions.runBlocking(
                new SequentialAction(
                        drivePath,
                        drivePath2
                )
        );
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
