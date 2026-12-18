package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Twist2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Encoder;
import com.acmerobotics.roadrunner.ftc.OverflowEncoder;
import com.acmerobotics.roadrunner.ftc.PositionVelocityPair;
import com.acmerobotics.roadrunner.ftc.RawEncoder;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "OdoLqrPidDrive")
public class OdoLqrPidDrive extends OpMode {

    // --- Drivetrain & Mechanisms ---
    private DcMotorEx frontLeft, backLeft, frontRight, backRight;
    private DcMotorEx intake, outtake, turret;
    private Servo servo1, servo2;

    // --- Odometry Encoders & Geometry ---
    private Encoder leftPod, rightPod, strafePod;
    private int lastLeftPos, lastRightPos, lastStrafePos;
    private boolean odoInitialized = false;
    private Pose2d pose = new Pose2d(0, 0, 0);

    // Swingarm Pods: 48mm wheel, 2000 PPR | 4-Bar Strafe Pod: 32mm wheel, 2000 PPR
    private static final double SWINGARM_IN_PER_TICK = (2.0 * Math.PI * (24.0 / 25.4)) / 2000.0; // 0.0029684 in/tick
    private static final double FOURBAR_IN_PER_TICK = (2.0 * Math.PI * (16.0 / 25.4)) / 2000.0;  // 0.0019789 in/tick
    private static final double TRACK_WIDTH_IN = 305.0 / 25.4;    // 12.008 in
    private static final double STRAFE_X_OFFSET_IN = -41.0 / 25.4; // -1.614 in (rear pod)

    // --- Outtake (6000 RPM Yellow Jacket: 28 ticks/rev -> max ~2800 TPS) ---
    private static final double OUTTAKE_TARGET_TPS = 1764.0; // ~0.63 power equivalent
    private static final PIDFCoefficients OUTTAKE_PIDF = new PIDFCoefficients(12.0, 0.0, 0.0, 12.8);

    // --- Intake (1620 RPM Yellow Jacket: 103.8 ticks/rev -> max ~2800 TPS) ---
    private static final double INTAKE_TARGET_TPS = 2600.0;
    private static final PIDFCoefficients INTAKE_PIDF = new PIDFCoefficients(10.0, 0.0, 0.0, 12.5);

    // --- Turret (435 RPM Yellow Jacket: 384.5 ticks/rev -> 1.068 ticks/deg) ---
    private static final double TURRET_TICKS_PER_DEG = 384.5 / 360.0;
    private static final double TURRET_MAX_DEG = 90.0;
    private static final double TURRET_SLEW_DEG_PER_SEC = 120.0;
    private double turretTargetDeg = 0.0;
    private double lastTurretError = 0.0;
    private static final double TURRET_KP = 0.018;
    private static final double TURRET_KD = 0.0008;
    private static final double TURRET_KF = 0.04;

    // --- LQR Stick-Tracking Gains (Conservative & Stable) ---
    private static final double MAX_LINEAR_VEL = 50.0;  // in/s
    private static final double MAX_ANGULAR_VEL = 3.2;  // rad/s
    private static final double K_VEL_XY = 0.012;       // Translational velocity damping
    private static final double K_HEADING = 1.4;        // Heading lock stiffness
    private static final double K_OMEGA = 0.12;         // Angular velocity damping
    private static final double HEADING_SETTLE_SEC = 0.20; // Delay before locking heading after stick release

    private boolean lqrActive = false;                  // Press 'A' to toggle LQR ON/OFF
    private boolean lastAButton = false;
    private double targetHeading = 0.0;
    private boolean headingInitialized = false;
    private final ElapsedTime turnSettleTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();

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

        servo1 = hardwareMap.get(Servo.class, "servo1");
        servo2 = hardwareMap.get(Servo.class, "servo2");

        // 1. Configure Drive Motors (Open-Loop)
        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        frontLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        frontRight.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);

        // 2. Configure Odometry Pods AFTER motor directions
        // Ports: Left Swingarm = frontLeft, Right Swingarm = backRight, Back 4-Bar = backLeft
        leftPod = new OverflowEncoder(new RawEncoder(frontLeft));
        rightPod = new OverflowEncoder(new RawEncoder(backRight));
        strafePod = new OverflowEncoder(new RawEncoder(backLeft));

        leftPod.setDirection(DcMotorSimple.Direction.REVERSE);
        rightPod.setDirection(DcMotorSimple.Direction.REVERSE);
        strafePod.setDirection(DcMotorSimple.Direction.FORWARD);

        // 3. Configure Mechanisms (PIDF)
        intake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        outtake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, INTAKE_PIDF);

        outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtake.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, OUTTAKE_PIDF);

        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        servo1.setPosition(0.0);
        servo2.setPosition(0.0);

        telemetry.addData("Status", "Ready! Press A to toggle LQR, L-Stick Click to kill LQR");
        telemetry.update();
    }

    @Override
    public void start() {
        loopTimer.reset();
        turnSettleTimer.reset();
    }

    @Override
    public void loop() {
        double dt = loopTimer.seconds();
        loopTimer.reset();
        if (dt <= 0.0 || dt > 0.2) dt = 0.01;

        // 1. Update Odometry (Standard Convention: +X Forward, +Y Left, +Heading CCW)
        PoseVelocity2d vel = updateOdometry();
        double currentHeading = pose.heading.toDouble();

        if (!headingInitialized) {
            targetHeading = currentHeading;
            headingInitialized = true;
        }

        // Toggle LQR on 'A' press (rising edge); dedicated kill switch on Left Stick Click
        if (gamepad1.a && !lastAButton) {
            lqrActive = !lqrActive;
            targetHeading = currentHeading;
        }
        lastAButton = gamepad1.a;
        if (gamepad1.left_stick_button) {
            lqrActive = false;
        }

        // 2. Read Sticks
        // stickForward: +1 = Forward | stickRight: +1 = Strafe Right | stickCW: +1 = Turn Clockwise
        double stickForward = Math.abs(gamepad1.left_stick_y) > 0.05 ? -gamepad1.left_stick_y : 0.0;
        double stickCW      = Math.abs(gamepad1.right_stick_x) > 0.05 ? gamepad1.right_stick_x : 0.0;
        double stickRight = Math.abs(gamepad1.left_stick_x) > 0.05 ? -gamepad1.left_stick_x : 0.0;

        double cmdForward = stickForward;
        double cmdRight   = stickRight;
        double cmdCW      = stickCW;

        if (lqrActive) {
            // Convert stick commands into standard physics frame (+X forward, +Y left, +Omega CCW)
            double targetVx    = stickForward * MAX_LINEAR_VEL;
            double targetVy    = -stickRight * MAX_LINEAR_VEL; // Right stick is -Y (right)
            double targetOmega = -stickCW * MAX_ANGULAR_VEL;   // CW stick is -Omega (clockwise)

            if (Math.abs(stickCW) > 0.0) {
                // Integrate targetHeading continuously while driver commands rotation
                targetHeading = angleWrap(targetHeading + (targetOmega * dt));
                turnSettleTimer.reset();
            } else if (turnSettleTimer.seconds() < HEADING_SETTLE_SEC) {
                // Let rotational momentum settle briefly after stick release before locking heading
                targetHeading = currentHeading;
            }

            double headingError = angleWrap(targetHeading - currentHeading);

            // LQR Feedback Corrections
            double fbForward = Range.clip(K_VEL_XY * (targetVx - vel.linearVel.x), -0.35, 0.35);
            double fbLeft    = Range.clip(K_VEL_XY * (targetVy - vel.linearVel.y), -0.35, 0.35);
            double fbCCW     = Range.clip((K_HEADING * headingError) + (K_OMEGA * (targetOmega - vel.angVel)), -0.45, 0.45);

            // Combine feedforward (raw stick) + LQR feedback in motor sign convention
            cmdForward += fbForward;
            cmdRight   -= fbLeft; // Subtract +Left feedback to get +Right motor command
            cmdCW      -= fbCCW;  // Subtract +CCW feedback to get +CW motor command
        }
// 3. Mecanum Wheel Power Allocation
        double denominator = Math.max(Math.abs(cmdForward) + Math.abs(cmdRight) + Math.abs(cmdCW), 1.0);
        frontLeft.setPower((cmdForward + cmdRight + cmdCW) / denominator);
        backLeft.setPower((cmdForward - cmdRight + cmdCW) / denominator);
        frontRight.setPower((cmdForward - cmdRight - cmdCW) / denominator);
        backRight.setPower((cmdForward + cmdRight - cmdCW) / denominator);
// 4. Intake (Velocity PIDF)
        if (gamepad1.right_trigger > 0.1) {
            intake.setVelocity(INTAKE_TARGET_TPS);
        } else if (gamepad1.right_bumper) {
            intake.setVelocity(-INTAKE_TARGET_TPS);
        } else {
            intake.setVelocity(0.0);
        }
// 5. Outtake (Velocity PIDF when active, gentle coast when idle)
        if (gamepad1.left_trigger > 0.1) {
            outtake.setVelocity(OUTTAKE_TARGET_TPS);
        } else {
            outtake.setPower(0.0);
        }
// 6. Turret (Position PD + Static Friction FF)
        if (gamepad1.dpad_left) {
            turretTargetDeg += TURRET_SLEW_DEG_PER_SEC * dt;
        } else if (gamepad1.dpad_right) {
            turretTargetDeg -= TURRET_SLEW_DEG_PER_SEC * dt;
        }
        turretTargetDeg = Range.clip(turretTargetDeg, -TURRET_MAX_DEG, TURRET_MAX_DEG);
        double targetTicks = turretTargetDeg * TURRET_TICKS_PER_DEG;
        double currentTicks = turret.getCurrentPosition();
        double turretError = targetTicks - currentTicks;
        double turretDeriv = (turretError - lastTurretError) / dt;
        lastTurretError = turretError;
        double turretPower = (TURRET_KP * turretError) + (TURRET_KD * turretDeriv);
        if (Math.abs(turretError) > 2.0) {
            turretPower += Math.signum(turretError) * TURRET_KF;
        }
        turret.setPower(Range.clip(turretPower, -0.45, 0.45));
// 7. Servos ('B' now exclusively resets servos)
        if (gamepad1.y) {
            servo1.setPosition(0.5);
        } else if (gamepad1.b) {
            servo1.setPosition(0.0);
        }
        if (gamepad1.x) {
            servo2.setPosition(0.5);
        } else if (gamepad1.b) {
            servo2.setPosition(0.0);
        }
// 8. Telemetry
        telemetry.addData("LQR Active (A=Toggle, L3=Off)", lqrActive);
        telemetry.addData("Pose (X_fwd, Y_left, H_ccw)", "%.1f in, %.1f in, %.1f°",
                pose.position.x, pose.position.y, Math.toDegrees(currentHeading));
        telemetry.addData("Pod Ticks (L / R / Strafe)", "%d / %d / %d",
                leftPod.getPositionAndVelocity().position,
                rightPod.getPositionAndVelocity().position,
                strafePod.getPositionAndVelocity().position);
        telemetry.addData("Outtake TPS (Tgt/Act)", "%.0f / %.0f", OUTTAKE_TARGET_TPS, outtake.getVelocity());
        telemetry.addData("Turret Deg (Tgt/Act)", "%.1f° / %.1f°",
                turretTargetDeg, currentTicks / TURRET_TICKS_PER_DEG);
        telemetry.update();
    }
    private PoseVelocity2d updateOdometry() {
        PositionVelocityPair p0 = leftPod.getPositionAndVelocity();
        PositionVelocityPair p1 = rightPod.getPositionAndVelocity();
        PositionVelocityPair pp = strafePod.getPositionAndVelocity();
        if (!odoInitialized) {
            lastLeftPos = p0.position;
            lastRightPos = p1.position;
            lastStrafePos = pp.position;
            odoInitialized = true;
            return new PoseVelocity2d(new Vector2d(0, 0), 0);
        }
        double dLeft = (p0.position - lastLeftPos) * SWINGARM_IN_PER_TICK;
        double dRight = (p1.position - lastRightPos) * SWINGARM_IN_PER_TICK;
        double dStrafe = (pp.position - lastStrafePos) * FOURBAR_IN_PER_TICK;
        lastLeftPos = p0.position;
        lastRightPos = p1.position;
        lastStrafePos = pp.position;
// Standard RoadRunner Frame: +dLeft & +dRight = Forward (+X), +dStrafe = Left (+Y)
        double dTheta = (dRight - dLeft) / TRACK_WIDTH_IN;
        double dx = (dLeft + dRight) / 2.0;
        double dy = dStrafe - (STRAFE_X_OFFSET_IN * dTheta);
// Exact SE(2) exponential map via RoadRunner's Twist2d
        pose = pose.plus(new Twist2d(new Vector2d(dx, dy), dTheta));
        double vLeft = p0.velocity * SWINGARM_IN_PER_TICK;
        double vRight = p1.velocity * SWINGARM_IN_PER_TICK;
        double vStrafe = pp.velocity * FOURBAR_IN_PER_TICK;
        double omega = (vRight - vLeft) / TRACK_WIDTH_IN;
        double vx = (vLeft + vRight) / 2.0;
        double vy = vStrafe - (STRAFE_X_OFFSET_IN * omega);
        return new PoseVelocity2d(new Vector2d(vx, vy), omega);
    }
    private double angleWrap(double rad) {
        while (rad > Math.PI) rad -= 2.0 * Math.PI;
        while (rad <= -Math.PI) rad += 2.0 * Math.PI;
        return rad;
    }
}