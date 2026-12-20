package org.firstinspires.ftc.teamcode.opmodes.auto;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.AccelConstraint;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.RaceAction;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.TurnConstraints;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.VelConstraint;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.MecanumDrive;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.function.Supplier;

/**
 * Shared Road Runner auto for all four starting positions (Red/Blue, Start 1/Start 2).
 *
 * Game plan: spin up the flywheel and shoot the preload, drive into the garden and intake,
 * drive to the tied seesaw and shoot, back into the flower and intake, shoot again, then park.
 *
 * Coordinates: each auto treats its own starting spot as (0, 0) facing 0 degrees.
 * Inches and degrees. +x = straight ahead of the robot at the start, +y = to its left,
 * counterclockwise turns are positive. Measure every position with the LocalizationTest
 * OpMode, starting the robot from the same spot (see HowToInfo/AutoSetup.md).
 *
 * The robot never strafes: for each move it turns to face the target (or to face away from it
 * when backing up), drives straight, then turns to the measured heading.
 */
public abstract class BiobuzzAutoBase extends LinearOpMode {

    // ---- First-test speed (moderate). Raise after Road Runner is tuned. ----
    protected static final double MAX_DRIVE_SPEED_IN_PER_SEC = 25.0;
    protected static final double MAX_DRIVE_ACCEL_IN_PER_SEC2 = 25.0;
    protected static final double MAX_TURN_DEG_PER_SEC = 120.0;
    protected static final double MAX_TURN_ACCEL_DEG_PER_SEC2 = 120.0;

    // ---- Timing safety ----
    protected static final double AUTO_TIME_LIMIT_SEC = 29.5; // everything stops after this
    protected static final double PARK_DEADLINE_SEC = 24.0;   // after this, skip what's left and park

    // ---- Shooter: values from Aaban's QualsAuton / QualsTeleOp ----
    protected static final double OUTTAKE_TARGET_TPS = 1350.0;
    protected static final PIDFCoefficients OUTTAKE_PIDF = new PIDFCoefficients(12.0, 0.0, 0.0, 12.8);
    protected static final double OUTTAKE_READY_TOLERANCE_TPS = 50.0; // "at speed" if within this
    protected static final double OUTTAKE_MAX_WAIT_SEC = 1.5;         // shoot anyway after this

    protected static final double SERVOKICKER_REST = 0.0;
    protected static final double SERVOKICKER_MAX = 0.25;
    protected static final double SERVOSTOPPER_REST = 0.2;
    protected static final double SERVOSTOPPER_MAX = 0.8;
    protected static final double SERVOFLOWER_REST = 0.0;

    // 4 balls, kicked 8 times at every shooting spot so they all leave.
    protected static final int KICKS_PER_SHOOT = 8;
    protected static final double KICK_UP_SEC = 0.35;   // kicker held up
    protected static final double KICK_DOWN_SEC = 0.35; // kicker back down before the next kick

    // ---- Intake: same as QualsTeleOp's right trigger ----
    protected static final double INTAKE_POWER = 1.0;
    protected static final double INTAKE_DWELL_SEC = 0.75; // keep intaking after arriving at a pickup

    // ---- Which way the robot drives on each move (false = forward, true = backing up) ----
    protected static final boolean PRELOAD_BACKWARD = false;
    protected static final boolean GARDEN_BACKWARD = false;
    protected static final boolean SEESAW_BACKWARD = false;
    protected static final boolean FLOWER_BACKWARD = true; // game plan: reverse into the flower
    protected static final boolean FLOWER_SHOOT_BACKWARD = false;
    protected static final boolean PARK_BACKWARD = false;

    private static final double MIN_DRIVE_IN = 0.5;  // closer than this: don't drive
    private static final double MIN_TURN_DEG = 1.0;  // smaller than this: don't turn

    /** The positions for one starting spot, measured from that spot. */
    protected static final class Waypoints {
        final boolean measured;
        final Pose2d preloadShoot, gardenPickup, seesawShoot, flowerPickup, flowerShoot, park;

        Waypoints(boolean measured, Pose2d preloadShoot, Pose2d gardenPickup, Pose2d seesawShoot,
                  Pose2d flowerPickup, Pose2d flowerShoot, Pose2d park) {
            this.measured = measured;
            this.preloadShoot = preloadShoot;
            this.gardenPickup = gardenPickup;
            this.seesawShoot = seesawShoot;
            this.flowerPickup = flowerPickup;
            this.flowerShoot = flowerShoot;
            this.park = park;
        }
    }

    /** Each starting position returns its own measured positions. */
    protected abstract Waypoints waypoints();

    /** x and y in inches, heading in degrees. */
    protected static Pose2d pose(double xIn, double yIn, double headingDeg) {
        return new Pose2d(xIn, yIn, Math.toRadians(headingDeg));
    }

    private MecanumDrive drive;
    private DcMotorEx outtake, intake, turret;
    private ServoImplEx servoKicker, servoStopper;

    private VelConstraint velConstraint;
    private AccelConstraint accelConstraint;
    private TurnConstraints turnConstraints;

    private final ElapsedTime autoTimer = new ElapsedTime();
    private String currentStep = "Waiting for start";

    @Override
    public void runOpMode() {
        Waypoints w = waypoints();

        drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));
        velConstraint = new MinVelConstraint(Arrays.asList(
                drive.defaultVelConstraint,
                new TranslationalVelConstraint(MAX_DRIVE_SPEED_IN_PER_SEC)));
        accelConstraint = new ProfileAccelConstraint(-MAX_DRIVE_ACCEL_IN_PER_SEC2, MAX_DRIVE_ACCEL_IN_PER_SEC2);
        turnConstraints = new TurnConstraints(
                Math.toRadians(MAX_TURN_DEG_PER_SEC),
                -Math.toRadians(MAX_TURN_ACCEL_DEG_PER_SEC2),
                Math.toRadians(MAX_TURN_ACCEL_DEG_PER_SEC2));

        initMechanisms();

        if (!w.measured) {
            telemetry.addLine("Positions are not measured yet, so this auto will not move.");
            telemetry.addLine("Measure them with LocalizationTest, then set POSITIONS_MEASURED = true.");
            telemetry.update();
            waitForStart();
            return;
        }

        Action routine = buildRoutine(w);

        double shootingSec = 3 * KICKS_PER_SHOOT * (KICK_UP_SEC + KICK_DOWN_SEC);
        telemetry.addData("Status", "Ready. Robot must be on its starting spot, facing 0 deg.");
        telemetry.addData("Shooting time", "%.1f s of the 30 s auto", shootingSec);
        telemetry.addData("Park deadline", "anything not done by %.0f s is skipped", PARK_DEADLINE_SEC);
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;
        autoTimer.reset();

        FtcDashboard dashboard = FtcDashboard.getInstance();
        boolean running = true;
        while (opModeIsActive() && running && autoTimer.seconds() < AUTO_TIME_LIMIT_SEC) {
            TelemetryPacket packet = new TelemetryPacket();
            running = routine.run(packet);
            drive.updatePoseEstimate();
            dashboard.sendTelemetryPacket(packet);
            showTelemetry();
        }

        stopEverything();
        currentStep = running ? "Stopped: time limit reached" : "Done";
        while (opModeIsActive()) { // keep the final position on the Driver Hub
            drive.updatePoseEstimate();
            showTelemetry();
            idle();
        }
    }

    // ------------------------------------------------------------------ routine

    private Action buildRoutine(Waypoints w) {
        return new SequentialAction(
                step("1. Spin up flywheel, intake on", instant(() -> {
                    outtake.setVelocity(OUTTAKE_TARGET_TPS);
                    intake.setPower(INTAKE_POWER);
                })),
                step("2. Drive to preload shot", driveTo(w.preloadShoot, PRELOAD_BACKWARD)),
                step("3. Shoot preload", shoot()),
                beforeParkDeadline(step("4. Drive into garden and intake", new SequentialAction(
                        driveTo(w.gardenPickup, GARDEN_BACKWARD),
                        new SleepAction(INTAKE_DWELL_SEC)))),
                beforeParkDeadline(step("5. Drive to tied seesaw", driveTo(w.seesawShoot, SEESAW_BACKWARD))),
                beforeParkDeadline(step("6. Shoot at seesaw", shoot())),
                beforeParkDeadline(step("7. Back into flower and intake", new SequentialAction(
                        driveTo(w.flowerPickup, FLOWER_BACKWARD),
                        new SleepAction(INTAKE_DWELL_SEC)))),
                beforeParkDeadline(step("8. Drive to second shot", driveTo(w.flowerShoot, FLOWER_SHOOT_BACKWARD))),
                beforeParkDeadline(step("9. Shoot flower balls", shoot())),
                step("10. Park", new SequentialAction(
                        instant(this::stopMechanismsAndDrive),
                        driveTo(w.park, PARK_BACKWARD)))
        );
    }

    /** Waits for the flywheel, then opens the stopper and kicks, KICKS_PER_SHOOT times. */
    private Action shoot() {
        List<Action> parts = new ArrayList<>();
        parts.add(new WaitForFlywheel());
        for (int i = 0; i < KICKS_PER_SHOOT; i++) {
            parts.add(instant(() -> servoStopper.setPosition(SERVOSTOPPER_REST)));
            parts.add(instant(() -> servoKicker.setPosition(SERVOKICKER_MAX)));
            parts.add(new SleepAction(KICK_UP_SEC));
            parts.add(instant(() -> servoKicker.setPosition(SERVOKICKER_REST)));
            parts.add(instant(() -> servoStopper.setPosition(SERVOSTOPPER_MAX)));
            parts.add(new SleepAction(KICK_DOWN_SEC));
        }
        return new SequentialAction(parts);
    }

    /** A move built when it starts, from where the robot actually is: turn, drive straight, turn. */
    private Action driveTo(Pose2d target, boolean backward) {
        return new LazyAction(() -> buildMove(drive.localizer.getPose(), target, backward));
    }

    private Action buildMove(Pose2d from, Pose2d to, boolean backward) {
        TrajectoryActionBuilder builder = drive.actionBuilder(from);
        boolean hasSegments = false;
        double heading = from.heading.toDouble();

        double dx = to.position.x - from.position.x;
        double dy = to.position.y - from.position.y;
        if (Math.hypot(dx, dy) > MIN_DRIVE_IN) {
            double travel = Math.atan2(dy, dx);
            double face = backward ? travel + Math.PI : travel;
            if (turnNeeded(heading, face)) {
                builder = builder.turnTo(face, turnConstraints);
            }
            // Straight line: the path's start and end direction both point at the target.
            builder = builder.setTangent(travel)
                    .splineTo(to.position, travel, velConstraint, accelConstraint);
            heading = face;
            hasSegments = true;
        }

        double endHeading = to.heading.toDouble();
        if (turnNeeded(heading, endHeading)) {
            builder = builder.turnTo(endHeading, turnConstraints);
            hasSegments = true;
        }

        return hasSegments ? builder.build() : new SleepAction(0);
    }

    private static boolean turnNeeded(double fromRad, double toRad) {
        double diff = Math.atan2(Math.sin(toRad - fromRad), Math.cos(toRad - fromRad));
        return Math.abs(Math.toDegrees(diff)) > MIN_TURN_DEG;
    }

    /** Skips the action if the park deadline has passed; cuts it short if the deadline hits. */
    private Action beforeParkDeadline(Action action) {
        Action race = new RaceAction(action, packet -> autoTimer.seconds() < PARK_DEADLINE_SEC);
        return new Action() {
            private Boolean skip = null;

            @Override
            public boolean run(@NonNull TelemetryPacket packet) {
                if (skip == null) skip = autoTimer.seconds() >= PARK_DEADLINE_SEC;
                return !skip && race.run(packet);
            }
        };
    }

    /** Names the step shown in telemetry while the action runs. */
    private Action step(String name, Action action) {
        return new Action() {
            private boolean started = false;

            @Override
            public boolean run(@NonNull TelemetryPacket packet) {
                if (!started) {
                    started = true;
                    currentStep = name;
                }
                packet.put("step", name);
                return action.run(packet);
            }
        };
    }

    private static Action instant(Runnable r) {
        return new InstantAction(r::run);
    }

    private final class WaitForFlywheel implements Action {
        private ElapsedTime timer;

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            if (timer == null) timer = new ElapsedTime();
            double tps = outtake.getVelocity();
            packet.put("flywheelTps", tps);
            boolean atSpeed = Math.abs(tps - OUTTAKE_TARGET_TPS) <= OUTTAKE_READY_TOLERANCE_TPS;
            return !atSpeed && timer.seconds() < OUTTAKE_MAX_WAIT_SEC;
        }
    }

    private static final class LazyAction implements Action {
        private final Supplier<Action> factory;
        private Action inner;

        LazyAction(Supplier<Action> factory) {
            this.factory = factory;
        }

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            if (inner == null) inner = factory.get();
            return inner.run(packet);
        }
    }

    // ------------------------------------------------------------------ hardware

    /** Same setup as QualsAuton / QualsTeleOp. */
    private void initMechanisms() {
        outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        outtake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtake.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, OUTTAKE_PIDF);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        turret = hardwareMap.get(DcMotorEx.class, "turret");
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setPower(0.0);

        servoKicker = hardwareMap.get(ServoImplEx.class, "servoKicker");
        servoStopper = hardwareMap.get(ServoImplEx.class, "servoStopper");
        ServoImplEx servoFlowerLeft = hardwareMap.get(ServoImplEx.class, "servoFlowerLeft");
        ServoImplEx servoFlowerRight = hardwareMap.get(ServoImplEx.class, "servoFlowerRight");
        servoFlowerRight.setDirection(Servo.Direction.REVERSE);

        servoKicker.setPosition(SERVOKICKER_REST);
        servoStopper.setPosition(SERVOSTOPPER_MAX);
        servoFlowerLeft.setPosition(SERVOFLOWER_REST);
        servoFlowerRight.setPosition(SERVOFLOWER_REST);
    }

    private void stopMechanismsAndDrive() {
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
        intake.setPower(0.0);
        outtake.setVelocity(0.0);
        servoKicker.setPosition(SERVOKICKER_REST);
        servoStopper.setPosition(SERVOSTOPPER_MAX);
    }

    private void stopEverything() {
        stopMechanismsAndDrive();
        outtake.setPower(0.0);
        turret.setPower(0.0);
    }

    private void showTelemetry() {
        Pose2d p = drive.localizer.getPose();
        telemetry.addData("Step", currentStep);
        telemetry.addData("Time", "%.1f s", autoTimer.seconds());
        telemetry.addData("x (in)", "%.1f", p.position.x);
        telemetry.addData("y (in)", "%.1f", p.position.y);
        telemetry.addData("heading (deg)", "%.1f", Math.toDegrees(p.heading.toDouble()));
        telemetry.addData("Flywheel TPS", "%.0f", outtake.getVelocity());
        telemetry.update();
    }
}
