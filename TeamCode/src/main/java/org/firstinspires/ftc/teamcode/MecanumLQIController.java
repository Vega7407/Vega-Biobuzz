package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;

public class MecanumLQIController {

    // Pre-computed LQI gains (solved from Q = diag(15, 15, 20, 1, 1, 1.5, 4, 4, 5), R = diag(1, 1, 1))
    // Tune KP for snap, KD for damping, KI for overcoming foam tile static friction
    public static double KX_P = 3.8, KX_D = 0.65, KX_I = 1.4;
    public static double KY_P = 4.2, KY_D = 0.75, KY_I = 1.6; // Slightly higher for mecanum strafe friction
    public static double KH_P = 4.5, KH_D = 0.55, KH_I = 1.5;

    // Anti-windup thresholds (inches and radians)
    private static final double INTEGRAL_ZONE_XY = 6.0;
    private static final double INTEGRAL_ZONE_H = 0.35;
    private static final double MAX_INTEGRAL = 0.25;

    private double intX = 0.0;
    private double intY = 0.0;
    private double intH = 0.0;
    private double lastTimeSec = -1.0;

    public void reset() {
        intX = 0.0;
        intY = 0.0;
        intH = 0.0;
        lastTimeSec = -1.0;
    }

    /**
     * Computes optimal robot-centric chassis power/velocity commands using LQI.
     *
     * @param currentPose     Current field-centric pose from Road Runner localizer
     * @param currentVelocity Current robot-centric velocity from Road Runner localizer
     * @param targetPose      Desired field-centric target pose
     * @param currentTimeSec  Current timestamp in seconds (e.g., getRuntime())
     * @return PoseVelocity2d command to pass directly into drive.setDrivePowers(...)
     */
    public PoseVelocity2d update(Pose2d currentPose, PoseVelocity2d currentVelocity, Pose2d targetPose, double currentTimeSec) {
        double dt = (lastTimeSec < 0) ? 0.02 : Math.max(1e-4, currentTimeSec - lastTimeSec);
        lastTimeSec = currentTimeSec;

        // 1. Global pose error
        double globalErrX = targetPose.position.x - currentPose.position.x;
        double globalErrY = targetPose.position.y - currentPose.position.y;
        double errH = angleWrap(targetPose.heading.toDouble() - currentPose.heading.toDouble());

        // 2. Rotate translational error into robot-centric frame
        double heading = currentPose.heading.toDouble();
        double cosH = Math.cos(heading);
        double sinH = Math.sin(heading);

        double localErrX =  globalErrX * cosH + globalErrY * sinH;
        double localErrY = -globalErrX * sinH + globalErrY * cosH;

        // 3. Current robot-centric velocities (state derivatives)
        double vx = currentVelocity.linearVel.x;
        double vy = currentVelocity.linearVel.y;
        double omega = currentVelocity.angVel;

        // 4. Update LQI integral states with zone gating & clamping
        if (Math.abs(localErrX) < INTEGRAL_ZONE_XY) {
            intX = clamp(intX + localErrX * dt, -MAX_INTEGRAL, MAX_INTEGRAL);
        } else {
            intX = 0.0;
        }

        if (Math.abs(localErrY) < INTEGRAL_ZONE_XY) {
            intY = clamp(intY + localErrY * dt, -MAX_INTEGRAL, MAX_INTEGRAL);
        } else {
            intY = 0.0;
        }

        if (Math.abs(errH) < INTEGRAL_ZONE_H) {
            intH = clamp(intH + errH * dt, -MAX_INTEGRAL, MAX_INTEGRAL);
        } else {
            intH = 0.0;
        }

        // 5. LQI Control Law: u = -K * x  (scale outputs to normalized [-1, 1] motor power space)
        double cmdX = (KX_P * localErrX - KX_D * vx + KX_I * intX) / 40.0;
        double cmdY = (KY_P * localErrY - KY_D * vy + KY_I * intY) / 40.0;
        double cmdW = (KH_P * errH      - KH_D * omega + KH_I * intH) / 4.0;

        // Normalize if combined translational/rotational power exceeds 1.0
        double maxMag = Math.max(1.0, Math.abs(cmdX) + Math.abs(cmdY) + Math.abs(cmdW));
        cmdX /= maxMag;
        cmdY /= maxMag;
        cmdW /= maxMag;

        return new PoseVelocity2d(new Vector2d(cmdX, cmdY), cmdW);
    }

    private double angleWrap(double radians) {
        while (radians > Math.PI) radians -= 2.0 * Math.PI;
        while (radians < -Math.PI) radians += 2.0 * Math.PI;
        return radians;
    }

    private double clamp(double val, double min, double max) {
        return Math.max(min, Math.min(max, val));
    }
}
