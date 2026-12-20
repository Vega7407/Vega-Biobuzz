package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Blue - Start 2 (RR)", group = "Biobuzz")
public class BlueStart2Auto extends BiobuzzAutoBase {

    // ===== Positions for the Blue alliance, starting position 2 =====
    // Measure each one on the field with LocalizationTest (see HowToInfo/AutoSetup.md).
    // The robot starts at (0, 0) facing 0 deg. Inches and degrees:
    // +x = straight ahead at the start, +y = to the robot's left, counterclockwise is positive.
    // Set POSITIONS_MEASURED = true once every line below is filled in.
    static final boolean POSITIONS_MEASURED = false;

    static final Pose2d PRELOAD_SHOOT = pose(0, 0, 0); // where it shoots the preload (0, 0, 0 = right at the start)
    static final Pose2d GARDEN_PICKUP = pose(0, 0, 0); // in the garden, intake on the balls
    static final Pose2d SEESAW_SHOOT  = pose(0, 0, 0); // other side, lined up to the tied seesaw
    static final Pose2d FLOWER_PICKUP = pose(0, 0, 0); // backed into the flower
    static final Pose2d FLOWER_SHOOT  = pose(0, 0, 0); // where it shoots the flower balls
    static final Pose2d PARK          = pose(0, 0, 0); // at least half the robot inside the park box

    @Override
    protected Waypoints waypoints() {
        return new Waypoints(POSITIONS_MEASURED, PRELOAD_SHOOT, GARDEN_PICKUP, SEESAW_SHOOT,
                FLOWER_PICKUP, FLOWER_SHOOT, PARK);
    }
}
