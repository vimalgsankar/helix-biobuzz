package org.firstinspires.ftc.teamcode.autonomous;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

/**
 * Key field locations, written for the BLUE alliance in Pedro coordinates
 * (inches, origin at a field corner, heading in DEGREES).
 *
 * Construct with an {@link Alliance} to get the poses converted for that side.
 *
 * TODO: these are placeholders. Drive the robot to each spot with AutoTune's
 * Tests -> Localization Test and copy the readings here.
 */
public final class FieldPoses {
    /** Where the robot is placed before the match. */
    public final Pose start;
    /** Where the robot stops to LAUNCH into the HIVE. */
    public final Pose launch;
    /** Lined up in front of the FLOWER we collect POLLEN from... */
    public final Pose flowerApproach;
    /** ...and the end of the slow drive that sweeps POLLEN into the intake. */
    public final Pose flowerCollect;
    /** Where the robot ends AUTO. */
    public final Pose park;

    public FieldPoses(Alliance alliance) {
        PoseFactory pose = alliance.poseFactory();

        start          = pose.of(56, 8, 90);
        launch         = pose.of(60, 84, 135);
        flowerApproach = pose.of(40, 60, 180);
        flowerCollect  = pose.of(20, 60, 180);
        park           = pose.of(38, 33, 90);
    }
}
