package org.firstinspires.ftc.teamcode.autonomous;

import com.pedropathing.geometry.Pose;

/**
 * Key field locations for the BLUE alliance, in Pedro coordinates
 * (inches, origin at a field corner, heading in radians).
 *
 * RED poses are generated automatically by {@link Alliance#apply(Pose)}.
 *
 * TODO: these are placeholders. Drive the robot to each spot with the Pedro
 * "Localization Test" OpMode and copy the readings here.
 */
public final class FieldPoses {
    private FieldPoses() {}

    /** Where the robot is placed before the match. */
    public static final Pose START = new Pose(56, 8, Math.toRadians(90));

    /** Where the robot stops to LAUNCH into the HIVE. */
    public static final Pose LAUNCH = new Pose(60, 84, Math.toRadians(135));

    /** Lined up in front of the FLOWER we collect POLLEN from... */
    public static final Pose FLOWER_APPROACH = new Pose(40, 60, Math.toRadians(180));
    /** ...and the end of the slow drive that sweeps POLLEN into the intake. */
    public static final Pose FLOWER_COLLECT = new Pose(20, 60, Math.toRadians(180));

    /** Where the robot ends AUTO. */
    public static final Pose PARK = new Pose(38, 33, Math.toRadians(90));
}
