package org.firstinspires.ftc.teamcode.autonomous;

import com.pedropathing.api.PoseFactory;

/**
 * Alliance color. Field poses are written once for BLUE; the RED pose factory transforms
 * every pose automatically, so a routine only has to be authored a single time.
 */
public enum Alliance {
    BLUE,
    RED;

    /** Pedro's field is 141.5 in square, so this is its centerline. */
    public static final double FIELD_CENTER = 70.75;

    /** Creates poses (heading in degrees) already converted for this alliance. */
    public PoseFactory poseFactory() {
        PoseFactory blue = PoseFactory.degrees();
        if (this == BLUE) return blue;
        // Mirrors across the field's centerline. If the BIOBUZZ field turns out to be
        // rotationally symmetric instead, use: blue.mirrorAroundPoint(FIELD_CENTER, FIELD_CENTER)
        return blue.mirrorX(FIELD_CENTER);
    }
}
