package org.firstinspires.ftc.teamcode.autonomous;

import com.pedropathing.geometry.Pose;

/**
 * Alliance color. Field poses are written once for BLUE and converted for RED here,
 * so a routine only has to be authored a single time.
 */
public enum Alliance {
    BLUE,
    RED;

    /** Converts a pose written for the BLUE side into this alliance's equivalent pose. */
    public Pose apply(Pose bluePose) {
        // Mirrors across the field's centerline (x -> 141.5 - x, heading -> PI - heading).
        // If the BIOBUZZ field turns out to be rotationally symmetric instead, replace this
        // with: bluePose.rotate(Math.PI, true).plus(new Pose(141.5, 141.5))
        return this == BLUE ? bluePose : bluePose.mirror();
    }
}
