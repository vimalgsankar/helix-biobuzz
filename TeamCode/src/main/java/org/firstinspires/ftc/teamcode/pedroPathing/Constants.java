package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.constants.PinpointConstants;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

public class Constants {
    // TODO: tune with the "Tuning" OpMode (Pedro Pathing group) and paste results here.
    public static FollowerConstants followerConstants = new FollowerConstants()
            .mass(10); // kg, weigh the robot

    public static MecanumConstants driveConstants = new MecanumConstants()
            .maxPower(1)
            .leftFrontMotorName(RobotConfig.FRONT_LEFT)
            .leftRearMotorName(RobotConfig.BACK_LEFT)
            .rightFrontMotorName(RobotConfig.FRONT_RIGHT)
            .rightRearMotorName(RobotConfig.BACK_RIGHT)
            .leftFrontMotorDirection(RobotConfig.FRONT_LEFT_DIRECTION)
            .leftRearMotorDirection(RobotConfig.BACK_LEFT_DIRECTION)
            .rightFrontMotorDirection(RobotConfig.FRONT_RIGHT_DIRECTION)
            .rightRearMotorDirection(RobotConfig.BACK_RIGHT_DIRECTION);

    // TODO: measure pod offsets from the robot's center, and swap for a different localizer
    // (e.g. .threeWheelLocalizer / .OTOSLocalizer below) if you don't use a goBILDA Pinpoint.
    public static PinpointConstants localizerConstants = new PinpointConstants()
            .hardwareMapName(RobotConfig.PINPOINT)
            .distanceUnit(DistanceUnit.INCH)
            .forwardPodY(0)
            .strafePodX(0)
            .encoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD)
            .forwardEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD)
            .strafeEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD);

    public static PathConstraints pathConstraints = new PathConstraints(0.99, 100, 1, 1);

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(followerConstants, hardwareMap)
                .mecanumDrivetrain(driveConstants)
                .pinpointLocalizer(localizerConstants)
                .pathConstraints(pathConstraints)
                .build();
    }
}
