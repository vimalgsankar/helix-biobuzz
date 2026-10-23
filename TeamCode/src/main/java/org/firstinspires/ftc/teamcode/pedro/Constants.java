package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Algorithm;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * Pedro Pathing 3 configuration: drivetrain, localizer and the Foresight path-following algorithm.
 *
 * Tune with AutoTune (http://192.168.43.1:10158, see {@link Tuning}) in this order:
 * Mecanum -> Pinpoint -> Foresight, pasting each result into the matching block below.
 */
public class Constants {

    // Motor names / directions live in RobotConfig so TeleOp and Pedro can never disagree.
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set(RobotConfig.FRONT_LEFT);
        c.backLeftName.set(RobotConfig.BACK_LEFT);
        c.frontRightName.set(RobotConfig.FRONT_RIGHT);
        c.backRightName.set(RobotConfig.BACK_RIGHT);

        c.frontLeftDirection.set(RobotConfig.FRONT_LEFT_DIRECTION);
        c.backLeftDirection.set(RobotConfig.BACK_LEFT_DIRECTION);
        c.frontRightDirection.set(RobotConfig.FRONT_RIGHT_DIRECTION);
        c.backRightDirection.set(RobotConfig.BACK_RIGHT_DIRECTION);

        c.manualBrakeMode.set(true);
    });

    // Tuned with AutoTune's Pinpoint Tuner on 2026-10-22.
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set(RobotConfig.PINPOINT);
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);
        c.xPodOffset.set(4.525614460622232);
        c.yPodOffset.set(-7.368803850309117);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // Tuned with AutoTune's Foresight Tuner on 2026-10-22.
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        Controller primaryTranslationalForward = Controller.proportional(0.12355357719631445);
        Controller secondaryTranslationalForward = Controller.proportional(0.045649745361652526);
        Controller primaryTranslationalLateral = Controller.proportional(0.22183071499612314);
        Controller secondaryTranslationalLateral = Controller.proportional(0.08196052176519583);

        c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
        c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

        c.coast.set(Controller.proportionalFeedforward(0.016044062037827614));
        c.brake.set(Controller.proportionalFeedforward(0.013637452732153471));

        c.headingFeedback.set(Controller.proportional(2.478918516971424));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.03462044878361452, 0.007196278954259034));

        c.linearBrakeCoefficients.set(Matrix.diag(0.033701826523419784, 0.03668417581587883));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.0016789948760036143, 0.0016998413811285195));

        c.maxAchievableForwardVelocity.set(66.13469872703942);
        c.maxAchievableStrafeVelocity.set(57.691117283170954);
        c.naturalForwardDeceleration.set(35.168210593068565);
        c.naturalStrafeDeceleration.set(55.61756494137118);
    });

    // ---- Factories (also used by the AutoTune procedures in Tuning) ----
    // To switch localizers (OTOS, three-wheel, ...), change localizer() plus its config and tuner.

    public static Drivetrain drivetrain(HardwareMap hardwareMap) {
        return new Mecanum(hardwareMap, drivetrainConfig);
    }

    public static Localizer localizer(HardwareMap hardwareMap) {
        return new PinpointLocalizer(hardwareMap, localizerConfig);
    }

    public static Algorithm algorithm() {
        return new Foresight(foresightConfig);
    }

    public static Follower create(HardwareMap hardwareMap) {
        return new Follower(localizer(hardwareMap), drivetrain(hardwareMap), algorithm());
    }
}
