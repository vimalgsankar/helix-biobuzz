package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.config.RobotConfig;

import java.util.function.Supplier;

import dev.nextftc.hardware.driving.DriverControlledCommand;
import dev.nextftc.hardware.driving.FieldCentric;
import dev.nextftc.hardware.driving.HolonomicMode;
import dev.nextftc.hardware.driving.MecanumDriverControlled;
import dev.nextftc.hardware.driving.RobotCentric;
import dev.nextftc.hardware.impl.IMUEx;
import dev.nextftc.hardware.impl.MotorEx;

/**
 * Driver-controlled mecanum drive for TeleOp.
 *
 * This deliberately uses plain NextFTC hardware (not Pedro), so TeleOp works even before
 * Pedro localization is tuned. Autonomous drives through Pedro using the same motor names
 * from {@link RobotConfig}.
 *
 * NextFTC's {@code MecanumDriverControlled} already requires the shared
 * {@code dev.nextftc.hardware.driving.Drivetrain} subsystem, so this class just owns the
 * hardware and builds drive commands.
 */
public class MecanumDrive {
    public static final MecanumDrive INSTANCE = new MecanumDrive();
    private MecanumDrive() {}

    private final MotorEx frontLeft  = driveMotor(RobotConfig.FRONT_LEFT,  RobotConfig.FRONT_LEFT_DIRECTION);
    private final MotorEx frontRight = driveMotor(RobotConfig.FRONT_RIGHT, RobotConfig.FRONT_RIGHT_DIRECTION);
    private final MotorEx backLeft   = driveMotor(RobotConfig.BACK_LEFT,   RobotConfig.BACK_LEFT_DIRECTION);
    private final MotorEx backRight  = driveMotor(RobotConfig.BACK_RIGHT,  RobotConfig.BACK_RIGHT_DIRECTION);

    private final IMUEx imu = new IMUEx(RobotConfig.IMU, RobotConfig.HUB_LOGO_DIRECTION, RobotConfig.HUB_USB_DIRECTION);

    /**
     * Builds a drive command from joystick suppliers (each in [-1, 1]).
     *
     * @param forward      + drives forward
     * @param strafe       + strafes right
     * @param turn         + turns clockwise
     * @param fieldCentric true = "up on the stick is always away from the driver"
     */
    public DriverControlledCommand driverControlled(Supplier<Double> forward,
                                                    Supplier<Double> strafe,
                                                    Supplier<Double> turn,
                                                    boolean fieldCentric) {
        HolonomicMode mode = fieldCentric ? new FieldCentric(imu) : RobotCentric.INSTANCE;
        return new MecanumDriverControlled(frontLeft, frontRight, backLeft, backRight,
                forward, strafe, turn, mode);
    }

    /** Makes the robot's current facing the new "forward" for field-centric driving. */
    public void resetHeading() {
        imu.zero();
    }

    public double getHeadingDegrees() {
        return imu.get().inDeg;
    }

    private static MotorEx driveMotor(String name, DcMotorSimple.Direction direction) {
        MotorEx motor = new MotorEx(name).brakeMode();
        return direction == DcMotorSimple.Direction.REVERSE ? motor.reversed() : motor;
    }
}
