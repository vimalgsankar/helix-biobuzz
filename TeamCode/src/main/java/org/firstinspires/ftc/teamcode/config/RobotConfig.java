package org.firstinspires.ftc.teamcode.config;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

import dev.nextftc.hardware.impl.Direction;

/**
 * Single source of truth for hardware-map names and physical wiring.
 *
 * If you rename something in the Driver Station configuration, or flip a motor,
 * change it HERE and nowhere else. Both TeleOp (NextFTC mecanum drive) and
 * Autonomous (Pedro Pathing) read from this file.
 */
public final class RobotConfig {
    private RobotConfig() {}

    // ---------------- Drivetrain (mecanum) ----------------
    public static final String FRONT_LEFT  = "frontLeft";
    public static final String FRONT_RIGHT = "frontRight";
    public static final String BACK_LEFT   = "backLeft";
    public static final String BACK_RIGHT  = "backRight";

    // Confirmed with AutoTune's Mecanum Tuner on 2026-10-22: left side reversed.
    public static final DcMotorSimple.Direction FRONT_LEFT_DIRECTION  = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction BACK_LEFT_DIRECTION   = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction FRONT_RIGHT_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction BACK_RIGHT_DIRECTION  = DcMotorSimple.Direction.FORWARD;

    // ---------------- IMU (used for field-centric TeleOp) ----------------
    public static final String IMU = "imu";
    // How the Control Hub is mounted on the robot.
    public static final Direction HUB_LOGO_DIRECTION = Direction.UP;
    public static final Direction HUB_USB_DIRECTION  = Direction.FORWARD;

    // ---------------- Odometry (used by Pedro in Autonomous) ----------------
    public static final String PINPOINT = "pinpoint";

    // ---------------- Mechanisms ----------------
    public static final String INTAKE   = "intake";
    // Shooter flywheel: goBILDA 6000rpm (1:1) planetary on the Expansion Hub
    public static final String LAUNCHER = "shooterMotor";
    // The two feeders into the flywheel: goBILDA Speed servos in continuous mode.
    // Configure each as "Continuous Rotation Servo" on a servo port.
    public static final String LEFT_FEEDER  = "leftFeeder";
    public static final String RIGHT_FEEDER = "rightFeeder";
    // Positional servo that switches the shot between big (nectar) and small (pollen) balls.
    // Configure as "Servo" (standard/positional mode).
    public static final String SHOOTER_SERVO = "shooterServo";

    // ---------------- Sensors / indicators ----------------
    // Configure as "REV Color Sensor V3" (I2C) and "Servo" (goBILDA RGB Indicator Light).
    public static final String COLOR_SENSOR = "colorSensor";
    public static final String RGB_LIGHT    = "rgbLight";
}
