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
    public static final String TRANSFER = "transfer";
    public static final String LAUNCHER = "launcher";

    // ---------------- Sensors / indicators ----------------
    // Configure as "REV Color Sensor V3" (I2C) and "Servo" (goBILDA RGB Indicator Light).
    public static final String COLOR_SENSOR = "colorSensor";
    public static final String RGB_LIGHT    = "rgbLight";
}
