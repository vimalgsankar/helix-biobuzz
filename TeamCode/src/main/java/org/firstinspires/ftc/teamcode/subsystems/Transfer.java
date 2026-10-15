package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.config.RobotConfig;

import dev.nextftc.core.commands.Command;
import dev.nextftc.core.subsystems.Subsystem;
import dev.nextftc.hardware.impl.MotorEx;
import dev.nextftc.hardware.powerable.Powerable;
import dev.nextftc.hardware.powerable.SetPower;

/**
 * Moves stored game elements from the intake up into the launcher.
 *
 * The hardware is typed as {@link Powerable}, so if your transfer is a CR servo instead
 * of a motor, just swap the line below for {@code new CRServoEx(RobotConfig.TRANSFER)}.
 */
public class Transfer implements Subsystem {
    public static final Transfer INSTANCE = new Transfer();
    private Transfer() {}

    // ---- Tunables ----
    public static final double FEED_POWER = 1.0;
    public static final double REVERSE_POWER = -0.5;

    private final Powerable feeder = new MotorEx(RobotConfig.TRANSFER).brakeMode();

    // ---- Commands ----
    public final Command feed    = new SetPower(feeder, FEED_POWER).requires(this).named("Transfer.feed");
    public final Command reverse = new SetPower(feeder, REVERSE_POWER).requires(this).named("Transfer.reverse");
    public final Command stop    = new SetPower(feeder, 0.0).requires(this).named("Transfer.stop");

    public double getPower() {
        return feeder.getPower();
    }
}
