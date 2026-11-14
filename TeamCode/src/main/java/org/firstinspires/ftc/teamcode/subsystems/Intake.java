package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.config.RobotConfig;

import dev.nextftc.core.commands.Command;
import dev.nextftc.core.subsystems.Subsystem;
import dev.nextftc.hardware.impl.MotorEx;
import dev.nextftc.hardware.powerable.SetPower;

/**
 * Ground intake that pulls POLLEN / NECTAR into the robot.
 *
 * Usage: {@code Intake.INSTANCE.collect.schedule()} or bind it to a button.
 */
public class Intake implements Subsystem {
    public static final Intake INSTANCE = new Intake();
    private Intake() {}

    // ---- Tunables ----
    public static final double COLLECT_POWER = 1.0;
    public static final double EJECT_POWER = -0.7;

    /**
     * Set true if "collect" spins the wrong way (the motor is also the transfer that feeds the
     * feeders). Positive power is meant to be intake; negative ejects.
     */
    public static final boolean REVERSED = false;

    private final MotorEx motor = REVERSED
            ? new MotorEx(RobotConfig.INTAKE).brakeMode().reversed()
            : new MotorEx(RobotConfig.INTAKE).brakeMode();

    // ---- Commands ----
    public final Command collect = new SetPower(motor, COLLECT_POWER).requires(this).named("Intake.collect");
    public final Command eject   = new SetPower(motor, EJECT_POWER).requires(this).named("Intake.eject");
    public final Command stop    = new SetPower(motor, 0.0).requires(this).named("Intake.stop");

    public double getPower() {
        return motor.getPower();
    }
}
