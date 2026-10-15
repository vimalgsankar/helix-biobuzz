package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.IgnoreConfigurable;

import org.firstinspires.ftc.teamcode.config.RobotConfig;

import dev.nextftc.control.ControlSystem;
import dev.nextftc.control.KineticState;
import dev.nextftc.control.feedback.PIDCoefficients;
import dev.nextftc.control.feedforward.BasicFeedforwardParameters;
import dev.nextftc.core.commands.Command;
import dev.nextftc.core.subsystems.Subsystem;
import dev.nextftc.hardware.controllable.RunToVelocity;
import dev.nextftc.hardware.impl.MotorEx;

/**
 * Flywheel that LAUNCHES game elements into the HIVE.
 *
 * Velocity is closed-loop (PID + feedforward) in encoder ticks/second, so shots stay
 * consistent as the battery drains. Gains are {@link Configurable}: tune them live from
 * Panels (http://192.168.43.1:8001) and copy the final values back here.
 *
 * Tuning order: set kP = 0, raise kV until the wheel roughly holds speed,
 * add kS if it struggles to start, then raise kP to remove remaining error.
 */
@Configurable
public class Launcher implements Subsystem {
    // ---- Tunables (ticks/second) ----
    // goBILDA 6000rpm (1:1) motor = 28 ticks/rev, so free speed is ~2800 ticks/s.
    public static double NEAR_VELOCITY = 1500;
    public static double FAR_VELOCITY = 2100;
    /** How close to the target the wheel must be before {@link #isReady()} is true. */
    public static double READY_TOLERANCE = 50;

    public static PIDCoefficients VELOCITY_PID = new PIDCoefficients(0.0005, 0.0, 0.0);
    public static BasicFeedforwardParameters FEEDFORWARD = new BasicFeedforwardParameters(0.00036, 0.0, 0.03);

    // Must come AFTER the tunables above: Java runs static initializers top to bottom,
    // and the constructor reads VELOCITY_PID / FEEDFORWARD.
    @IgnoreConfigurable
    public static final Launcher INSTANCE = new Launcher();
    private Launcher() {}

    // Add .reversed() here if the wheel spins the wrong way.
    private final MotorEx motor = new MotorEx(RobotConfig.LAUNCHER).floatMode();

    private final ControlSystem controller = ControlSystem.builder()
            .velPid(VELOCITY_PID)
            .basicFF(FEEDFORWARD)
            .build();

    // ---- Commands ----
    // Spin-up commands finish once the wheel is up to speed, so they can be used directly in
    // sequences. They are factory methods (not fields) so Panels edits to the presets take
    // effect the next time an OpMode builds its commands.

    public Command spinUpNear() {
        return spinUpTo(NEAR_VELOCITY).named("Launcher.spinUpNear");
    }

    public Command spinUpFar() {
        return spinUpTo(FAR_VELOCITY).named("Launcher.spinUpFar");
    }

    /** Spins the flywheel to an arbitrary velocity; finishes when within {@link #READY_TOLERANCE}. */
    public Command spinUpTo(double ticksPerSecond) {
        return new RunToVelocity(controller, ticksPerSecond, READY_TOLERANCE).requires(this);
    }

    /** Finishes immediately; the wheel coasts down in the background. */
    public final Command stop = instant("Launcher.stop", () -> controller.setGoal(new KineticState()));

    // ---- State ----
    public double getTargetVelocity() {
        return controller.getGoal().getVelocity();
    }

    public double getVelocity() {
        return motor.getVelocity();
    }

    /** True when the flywheel is spinning and close enough to its target to shoot. */
    public boolean isReady() {
        return getTargetVelocity() > 0
                && Math.abs(getTargetVelocity() - getVelocity()) <= READY_TOLERANCE;
    }

    @Override
    public void periodic() {
        // Always run the controller so its measurement (used by RunToVelocity) stays fresh.
        double power = controller.calculate(motor.getState());
        // When stopped, coast down instead of actively braking the flywheel.
        motor.setPower(getTargetVelocity() == 0.0 ? 0.0 : power);
    }
}
