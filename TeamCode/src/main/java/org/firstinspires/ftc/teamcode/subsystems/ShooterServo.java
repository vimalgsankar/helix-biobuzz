package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.IgnoreConfigurable;

import org.firstinspires.ftc.teamcode.config.RobotConfig;

import dev.nextftc.core.commands.Command;
import dev.nextftc.core.subsystems.Subsystem;
import dev.nextftc.hardware.impl.ServoEx;

/**
 * Positional servo on the shooter that sets the shot for big (nectar) vs small (pollen) balls.
 *
 * TeleOp moves it automatically to {@link #SMALL_BALL_POSITION} or {@link #BIG_BALL_POSITION}
 * for the next ball in its queue. The operator can still nudge it with the dpad; a nudge holds
 * until the next ball needs a different position.
 */
@Configurable
public class ShooterServo implements Subsystem {
    // ---- Tunables (servo position 0-1) ----
    /** Position the servo goes to when an OpMode starts (0.4 = the least-extended value tried so far). */
    public static double START_POSITION = 0.4;
    // Measured with the "Shooter Servo Position" OpMode (2026-11-13).
    /** Position for small balls (yellow pollen). */
    public static double SMALL_BALL_POSITION = 0.41;
    /** Position for big balls (red / blue nectar). */
    public static double BIG_BALL_POSITION = 0.0;
    /** Dpad up/down step. */
    public static double COARSE_STEP = 0.05;
    /** Dpad right/left step. */
    public static double FINE_STEP = 0.01;

    // Must come AFTER the tunables above (static initializers run top to bottom).
    @IgnoreConfigurable
    public static final ShooterServo INSTANCE = new ShooterServo();
    private ShooterServo() {}

    private final ServoEx servo = new ServoEx(RobotConfig.SHOOTER_SERVO);

    private double position = START_POSITION;

    // ---- Commands ----
    public final Command coarseUp   = instant("ShooterServo.coarseUp",   () -> nudge(COARSE_STEP)).requires(this);
    public final Command coarseDown = instant("ShooterServo.coarseDown", () -> nudge(-COARSE_STEP)).requires(this);
    public final Command fineUp     = instant("ShooterServo.fineUp",     () -> nudge(FINE_STEP)).requires(this);
    public final Command fineDown   = instant("ShooterServo.fineDown",   () -> nudge(-FINE_STEP)).requires(this);

    private void nudge(double delta) {
        position = clip(position + delta);
    }

    private static double clip(double p) {
        return Math.max(0.0, Math.min(1.0, p));
    }

    /** Back to {@link #START_POSITION}. Call at OpMode init (this singleton outlives OpModes). */
    public void reset() {
        position = clip(START_POSITION);
    }

    /** Goes straight to a position, e.g. {@link #positionFor} the next ball. */
    public void goTo(double target) {
        position = clip(target);
    }

    /** The position for this ball's size. */
    public static double positionFor(BallSensor.Ball ball) {
        return ball == BallSensor.Ball.POLLEN ? SMALL_BALL_POSITION : BIG_BALL_POSITION;
    }

    // ---- State ----
    public double getTargetPosition() {
        return position;
    }

    @Override
    public void periodic() {
        try {
            servo.setPosition(position);
        } catch (RuntimeException e) {
            // Servo missing from the hardware config: don't kill the whole OpMode loop.
        }
    }
}
