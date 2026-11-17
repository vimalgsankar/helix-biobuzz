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

    // ---- Shot detection (ticks/second) ----
    // A ball passing through the flywheel steals energy, so the velocity "tanks" briefly.
    // A shot is counted when the wheel was at speed and then drops more than SHOT_DIP below
    // its target; the detector re-arms once the wheel climbs back within SHOT_REARM.
    // Watch "Flywheel actual" in Panels while shooting: set SHOT_DIP to about half the dip a
    // ball causes, and keep it well above the normal wobble at speed.
    public static double SHOT_DIP = 150;
    public static double SHOT_REARM = 75;

    // Raised 2026-11-14: wheel sat ~15% under target and sagged to ~75% while shooting, so kP is
    // 5x higher, a small kI removes the steady offset, and kV/kS are slightly up. Tune in Panels.
    public static PIDCoefficients VELOCITY_PID = new PIDCoefficients(0.0025, 0.0003, 0.0);
    public static BasicFeedforwardParameters FEEDFORWARD = new BasicFeedforwardParameters(0.00038, 0.0, 0.05);

    // Must come AFTER the tunables above: Java runs static initializers top to bottom,
    // and the constructor reads VELOCITY_PID / FEEDFORWARD.
    @IgnoreConfigurable
    public static final Launcher INSTANCE = new Launcher();
    private Launcher() {}

    // Reversed: the wheel spun the wrong way unreversed. Remove .reversed() to flip it back.
    private final MotorEx motor = new MotorEx(RobotConfig.LAUNCHER).reversed().floatMode();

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

    /**
     * Finishes immediately; the wheel coasts down in the background. Requires the launcher so
     * it also cancels an in-progress spin-up (otherwise that command keeps waiting for speed).
     */
    public final Command stop = instant("Launcher.stop", () -> controller.setGoal(new KineticState()))
            .requires(this);

    // ---- State ----
    public double getTargetVelocity() {
        return controller.getGoal().getVelocity();
    }

    public double getVelocity() {
        try {
            return motor.getVelocity();
        } catch (RuntimeException e) {
            return 0.0;
        }
    }

    /** True when the flywheel is spinning and close enough to its target to shoot. */
    public boolean isReady() {
        return getTargetVelocity() > 0
                && Math.abs(getTargetVelocity() - getVelocity()) <= READY_TOLERANCE;
    }

    // ---- Shot counter ----
    private int shotCount = 0;
    private boolean shotArmed = false;
    private boolean inDip = false;
    private double armedTarget = 0.0;
    private long lastShotNanos = 0;
    private double lastDip = 0.0;
    /** Lowest velocity (ticks/s) reached during the most recent shot; NaN if none yet. */
    private double lastShotMinVelocity = Double.NaN;
    /** Lowest velocity (ticks/s) reached during any shot since {@link #resetMinVelocity()}. */
    private double lowestShotVelocity = Double.NaN;

    /** Balls launched since the last reset, counted from flywheel velocity dips. */
    public int getShotCount() {
        return shotCount;
    }

    /** {@link System#nanoTime()} of the last detected shot (0 if none yet). */
    public long getLastShotNanos() {
        return lastShotNanos;
    }

    /** Deepest drop below target (ticks/s) seen during the most recent shot, for tuning SHOT_DIP. */
    public double getLastDip() {
        return lastDip;
    }

    /** Lowest velocity (ticks/s) the wheel dipped to on the last shot, NaN if no shot yet. */
    public double getLastShotMinVelocity() {
        return lastShotMinVelocity;
    }

    /** Lowest velocity (ticks/s) of any shot since the last reset, NaN if no shot yet. */
    public double getLowestShotVelocity() {
        return lowestShotVelocity;
    }

    /** Clears the min-velocity readouts (shot count is kept). */
    public void resetMinVelocity() {
        lastShotMinVelocity = Double.NaN;
        lowestShotVelocity = Double.NaN;
    }

    private void recordShotVelocity(double velocity) {
        if (Double.isNaN(lastShotMinVelocity) || velocity < lastShotMinVelocity) lastShotMinVelocity = velocity;
        if (Double.isNaN(lowestShotVelocity) || velocity < lowestShotVelocity) lowestShotVelocity = velocity;
    }

    public void resetShotCount() {
        shotCount = 0;
        shotArmed = false;
        inDip = false;
        lastShotNanos = 0;
        lastDip = 0.0;
    }

    private void updateShotDetector() {
        double target = getTargetVelocity();
        double velocity = getVelocity();
        double error = target - velocity; // positive = slower than target

        // A new target (spin-up, preset change, stop) means the wheel is supposed to be off
        // speed, so don't count until it has settled at the new target.
        if (target <= 0 || target != armedTarget) {
            shotArmed = false;
            inDip = false;
            armedTarget = target;
        }
        if (target <= 0) return;

        if (shotArmed) {
            if (error > SHOT_DIP) {
                shotCount++;
                lastShotNanos = System.nanoTime();
                lastDip = error;
                lastShotMinVelocity = Double.NaN; // new shot: start its minimum fresh
                recordShotVelocity(velocity);
                shotArmed = false;
                inDip = true;
            }
        } else {
            if (inDip) {
                if (error > lastDip) lastDip = error; // follow the dip to its bottom
                recordShotVelocity(velocity);
            }
            if (error < SHOT_REARM) {
                shotArmed = true;
                inDip = false;
            }
        }
    }

    // ---- Diagnostics ----
    private String hardwareError = null;

    /** Null if the flywheel motor is reachable, otherwise why not. */
    public String getHardwareError() {
        return hardwareError;
    }

    @Override
    public void periodic() {
        // A missing/removed flywheel motor must not throw here: SubsystemComponent runs every
        // subsystem's periodic in the same loop, so one exception kills the whole OpMode
        // (feeders included).
        try {
            // Always run the controller so its measurement (used by RunToVelocity) stays fresh.
            double power = controller.calculate(motor.getState());
            // When stopped, coast down instead of actively braking the flywheel.
            motor.setPower(getTargetVelocity() == 0.0 ? 0.0 : power);
            hardwareError = null;
        } catch (RuntimeException e) {
            hardwareError = "'" + RobotConfig.LAUNCHER + "': " + e.getMessage();
            return;
        }
        updateShotDetector();
    }
}
