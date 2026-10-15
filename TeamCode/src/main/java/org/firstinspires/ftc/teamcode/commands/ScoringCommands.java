package org.firstinspires.ftc.teamcode.commands;

import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.delays.Delay;
import dev.nextftc.core.commands.delays.WaitUntil;
import dev.nextftc.core.commands.groups.ParallelGroup;
import dev.nextftc.core.commands.groups.SequentialGroup;

/**
 * Multi-subsystem actions shared by TeleOp and Autonomous.
 *
 * Each method returns a NEW command, so it is safe to use the same action several times
 * inside one auto routine.
 */
public final class ScoringCommands {
    private ScoringCommands() {}

    // ---- Tunables (seconds) ----
    /** How long the transfer runs to push ONE element through the flywheel. */
    public static final double FEED_TIME = 0.25;
    /** Pause between shots so the flywheel can recover speed. */
    public static final double RECOVERY_TIME = 0.15;
    /** Give up waiting for flywheel speed after this long and shoot anyway. */
    public static final double SPIN_UP_TIMEOUT = 1.5;

    /** Waits for the flywheel (with a timeout), then feeds a single element. */
    public static Command launchOne() {
        return new SequentialGroup(
                new WaitUntil(Launcher.INSTANCE::isReady).endAfter(SPIN_UP_TIMEOUT),
                Transfer.INSTANCE.feed,
                new Delay(FEED_TIME),
                Transfer.INSTANCE.stop
        ).named("launchOne");
    }

    /** Fires {@code count} elements back to back. Assumes the flywheel is already spinning. */
    public static Command launchMany(int count) {
        Command[] shots = new Command[count * 2];
        for (int i = 0; i < count; i++) {
            shots[2 * i] = launchOne();
            shots[2 * i + 1] = new Delay(RECOVERY_TIME);
        }
        return new SequentialGroup(shots).named("launchMany(" + count + ")");
    }

    /** Spits everything back out (clears jams / extra elements). */
    public static Command ejectAll() {
        return new ParallelGroup(Intake.INSTANCE.eject, Transfer.INSTANCE.reverse).named("ejectAll");
    }

    /** Stops every mechanism (not the drivetrain). */
    public static Command stopMechanisms() {
        return new ParallelGroup(
                Intake.INSTANCE.stop,
                Transfer.INSTANCE.stop,
                Launcher.INSTANCE.stop
        ).named("stopMechanisms");
    }
}
