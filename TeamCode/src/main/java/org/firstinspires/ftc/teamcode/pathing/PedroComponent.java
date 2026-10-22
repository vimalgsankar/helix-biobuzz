package org.firstinspires.ftc.teamcode.pathing;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.function.Function;

import dev.nextftc.core.components.Component;
import dev.nextftc.ftc.ActiveOpMode;

/**
 * NextFTC component that owns the Pedro Pathing 3 {@link Follower} for an OpMode.
 *
 * Add it with {@code addComponents(new PedroComponent(Constants::create))}; it creates the
 * follower at init, updates it every loop, and stops it when the OpMode ends.
 * Anywhere else, grab the follower with {@link #follower()}.
 *
 * (NextFTC's own Pedro extension targets Pedro 2, whose API Pedro 3 replaced, so this small
 * class stands in for it.)
 */
public class PedroComponent implements Component {
    private static Follower follower;

    private final Function<HardwareMap, Follower> followerFactory;

    public PedroComponent(Function<HardwareMap, Follower> followerFactory) {
        this.followerFactory = followerFactory;
    }

    /** The active OpMode's follower. */
    public static Follower follower() {
        if (follower == null) {
            throw new IllegalStateException("Follower not initialized! Add a PedroComponent to your OpMode.");
        }
        return follower;
    }

    @Override
    public void preInit() {
        follower = followerFactory.apply(ActiveOpMode.hardwareMap());
    }

    // Updating during init keeps the localizer (and its pose telemetry) live before start.
    @Override
    public void preWaitForStart() {
        follower.update();
    }

    @Override
    public void preUpdate() {
        follower.update();
    }

    @Override
    public void preStop() {
        follower.stop();
    }

    @Override
    public void postStop() {
        follower = null;
    }
}
