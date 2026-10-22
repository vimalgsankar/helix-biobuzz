package org.firstinspires.ftc.teamcode.pathing;

import static org.firstinspires.ftc.teamcode.pathing.PedroComponent.follower;

import com.pedropathing.paths.Path;

import dev.nextftc.core.commands.Command;

/**
 * NextFTC command that drives a Pedro Pathing 3 {@link Path}.
 *
 * Finishes once the follower is no longer busy: by default Pedro holds the end pose and
 * reports done once the robot has settled there. Per-path tweaks (speed limits, etc.)
 * belong on the path itself, e.g.
 * {@code path.with(Constants.foresightConfig.maxPathSpeed.at(0.5))}.
 */
public class FollowPath extends Command {
    private final Path path;

    public FollowPath(Path path) {
        this.path = path;
        named("FollowPath");
    }

    @Override
    public boolean isDone() {
        return !follower().isBusy();
    }

    @Override
    public void start() {
        follower().follow(path);
    }

    @Override
    public void stop(boolean interrupted) {
        if (interrupted) follower().stop();
    }
}
