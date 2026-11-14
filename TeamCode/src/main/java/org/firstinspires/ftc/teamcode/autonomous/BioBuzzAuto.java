package org.firstinspires.ftc.teamcode.autonomous;

import static org.firstinspires.ftc.teamcode.pathing.PedroComponent.follower;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.commands.ScoringCommands;
import org.firstinspires.ftc.teamcode.pathing.FollowPath;
import org.firstinspires.ftc.teamcode.pathing.PedroComponent;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.delays.Delay;
import dev.nextftc.core.commands.groups.ParallelGroup;
import dev.nextftc.core.commands.groups.SequentialGroup;
import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.ftc.NextFTCOpMode;
import dev.nextftc.ftc.components.BulkReadComponent;

/**
 * BIOBUZZ autonomous routine, shared by both alliances.
 *
 * Plan: launch preloads into the HIVE -> collect POLLEN from a FLOWER -> launch it -> park.
 *
 * The routine is built from small, named steps in {@link #routine()}. To change the auto,
 * reorder / add / remove steps there; to move where the robot goes, edit {@link FieldPoses}.
 *
 * Concrete OpModes ({@link BlueBioBuzzAuto}, {@link RedBioBuzzAuto}) only pick the alliance.
 */
public abstract class BioBuzzAuto extends NextFTCOpMode {

    // ---- Tunables ----
    private static final int PRELOAD_COUNT = 3;
    private static final int COLLECTED_COUNT = 3;
    /** Speed limit (fraction of top speed) while sweeping a FLOWER, so the intake has time to grab. */
    private static final double COLLECT_SPEED = 0.4;
    /** Extra time at the end of the sweep to finish pulling elements in. */
    private static final double COLLECT_SETTLE_TIME = 0.3;

    private final Alliance alliance;
    private final FieldPoses poses;

    // Paths between the poses, built in onInit().
    private Path startToLaunch, launchToFlower, flowerSweep, flowerToLaunch, launchToPark;

    protected BioBuzzAuto(Alliance alliance) {
        this.alliance = alliance;
        this.poses = new FieldPoses(alliance);
        addComponents(
                new SubsystemComponent(Intake.INSTANCE, Transfer.INSTANCE, Launcher.INSTANCE),
                BulkReadComponent.INSTANCE,
                new PedroComponent(Constants::create)
        );
    }

    @Override
    public void onInit() {
        // Mirror telemetry to Panels as well as the Driver Station
        telemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        Launcher.INSTANCE.resetShotCount();
        Transfer.INSTANCE.resetFeedCount();
        follower().setPose(poses.start);

        startToLaunch  = line(poses.start, poses.launch);
        launchToFlower = line(poses.launch, poses.flowerApproach);
        flowerSweep    = line(poses.flowerApproach, poses.flowerCollect)
                .with(Constants.foresightConfig.maxPathSpeed.at(COLLECT_SPEED));
        flowerToLaunch = line(poses.flowerCollect, poses.launch);
        launchToPark   = line(poses.launch, poses.park);
    }

    @Override
    public void onStartButtonPressed() {
        routine().schedule();
    }

    // ---------------------------------------------------------------- Routine

    private Command routine() {
        return new SequentialGroup(
                scorePreloads(),
                collectFromFlower(),
                returnAndScore(COLLECTED_COUNT),
                park()
        );
    }

    /** Drive to the launch spot while the flywheel spins up, then empty the robot. */
    private Command scorePreloads() {
        return new SequentialGroup(
                new ParallelGroup(
                        new FollowPath(startToLaunch),
                        Launcher.INSTANCE.spinUpNear()
                ),
                ScoringCommands.launchMany(PRELOAD_COUNT)
        );
    }

    /** Line up with the FLOWER, then sweep through it slowly with the intake running. */
    private Command collectFromFlower() {
        return new SequentialGroup(
                new ParallelGroup(
                        new FollowPath(launchToFlower),
                        Launcher.INSTANCE.stop // save battery while away from the HIVE
                ),
                Intake.INSTANCE.collect,
                new FollowPath(flowerSweep),
                new Delay(COLLECT_SETTLE_TIME),
                Intake.INSTANCE.stop
        );
    }

    /** Drive back to the launch spot while spinning up, then fire what we collected. */
    private Command returnAndScore(int count) {
        return new SequentialGroup(
                new ParallelGroup(
                        new FollowPath(flowerToLaunch),
                        Launcher.INSTANCE.spinUpNear()
                ),
                ScoringCommands.launchMany(count)
        );
    }

    /** Shut everything down while driving to the park spot. */
    private Command park() {
        return new ParallelGroup(
                new FollowPath(launchToPark),
                ScoringCommands.stopMechanisms()
        );
    }

    // ---------------------------------------------------------------- Helpers

    /** Straight line between two poses, turning smoothly from the start heading to the end heading. */
    private static Path line(Pose from, Pose to) {
        return Paths.line(from, to).linear(from, to);
    }

    // ---------------------------------------------------------------- Telemetry

    @Override
    public void onUpdate() {
        Pose pose = follower().pose();
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Pose", "x=%.1f  y=%.1f  h=%.1f°",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Flywheel", "%.0f / %.0f",
                Launcher.INSTANCE.getVelocity(), Launcher.INSTANCE.getTargetVelocity());
        telemetry.addData("Balls launched", Launcher.INSTANCE.getShotCount());
        telemetry.addData("Balls fed (feeder est.)", Transfer.INSTANCE.getEstimatedBallsFed());
        telemetry.update();
    }
}
