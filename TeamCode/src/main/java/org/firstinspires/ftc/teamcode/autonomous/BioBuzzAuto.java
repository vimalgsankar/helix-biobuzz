package org.firstinspires.ftc.teamcode.autonomous;

import static dev.nextftc.extensions.pedro.PedroComponent.follower;

import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;

import org.firstinspires.ftc.teamcode.commands.ScoringCommands;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.delays.Delay;
import dev.nextftc.core.commands.groups.ParallelGroup;
import dev.nextftc.core.commands.groups.SequentialGroup;
import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.extensions.pedro.FollowPath;
import dev.nextftc.extensions.pedro.PedroComponent;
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
    /** Max drive power while sweeping through the FLOWER, so the intake has time to grab. */
    private static final double COLLECT_DRIVE_POWER = 0.4;
    /** Extra time at the end of the sweep to finish pulling elements in. */
    private static final double COLLECT_SETTLE_TIME = 0.3;

    private final Alliance alliance;

    // Alliance-corrected poses and the paths between them, built in onInit().
    private Pose start, launch, flowerApproach, flowerCollect, park;
    private PathChain startToLaunch, launchToFlower, flowerSweep, flowerToLaunch, launchToPark;

    protected BioBuzzAuto(Alliance alliance) {
        this.alliance = alliance;
        addComponents(
                new SubsystemComponent(Intake.INSTANCE, Transfer.INSTANCE, Launcher.INSTANCE),
                BulkReadComponent.INSTANCE,
                new PedroComponent(Constants::createFollower)
        );
    }

    @Override
    public void onInit() {
        start          = alliance.apply(FieldPoses.START);
        launch         = alliance.apply(FieldPoses.LAUNCH);
        flowerApproach = alliance.apply(FieldPoses.FLOWER_APPROACH);
        flowerCollect  = alliance.apply(FieldPoses.FLOWER_COLLECT);
        park           = alliance.apply(FieldPoses.PARK);

        follower().setStartingPose(start);

        startToLaunch  = line(start, launch);
        launchToFlower = line(launch, flowerApproach);
        flowerSweep    = line(flowerApproach, flowerCollect);
        flowerToLaunch = line(flowerCollect, launch);
        launchToPark   = line(launch, park);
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
                        new FollowPath(startToLaunch, true),
                        Launcher.INSTANCE.spinUpNear()
                ),
                ScoringCommands.launchMany(PRELOAD_COUNT)
        );
    }

    /** Line up with the FLOWER, then sweep through it slowly with the intake running. */
    private Command collectFromFlower() {
        return new SequentialGroup(
                new ParallelGroup(
                        new FollowPath(launchToFlower, true),
                        Launcher.INSTANCE.stop // save battery while away from the HIVE
                ),
                Intake.INSTANCE.collect,
                new FollowPath(flowerSweep, true, COLLECT_DRIVE_POWER),
                new Delay(COLLECT_SETTLE_TIME),
                Intake.INSTANCE.stop
        );
    }

    /** Drive back to the launch spot while spinning up, then fire what we collected. */
    private Command returnAndScore(int count) {
        return new SequentialGroup(
                new ParallelGroup(
                        new FollowPath(flowerToLaunch, true),
                        Launcher.INSTANCE.spinUpNear()
                ),
                ScoringCommands.launchMany(count)
        );
    }

    /** Shut everything down while driving to the park spot. */
    private Command park() {
        return new ParallelGroup(
                new FollowPath(launchToPark, true),
                ScoringCommands.stopMechanisms()
        );
    }

    // ---------------------------------------------------------------- Helpers

    /** Straight line between two poses, turning smoothly from the start heading to the end heading. */
    private static PathChain line(Pose from, Pose to) {
        return follower().pathBuilder()
                .addPath(new BezierLine(from, to))
                .setLinearHeadingInterpolation(from.getHeading(), to.getHeading())
                .build();
    }

    // ---------------------------------------------------------------- Telemetry

    @Override
    public void onUpdate() {
        Pose pose = follower().getPose();
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Pose", "x=%.1f  y=%.1f  h=%.1f°",
                pose.getX(), pose.getY(), Math.toDegrees(pose.getHeading()));
        telemetry.addData("Flywheel", "%.0f / %.0f",
                Launcher.INSTANCE.getVelocity(), Launcher.INSTANCE.getTargetVelocity());
        telemetry.update();
    }
}
