package org.firstinspires.ftc.teamcode.autonomous;

import static org.firstinspires.ftc.teamcode.pathing.PedroComponent.follower;

import com.pedropathing.api.Paths;
import com.pedropathing.config.Modifier;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.pathing.FollowPath;
import org.firstinspires.ftc.teamcode.pathing.PedroComponent;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import dev.nextftc.core.commands.groups.SequentialGroup;
import dev.nextftc.ftc.NextFTCOpMode;
import dev.nextftc.ftc.components.BulkReadComponent;

/**
 * Drive-only test of the Pedro tuning, built from test_pedro.pp (Pedro Visualizer).
 *
 * Place the robot at (23.5, 118) facing 90° (+y) before pressing Start.
 */
@Autonomous(name = "Test Pedro Path", group = "Test")
public class TestPedroPath extends NextFTCOpMode {

    /** Fraction of top speed. Raise toward 1.0 once the path looks good. */
    private static final double SPEED = 0.6;

    private static final Pose START = new Pose(23.5, 118, Math.toRadians(90));

    private Path toLeft, toTop, curveAcross;

    public TestPedroPath() {
        addComponents(
                BulkReadComponent.INSTANCE,
                new PedroComponent(Constants::create)
        );
    }

    @Override
    public void onInit() {
        follower().setPose(START);

        Pose p1 = new Pose(16.055420711974115, 68.47876213592235);
        Pose p2 = new Pose(39.52103559870551, 117.412216828479);
        Pose p3 = new Pose(117.36245954692558, 120.02993527508094);

        toLeft = Paths.line(START, p1).tangent().with(speed());
        toTop = Paths.line(p1, p2).tangent().with(speed());
        curveAcross = Paths.curve(p2, new Pose(114, 96), p3)
                .linear(Math.toRadians(90), Math.toRadians(180))
                .with(speed());
    }

    @Override
    public void onStartButtonPressed() {
        new SequentialGroup(
                new FollowPath(toLeft),
                new FollowPath(toTop),
                new FollowPath(curveAcross)
        ).schedule();
    }

    @Override
    public void onUpdate() {
        Pose pose = follower().pose();
        telemetry.addData("Pose", "x=%.1f  y=%.1f  h=%.1f°",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Busy", follower().isBusy());
        telemetry.update();
    }

    private static Modifier speed() {
        return Constants.foresightConfig.maxPathSpeed.at(SPEED);
    }
}
