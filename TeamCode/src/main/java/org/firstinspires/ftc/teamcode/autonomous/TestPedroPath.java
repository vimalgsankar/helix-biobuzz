package org.firstinspires.ftc.teamcode.autonomous;

import static org.firstinspires.ftc.teamcode.pathing.PedroComponent.follower;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.pathing.PathFile;
import org.firstinspires.ftc.teamcode.pathing.PedroComponent;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import dev.nextftc.ftc.NextFTCOpMode;
import dev.nextftc.ftc.components.BulkReadComponent;

/**
 * Drive-only test of a Pedro Visualizer file, loaded from the hub at Init (see {@link PathFile}).
 *
 * Place the robot at the file's start point and heading before pressing Start.
 */
@Autonomous(name = "Test Pedro Path", group = "Test")
public class TestPedroPath extends NextFTCOpMode {

    private static final String FILE = "test_pedro.pp";
    /** Fraction of top speed. Raise toward 1.0 once the path looks good. */
    private static final double SPEED = 0.6;

    private PathFile pathFile;

    public TestPedroPath() {
        addComponents(
                BulkReadComponent.INSTANCE,
                new PedroComponent(Constants::create)
        );
    }

    @Override
    public void onInit() {
        pathFile = PathFile.load(FILE, Constants.foresightConfig.maxPathSpeed.at(SPEED));
        follower().setPose(pathFile.start);
    }

    @Override
    public void onWaitForStart() {
        telemetry.addData("File", "%s (%d paths)", FILE, pathFile.paths.size());
        telemetry.addData("Place robot at", "x=%.1f  y=%.1f  h=%.0f°",
                pathFile.start.x(), pathFile.start.y(), Math.toDegrees(pathFile.start.heading()));
        telemetry.update();
    }

    @Override
    public void onStartButtonPressed() {
        pathFile.followAll().schedule();
    }

    @Override
    public void onUpdate() {
        Pose pose = follower().pose();
        telemetry.addData("Pose", "x=%.1f  y=%.1f  h=%.1f°",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Busy", follower().isBusy());
        telemetry.update();
    }
}
