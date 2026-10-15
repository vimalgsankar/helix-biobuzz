package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.commands.ScoringCommands;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

import dev.nextftc.core.components.BindingsComponent;
import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.ftc.GamepadEx;
import dev.nextftc.ftc.Gamepads;
import dev.nextftc.ftc.NextFTCOpMode;
import dev.nextftc.ftc.components.BulkReadComponent;
import dev.nextftc.hardware.driving.DriverControlledCommand;

/**
 * Two-driver TeleOp for BIOBUZZ.
 *
 * <pre>
 * GAMEPAD 1 (driver)                     GAMEPAD 2 (operator)
 *   left stick    drive / strafe           right trigger  hold to intake
 *   right stick X turn                     left trigger   hold to eject (intake + transfer)
 *   right bumper  hold for slow mode       A              spin up flywheel (near)
 *   back          toggle field-centric     B              spin up flywheel (far)
 *   start         reset heading            X              stop flywheel
 *                                          right bumper   launch one
 *                                          Y              launch three
 * </pre>
 *
 * To change a control, edit {@link #bindDriverControls()} / {@link #bindOperatorControls()}.
 */
@TeleOp(name = "BioBuzz TeleOp", group = "Competition")
public class BioBuzzTeleOp extends NextFTCOpMode {

    // ---- Tunables ----
    private static final double SLOW_MODE_SCALE = 0.35;
    private static final double STICK_DEADZONE = 0.05;
    private static final double TRIGGER_THRESHOLD = 0.2;
    private static final int LAUNCH_BURST_COUNT = 3;

    private final MecanumDrive drive = MecanumDrive.INSTANCE;
    private DriverControlledCommand driveCommand;
    // Robot-centric by default: field-centric only makes sense once the heading is reset
    // with the robot facing away from the driver (the IMU heading after auto is arbitrary).
    private boolean fieldCentric = false;

    public BioBuzzTeleOp() {
        addComponents(
                new SubsystemComponent(Intake.INSTANCE, Transfer.INSTANCE, Launcher.INSTANCE),
                BulkReadComponent.INSTANCE,
                BindingsComponent.INSTANCE
        );
    }

    @Override
    public void onStartButtonPressed() {
        startDriving();
        bindDriverControls();
        bindOperatorControls();
    }

    // ---------------------------------------------------------------- Driver (gamepad 1)

    private void bindDriverControls() {
        GamepadEx driver = Gamepads.gamepad1();

        driver.rightBumper()
                .whenBecomesTrue(() -> driveCommand.setScalar(SLOW_MODE_SCALE))
                .whenBecomesFalse(() -> driveCommand.setScalar(1.0));

        driver.back().whenBecomesTrue(() -> {
            fieldCentric = !fieldCentric;
            startDriving();
        });

        driver.start().whenBecomesTrue(drive::resetHeading);
    }

    /** (Re)creates the drive command, e.g. after switching between robot/field-centric. */
    private void startDriving() {
        if (driveCommand != null) driveCommand.cancel();

        GamepadEx driver = Gamepads.gamepad1();
        driveCommand = drive.driverControlled(
                driver.leftStickY().deadZone(STICK_DEADZONE).negate(), // stick up is negative
                driver.leftStickX().deadZone(STICK_DEADZONE),
                driver.rightStickX().deadZone(STICK_DEADZONE),
                fieldCentric
        );
        driveCommand.schedule();
    }

    // ---------------------------------------------------------------- Operator (gamepad 2)

    private void bindOperatorControls() {
        GamepadEx operator = Gamepads.gamepad2();

        // Intake / eject while held
        operator.rightTrigger().greaterThan(TRIGGER_THRESHOLD)
                .whenBecomesTrue(Intake.INSTANCE.collect)
                .whenBecomesFalse(Intake.INSTANCE.stop);
        operator.leftTrigger().greaterThan(TRIGGER_THRESHOLD)
                .whenBecomesTrue(ScoringCommands.ejectAll())
                .whenBecomesFalse(ScoringCommands.stopMechanisms());

        // Flywheel
        operator.a().whenBecomesTrue(Launcher.INSTANCE.spinUpNear());
        operator.b().whenBecomesTrue(Launcher.INSTANCE.spinUpFar());
        operator.x().whenBecomesTrue(Launcher.INSTANCE.stop);

        // Launching
        operator.rightBumper().whenBecomesTrue(ScoringCommands.launchOne());
        operator.y().whenBecomesTrue(ScoringCommands.launchMany(LAUNCH_BURST_COUNT));
    }

    // ---------------------------------------------------------------- Telemetry

    @Override
    public void onUpdate() {
        telemetry.addData("Drive mode", fieldCentric ? "FIELD-centric" : "ROBOT-centric");
        telemetry.addData("Heading (deg)", "%.1f", drive.getHeadingDegrees());
        telemetry.addData("Flywheel target", "%.0f", Launcher.INSTANCE.getTargetVelocity());
        telemetry.addData("Flywheel actual", "%.0f", Launcher.INSTANCE.getVelocity());
        telemetry.addData("Flywheel ready", Launcher.INSTANCE.isReady());
        telemetry.addData("Intake power", Intake.INSTANCE.getPower());
        telemetry.addData("Transfer power", Transfer.INSTANCE.getPower());
        telemetry.update();
    }
}
