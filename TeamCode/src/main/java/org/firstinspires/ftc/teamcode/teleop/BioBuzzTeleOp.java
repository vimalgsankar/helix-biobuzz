package org.firstinspires.ftc.teamcode.teleop;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.ShooterServo;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

import java.util.Locale;
import java.util.function.Supplier;

import dev.nextftc.core.components.BindingsComponent;
import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.ftc.GamepadEx;
import dev.nextftc.ftc.Gamepads;
import dev.nextftc.ftc.NextFTCOpMode;
import dev.nextftc.ftc.components.BulkReadComponent;
import dev.nextftc.hardware.driving.DriverControlledCommand;

/**
 * Simple TeleOp for BIOBUZZ. Gamepad 1 drives; either gamepad runs the mechanisms.
 *
 * <pre>
 *   left stick     drive / strafe          X   toggle intake IN  (press again = stop)
 *   right stick X  turn                    B   toggle intake OUT (press again = stop)
 *   right bumper   hold for slow mode      right trigger  HOLD to shoot
 *   back           toggle field-centric
 *   start          reset heading
 *   dpad left      ball size override: SMALL (ShooterServo.SMALL_BALL_POSITION)
 *   dpad right     ball size override: BIG   (ShooterServo.BIG_BALL_POSITION)
 *   dpad up/down   flywheel target rpm +/- RPM_STEP (also applies mid-shot)
 *   Y              reset the "min rpm during shots" readout
 * </pre>
 *
 * Shooting spins the flywheel and runs the intake IN (the intake motor is also the transfer
 * that pushes balls to the feeders); the feeders start once the flywheel is up to speed.
 * Releasing the trigger stops the flywheel and feeders and puts the intake back the way it
 * was: OUT stays OUT, IN stays IN, STOPPED stays STOPPED -- except that shooting that began
 * while STOPPED leaves the intake IN (shooting made it intake).
 */
@TeleOp(name = "BioBuzz TeleOp", group = "Competition")
public class BioBuzzTeleOp extends NextFTCOpMode {

    // ---- Tunables ----
    private static final double SLOW_MODE_SCALE = 0.35;
    private static final double STICK_DEADZONE = 0.05;
    private static final double TRIGGER_THRESHOLD = 0.2;
    /** Blend of linear (0) and cubic (1) stick response: gentler near center, full at the end. */
    private static final double STICK_CUBIC_BLEND = 0.6;
    /** Max change of a drive input per second when speeding up / slowing down (full range = 1). */
    private static final double ACCEL_PER_S = 4.0;
    private static final double DECEL_PER_S = 8.0;
    private static final double FEED_FALLBACK_S = 2.0;
    private static final double FLYWHEEL_TICKS_PER_REV = 28.0; // goBILDA 6000rpm (1:1)
    private static final double RPM_STEP = 100.0;
    private static final double MAX_RPM = 6000.0;

    /** Flywheel target while shooting (rpm); starts at Launcher.NEAR_VELOCITY, dpad up/down adjusts. */
    private double targetRpm;

    private enum IntakeMode { STOPPED, IN, OUT }

    private final MecanumDrive drive = MecanumDrive.INSTANCE;
    private DriverControlledCommand driveCommand;
    private boolean fieldCentric = false;
    private boolean slowMode = false;

    private IntakeMode intakeMode = IntakeMode.STOPPED;
    private boolean shooting = false;
    private final ElapsedTime shootTimer = new ElapsedTime();
    /** Read-only view of the flywheel motor, for diagnostics. */
    private DcMotorEx flywheelProbe;

    public BioBuzzTeleOp() {
        addComponents(
                new SubsystemComponent(Intake.INSTANCE, Transfer.INSTANCE, Launcher.INSTANCE,
                        ShooterServo.INSTANCE),
                BulkReadComponent.INSTANCE,
                BindingsComponent.INSTANCE
        );
    }

    @Override
    public void onInit() {
        ShooterServo.INSTANCE.reset();
        Launcher.INSTANCE.resetMinVelocity();
        targetRpm = toRpm(Launcher.NEAR_VELOCITY);
        telemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        try {
            flywheelProbe = hardwareMap.get(DcMotorEx.class, RobotConfig.LAUNCHER);
        } catch (RuntimeException e) {
            flywheelProbe = null;
        }
        telemetry.addLine("BioBuzz TeleOp ready - press START");
        telemetry.update();
    }

    @Override
    public void onStartButtonPressed() {
        startDriving();

        GamepadEx driver = Gamepads.gamepad1();
        driver.rightBumper()
                .whenBecomesTrue(() -> { slowMode = true; driveCommand.setScalar(SLOW_MODE_SCALE); })
                .whenBecomesFalse(() -> { slowMode = false; driveCommand.setScalar(1.0); });
        driver.back().whenBecomesTrue(() -> {
            fieldCentric = !fieldCentric;
            startDriving();
        });
        driver.start().whenBecomesTrue(drive::resetHeading);

        for (GamepadEx pad : new GamepadEx[]{Gamepads.gamepad1(), Gamepads.gamepad2()}) {
            pad.x().whenBecomesTrue(() -> toggleIntake(IntakeMode.IN));
            pad.dpadUp().whenBecomesTrue(() -> adjustTargetRpm(RPM_STEP));
            pad.dpadDown().whenBecomesTrue(() -> adjustTargetRpm(-RPM_STEP));
            pad.y().whenBecomesTrue(Launcher.INSTANCE::resetMinVelocity);
            pad.dpadLeft().whenBecomesTrue(() -> selectBall(false));
            pad.dpadRight().whenBecomesTrue(() -> selectBall(true));
            pad.b().whenBecomesTrue(() -> toggleIntake(IntakeMode.OUT));
            pad.rightTrigger().greaterThan(TRIGGER_THRESHOLD)
                    .whenBecomesTrue(this::startShooting)
                    .whenBecomesFalse(this::stopShooting);
        }
    }

    // ---------------------------------------------------------------- Driving

    /** (Re)creates the drive command, e.g. after switching between robot/field-centric. */
    private void startDriving() {
        if (driveCommand != null) driveCommand.cancel();

        GamepadEx driver = Gamepads.gamepad1();
        Supplier<Double> forward = driver.leftStickY().deadZone(STICK_DEADZONE).negate(); // up = negative
        Supplier<Double> strafe = driver.leftStickX().deadZone(STICK_DEADZONE);
        Supplier<Double> turn = driver.rightStickX().deadZone(STICK_DEADZONE);

        driveCommand = drive.driverControlled(
                smoothed(forward), smoothed(strafe), smoothed(turn), fieldCentric);
        if (slowMode) driveCommand.setScalar(SLOW_MODE_SCALE);
        driveCommand.schedule();
    }

    /** Stick curve plus a slew-rate limit so the robot ramps instead of jerking. */
    private static Supplier<Double> smoothed(Supplier<Double> raw) {
        final double[] state = {0.0, System.nanoTime()};
        return () -> {
            double x = raw.get();
            double target = (1 - STICK_CUBIC_BLEND) * x + STICK_CUBIC_BLEND * x * x * x;

            long now = System.nanoTime();
            double dt = Math.min((now - state[1]) / 1e9, 0.1);
            state[1] = now;

            double current = state[0];
            boolean speedingUp = Math.abs(target) > Math.abs(current) && target * current >= 0;
            double maxStep = (speedingUp ? ACCEL_PER_S : DECEL_PER_S) * dt;
            double step = Math.max(-maxStep, Math.min(maxStep, target - current));
            state[0] = current + step;
            return state[0];
        };
    }

    // ---------------------------------------------------------------- Intake / shooting

    private static double toRpm(double ticksPerSecond) {
        return ticksPerSecond * 60.0 / FLYWHEEL_TICKS_PER_REV;
    }

    private static double toTicksPerSecond(double rpm) {
        return rpm * FLYWHEEL_TICKS_PER_REV / 60.0;
    }

    private void adjustTargetRpm(double delta) {
        targetRpm = Math.max(0.0, Math.min(MAX_RPM, targetRpm + delta));
        if (shooting) Launcher.INSTANCE.spinUpTo(toTicksPerSecond(targetRpm)).schedule();
    }

    private String ballSize = "none (servo at start position)";

    /** Manual ball-size override: moves the shooter servo to the configured position. */
    private void selectBall(boolean big) {
        ballSize = big ? "BIG" : "SMALL";
        ShooterServo.INSTANCE.goTo(big ? ShooterServo.BIG_BALL_POSITION : ShooterServo.SMALL_BALL_POSITION);
    }

    private void toggleIntake(IntakeMode mode) {
        intakeMode = (intakeMode == mode) ? IntakeMode.STOPPED : mode;
        applyIntake();
    }

    private void applyIntake() {
        // While shooting the intake must run IN regardless of the chosen mode.
        IntakeMode effective = shooting ? IntakeMode.IN : intakeMode;
        switch (effective) {
            case IN:  Intake.INSTANCE.collect.schedule(); break;
            case OUT: Intake.INSTANCE.eject.schedule();   break;
            default:  Intake.INSTANCE.stop.schedule();    break;
        }
    }

    private void startShooting() {
        if (shooting) return;
        shooting = true;
        shootTimer.reset();
        Launcher.INSTANCE.spinUpTo(toTicksPerSecond(targetRpm)).schedule();
        applyIntake();
    }

    private void stopShooting() {
        if (!shooting) return;
        shooting = false;
        Launcher.INSTANCE.stop.schedule();
        Transfer.INSTANCE.stop.schedule();
        // Shooting drove the intake IN, so a STOPPED intake stays IN; OUT goes back to OUT.
        if (intakeMode == IntakeMode.STOPPED) intakeMode = IntakeMode.IN;
        applyIntake();
    }

    private static String formatRpm(double ticksPerSecond) {
        return Double.isNaN(ticksPerSecond) ? "-" : String.format(Locale.US, "%.0f", toRpm(ticksPerSecond));
    }

    // ---------------------------------------------------------------- Loop

    @Override
    public void onUpdate() {
        Launcher launcher = Launcher.INSTANCE;

        // Feeders start once the flywheel is at speed, or after a short wait so a flywheel that
        // never reaches speed can't also keep the feeders from ever running.
        if (shooting && !Transfer.INSTANCE.isFeeding()
                && (launcher.isReady() || shootTimer.seconds() > FEED_FALLBACK_S)) {
            Transfer.INSTANCE.feed.schedule();
        }

        double target = launcher.getTargetVelocity();
        telemetry.addData("Shooting", shooting ? (launcher.isReady() ? "FIRING" : "spinning up") : "no");
        telemetry.addData("Intake", (shooting ? "IN (shooting)" : intakeMode.name())
                + String.format(Locale.US, "  power %.2f", Intake.INSTANCE.getPower()));
        telemetry.addData("Flywheel", target <= 0 ? "OFF"
                : String.format(Locale.US, "%.0f / %.0f rpm",
                        launcher.getVelocity() * 60.0 / FLYWHEEL_TICKS_PER_REV,
                        target * 60.0 / FLYWHEEL_TICKS_PER_REV));
        if (flywheelProbe != null) {
            try {
                telemetry.addData("Flywheel motor", String.format(Locale.US,
                        "power %.2f, %.2f A, %.0f ticks/s, enc %d",
                        flywheelProbe.getPower(), flywheelProbe.getCurrent(CurrentUnit.AMPS),
                        flywheelProbe.getVelocity(), flywheelProbe.getCurrentPosition()));
            } catch (RuntimeException e) {
                telemetry.addData("Flywheel motor", "read failed: " + e.getMessage());
            }
        }
        telemetry.addData("Target rpm", String.format(Locale.US, "%.0f  (dpad up/down)", targetRpm));
        telemetry.addData("Min rpm last shot", formatRpm(launcher.getLastShotMinVelocity()));
        telemetry.addData("Min rpm all shots", formatRpm(launcher.getLowestShotVelocity())
                + "  (Y resets)");
        telemetry.addData("Shots", launcher.getShotCount());
        telemetry.addData("Ball size", String.format(Locale.US, "%s (servo %.2f)",
                ballSize, ShooterServo.INSTANCE.getTargetPosition()));
        telemetry.addData("Feeders", Transfer.INSTANCE.isFeeding() ? "ON" : "off");
        telemetry.addData("Drive", "%s%s", fieldCentric ? "field-centric" : "robot-centric",
                slowMode ? ", SLOW" : "");
        if (launcher.getHardwareError() != null) {
            telemetry.addData("!! Flywheel", launcher.getHardwareError());
        }
        if (Transfer.INSTANCE.getHardwareError() != null) {
            telemetry.addData("!! Feeders", Transfer.INSTANCE.getHardwareError());
        }
        telemetry.update();
    }
}
