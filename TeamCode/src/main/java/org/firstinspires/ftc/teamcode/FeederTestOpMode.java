package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.gamepad.PanelsGamepad;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoController;
import com.qualcomm.robotcore.hardware.ServoControllerEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.config.RobotConfig;

import java.util.Locale;

/**
 * Feeder test, bare SDK (no NextFTC / Launcher in the way). Writes the servo ports directly.
 *
 * Two modes - pick during INIT with X (or set START_IN_AUTO in Panels), switch any time with BACK:
 *   AUTO   - runs a 12 s script by itself: left, right, both forward, both reverse, then stops.
 *   MANUAL - you drive it:
 *              A = both ON        B = all STOP
 *              X = left on/off    Y = right on/off
 *              dpad up/down = speed +-10%     dpad left = flip direction
 *              hold RB = mode check (slow sweep, see telemetry)
 *
 * Panels' virtual gamepad works as gamepad1.
 */
@Configurable
@TeleOp(name = "Feeder Test (Bare SDK)")
public class FeederTestOpMode extends OpMode {

    /** Mode used when START is pressed (can also be toggled with X during INIT). */
    public static boolean START_IN_AUTO = true;
    public static double SPEED_STEP = 0.1;
    public static double AUTO_STEP_S = 3.0;
    public static double SWEEP_PERIOD_S = 6.0;
    /** Right turns opposite the left so both feed the same way (matches Transfer's *_REVERSED). */
    public static boolean RIGHT_MIRRORED = true;

    private static final String[] AUTO_NAMES = {
            "LEFT only, forward", "RIGHT only, forward", "BOTH forward", "BOTH reverse"};
    /** {left, right} speed for each auto step (before mirroring). */
    private static final double[][] AUTO_STEPS = {{1, 0}, {0, 1}, {1, 1}, {-1, -1}};

    /** One feeder as raw controller + port, however it was configured. */
    private static final class Feeder {
        final String label;
        final String name;
        ServoController controller;
        int port = -1;
        String configuredAs = "NOT IN CONFIG";
        String problem = null;
        double pulse = 0.5;   // 0..1, 0.5 = stop
        double speed = 0;     // -1..1 as the user sees it (before mirroring)

        Feeder(String label, String name) { this.label = label; this.name = name; }
        boolean ok() { return controller != null; }
    }

    private final Feeder left = new Feeder("Left", RobotConfig.LEFT_FEEDER);
    private final Feeder right = new Feeder("Right", RobotConfig.RIGHT_FEEDER);

    private final Gamepad prev = new Gamepad();
    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime sweepTimer = new ElapsedTime();

    private boolean auto = START_IN_AUTO;
    private boolean autoFinished = false;
    private boolean leftOn = false;
    private boolean rightOn = false;
    private double speed = 1.0;

    // ------------------------------------------------------------------ init

    @Override
    public void init() {
        telemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        bind(left);
        bind(right);
        auto = START_IN_AUTO;
        drive(0, 0);
    }

    @Override
    public void init_loop() {
        Gamepad gp = gamepad();
        if (gp.x && !prev.x) auto = !auto;
        prev.copy(gp);

        telemetry.addLine("=== FEEDER TEST - waiting for START ===");
        problems();
        telemetry.addData("Mode on START", auto ? "AUTO (runs a 12 s script by itself)"
                : "MANUAL (you control it)");
        telemetry.addLine("Press X to switch AUTO / MANUAL, then press START.");
        telemetry.addLine("");
        details();
        telemetry.update();
    }

    private void bind(Feeder f) {
        try {
            CRServo s = hardwareMap.get(CRServo.class, f.name);
            f.controller = s.getController();
            f.port = s.getPortNumber();
            f.configuredAs = "Continuous Rotation Servo";
        } catch (RuntimeException notCr) {
            try {
                Servo s = hardwareMap.get(Servo.class, f.name);
                f.controller = s.getController();
                f.port = s.getPortNumber();
                f.configuredAs = "Servo (positional)";
                f.problem = "'" + f.name + "' is configured as Servo - change it to "
                        + "Continuous Rotation Servo in the robot config.";
            } catch (RuntimeException notServo) {
                f.problem = "No servo named '" + f.name + "' in the active robot config.";
            }
        }
        if (f.ok()) {
            try { f.controller.pwmEnable(); } catch (RuntimeException e) {
                f.problem = "Couldn't enable servo output: " + e.getMessage();
            }
        }
    }

    // ------------------------------------------------------------------ run

    @Override
    public void start() {
        if (auto) startAuto(); else startManual();
    }

    private void startAuto() {
        auto = true;
        autoFinished = false;
        autoTimer.reset();
    }

    private void startManual() {
        auto = false;
        leftOn = rightOn = false;
        drive(0, 0);
    }

    @Override
    public void loop() {
        Gamepad gp = gamepad();
        if (gp.back && !prev.back) { if (auto) startManual(); else startAuto(); }

        if (auto) loopAuto(); else loopManual(gp);
        prev.copy(gp);

        telemetry.addLine("");
        details();
        telemetry.update();
    }

    private void loopAuto() {
        int step = (int) (autoTimer.seconds() / AUTO_STEP_S);
        telemetry.addLine("=== FEEDER TEST - AUTO ===");
        problems();
        if (step >= AUTO_STEPS.length) {
            if (!autoFinished) { autoFinished = true; drive(0, 0); }
            telemetry.addData("Doing", "Finished - both feeders stopped");
            telemetry.addLine("BACK = switch to MANUAL");
            return;
        }
        drive(AUTO_STEPS[step][0], AUTO_STEPS[step][1]);
        double left_s = AUTO_STEP_S - (autoTimer.seconds() - step * AUTO_STEP_S);
        telemetry.addData("Doing", "Step %d of %d: %s", step + 1, AUTO_STEPS.length, AUTO_NAMES[step]);
        telemetry.addData("Next", step + 1 < AUTO_STEPS.length
                ? String.format(Locale.US, "%s in %.1f s", AUTO_NAMES[step + 1], left_s)
                : String.format(Locale.US, "stop in %.1f s", left_s));
        telemetry.addLine(whatToSee());
        telemetry.addLine("BACK = switch to MANUAL");
    }

    private void loopManual(Gamepad gp) {
        if (gp.a && !prev.a) { leftOn = true; rightOn = true; }
        if (gp.b && !prev.b) { leftOn = false; rightOn = false; }
        if (gp.x && !prev.x) leftOn = !leftOn;
        if (gp.y && !prev.y) rightOn = !rightOn;
        if (gp.dpad_up && !prev.dpad_up) speed = step(speed, +SPEED_STEP);
        if (gp.dpad_down && !prev.dpad_down) speed = step(speed, -SPEED_STEP);
        if (gp.dpad_left && !prev.dpad_left) speed = -speed;
        if (gp.right_bumper && !prev.right_bumper) sweepTimer.reset();

        telemetry.addLine("=== FEEDER TEST - MANUAL ===");
        problems();

        if (gp.right_bumper) {
            // Mode check: same raw pulse on both, sweeping 0 -> 1 -> 0.
            double t = (sweepTimer.seconds() % SWEEP_PERIOD_S) / SWEEP_PERIOD_S;
            double p = t < 0.5 ? 2 * t : 2 - 2 * t;
            writePulse(left, p, (p - 0.5) * 2);
            writePulse(right, p, (p - 0.5) * 2);
            telemetry.addData("Doing", "MODE CHECK sweep (release RB to stop)");
            telemetry.addLine("Spins nonstop, slows down and reverses = servo is fine (continuous mode).");
            telemetry.addLine("Turns less than one turn and stops at each end = servo is in POSITIONAL "
                    + "mode -> reprogram it to continuous with the goBILDA Servo Programmer.");
        } else {
            drive(leftOn ? speed : 0, rightOn ? speed : 0);
            telemetry.addData("Doing", "Left %s, Right %s", state(left), state(right));
            telemetry.addData("Speed", "%.0f%% %s", Math.abs(speed) * 100,
                    speed >= 0 ? "forward" : "REVERSE");
            telemetry.addLine(whatToSee());
        }
        telemetry.addLine("");
        telemetry.addLine("A = both on   B = stop   X = left on/off   Y = right on/off");
        telemetry.addLine("dpad up/down = speed   dpad left = flip direction   hold RB = mode check");
        telemetry.addLine("BACK = switch to AUTO");
    }

    private static double step(double v, double d) {
        double mag = Range.clip(Math.abs(v) + d, 0, 1);
        return v < 0 ? -mag : mag;
    }

    // ------------------------------------------------------------------ output

    /** Drive both feeders at user-facing speeds -1..1 (right mirrored if configured). */
    private void drive(double leftSpeed, double rightSpeed) {
        // Left is reversed to match Transfer.LEFT_FEEDER_REVERSED = true (forward = push ball out).
        double l = -leftSpeed;
        writePulse(left, 0.5 + l / 2, leftSpeed);
        double r = RIGHT_MIRRORED ? rightSpeed : -rightSpeed;
        writePulse(right, 0.5 + r / 2, rightSpeed);
    }

    private void writePulse(Feeder f, double pulse, double shownSpeed) {
        f.pulse = Range.clip(pulse, 0, 1);
        f.speed = shownSpeed;
        if (f.ok()) f.controller.setServoPosition(f.port, f.pulse);
    }

    // ------------------------------------------------------------------ telemetry

    private static String state(Feeder f) {
        if (!f.ok()) return "MISSING";
        if (Math.abs(f.speed) < 0.01) return "stopped";
        return String.format(Locale.US, "SPINNING %s %.0f%%",
                f.speed > 0 ? "fwd" : "rev", Math.abs(f.speed) * 100);
    }

    private String whatToSee() {
        boolean l = Math.abs(left.speed) > 0.01, r = Math.abs(right.speed) > 0.01;
        if (!l && !r) return "You should see: both feeders still.";
        String which = l && r ? "BOTH feeders" : l ? "the LEFT feeder only" : "the RIGHT feeder only";
        return "You should see: " + which + " spinning. If not, it's wiring/power/servo mode, "
                + "not code (the signal is being sent - see details).";
    }

    private void problems() {
        boolean any = false;
        for (Feeder f : new Feeder[]{left, right}) {
            if (f.problem != null) { telemetry.addData("!! PROBLEM", f.problem); any = true; }
        }
        if (left.ok() && right.ok() && left.controller == right.controller && left.port == right.port) {
            telemetry.addData("!! PROBLEM", "both feeders are on the SAME port in the config");
            any = true;
        }
        if (!any) telemetry.addData("Setup", "OK - both feeders found");
    }

    /** Technical details, at the bottom so the top stays readable. */
    private void details() {
        telemetry.addLine("--- details ---");
        for (Feeder f : new Feeder[]{left, right}) {
            if (!f.ok()) {
                telemetry.addData(f.label, "'%s' not found", f.name);
                continue;
            }
            String pwm = "?";
            if (f.controller instanceof ServoControllerEx) {
                pwm = ((ServoControllerEx) f.controller).isServoPwmEnabled(f.port) ? "ON" : "OFF";
            }
            telemetry.addData(f.label, "'%s' port %d, %s, pulse %.2f (~%.0f us), output %s",
                    f.name, f.port, f.configuredAs, f.pulse, 600 + 1800 * f.pulse, pwm);
        }
    }

    private Gamepad gamepad() {
        return PanelsGamepad.INSTANCE.getFirstManager().asCombinedFTCGamepad(gamepad1);
    }

    @Override
    public void stop() {
        drive(0, 0);
    }
}
