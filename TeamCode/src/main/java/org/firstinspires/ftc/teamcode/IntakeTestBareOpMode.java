package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.gamepad.PanelsGamepad;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import com.qualcomm.hardware.lynx.LynxModule;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

import java.util.Locale;

/**
 * Generic motor speed test, bare SDK (no NextFTC). Tests whichever motor MOTOR_NAME names
 * (default: the shooter). Change MOTOR_NAME / TICKS_PER_REV / MOTOR_REVERSED in Panels, then
 * re-INIT to test a different motor.
 *
 * CONSTANT RUN (default, CONSTANT_RUN = true): on START the motor runs at RUN_POWER (or RUN_RPM
 * with RUN_USE_RPM) until B. Adjust live in Panels or with dpad (up/down coarse, left/right fine);
 * X switches power/RPM, Y reverses, left stick button restarts it.
 *
 * With CONSTANT_RUN off, START runs an AUTO DEMO: power 0.25, 0.50, 0.75, 1.00 for DEMO_STEP_S each, then stops,
 * and prints the speed reached at each step. Any control button ends the demo; BACK restarts it.
 *
 * Manual controls (Panels' virtual gamepad works as gamepad1):
 *   A = run    B = stop    Y = reverse direction    X = toggle POWER / VELOCITY mode
 *   dpad up/down  = power +-POWER_STEP     (POWER mode)
 *   RB / LB       = target RPM +-RPM_STEP  (VELOCITY mode)
 *
 * (File/class kept as IntakeTestBareOpMode so existing references don't break.)
 */
@Configurable
@TeleOp(name = "Motor Speed Test (Bare SDK)")
public class IntakeTestBareOpMode extends OpMode {

    /** Config name of the motor to test. */
    public static String MOTOR_NAME = RobotConfig.LAUNCHER;
    /** Match the subsystem: Launcher runs reversed. */
    public static boolean MOTOR_REVERSED = true;
    /** Flywheels should coast (Launcher uses float); set true for intake/arm motors. */
    public static boolean BRAKE = false;
    // Ticks per rev at the OUTPUT shaft. goBILDA: 1:1 (6000rpm, shooter) = 28, 5.2:1 = 145.1,
    // 13.7:1 = 384.5, 19.2:1 = 537.7, 26.9:1 = 751.8.
    public static double TICKS_PER_REV = 28;
    public static double RPM_STEP = 100.0;
    public static double MAX_RPM = 6000.0;
    public static double POWER_STEP = 0.1;
    /** CONSTANT RUN: on START the motor just runs at RUN_POWER (or RUN_RPM) until B. Takes
     *  priority over AUTO_DEMO. RUN_POWER / RUN_RPM can be changed live in Panels or with the dpad. */
    public static boolean CONSTANT_RUN = true;
    /** false = open-loop power (RUN_POWER), true = closed-loop velocity (RUN_RPM, needs encoder). */
    public static boolean RUN_USE_RPM = false;
    public static double RUN_POWER = 0.5;
    public static double RUN_RPM = 3000.0;
    public static boolean AUTO_DEMO = true;
    public static double DEMO_STEP_S = 2.5;

    private static final double[] DEMO_POWERS = {0.25, 0.50, 0.75, 1.00};

    private DcMotorEx motor;
    private String boundName;
    private String initProblem = null;

    private final Gamepad prev = new Gamepad();
    private final ElapsedTime runTimer = new ElapsedTime();
    private final ElapsedTime demoTimer = new ElapsedTime();

    private boolean demo = false;
    private final double[] demoRpm = new double[DEMO_POWERS.length];
    private final double[] demoAmps = new double[DEMO_POWERS.length];

    private boolean velocityMode = false;
    private boolean running = false;
    private double direction = 1.0;
    private double power = 1.0;
    private double targetRpm = 3000.0;
    private int startPosition = 0;

    @Override
    public void init() {
        telemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        boundName = MOTOR_NAME;
        try {
            motor = hardwareMap.get(DcMotorEx.class, boundName);
            motor.setDirection(MOTOR_REVERSED ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
            motor.setZeroPowerBehavior(BRAKE ? DcMotor.ZeroPowerBehavior.BRAKE
                    : DcMotor.ZeroPowerBehavior.FLOAT);
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            applyMode();
            motor.setPower(0);
        } catch (RuntimeException e) {
            motor = null;
            initProblem = "No motor named '" + boundName + "' in the active config: " + e.getMessage();
        }
        telemetry.addData("Testing motor", boundName);
        telemetry.addData("Status", initProblem == null
                ? (AUTO_DEMO ? "Ready - START runs the auto demo" : "Ready - START, then A to run")
                : "PROBLEM");
        if (initProblem != null) telemetry.addData("PROBLEM", initProblem);
        reportMotorInfo();
        telemetry.update();
    }

    private void reportMotorInfo() {
        if (motor == null) return;
        telemetry.addData("Motor", "%s, port %d on %s, %s, %.1f ticks/rev, %s",
                motor.getMotorType().getName(), motor.getPortNumber(),
                motor.getController().getConnectionInfo(),
                MOTOR_REVERSED ? "REVERSED" : "forward", TICKS_PER_REV, BRAKE ? "brake" : "coast");
    }

    private void applyMode() {
        motor.setMode(velocityMode ? DcMotor.RunMode.RUN_USING_ENCODER
                : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    private void startDemo() {
        demo = true;
        demoTimer.reset();
        running = false;
        velocityMode = false;
        if (motor != null) applyMode();
        for (int i = 0; i < demoRpm.length; i++) { demoRpm[i] = 0; demoAmps[i] = 0; }
    }

    private boolean constant = false;
    private boolean constantVelocity = false;

    // ---- Power-loss diagnosis ----
    private final ElapsedTime opTimer = new ElapsedTime();
    private final ElapsedTime noCurrentTimer = new ElapsedTime();
    private boolean noCurrent = false;
    private int powerLossEvents = 0;
    private int reEnables = 0;
    private String lastLoss = "none";
    private double minVolts = Double.MAX_VALUE;

    /**
     * Report hub voltage, motor enable/over-current, and catch "commanded but no current" (the
     * hub cut motor power). If the hub disabled the motor, turn it back on.
     */
    private void powerDiagnostics(double commandedPower) {
        StringBuilder volts = new StringBuilder();
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            double v = hub.getInputVoltage(VoltageUnit.VOLTS);
            minVolts = Math.min(minVolts, v);
            volts.append(String.format(Locale.US, "%s %.2fV  ", hub.getDeviceName(), v));
        }
        boolean enabled = motor.isMotorEnabled();
        boolean overCurrent = motor.isOverCurrent();
        double amps = motor.getCurrent(CurrentUnit.AMPS);

        if (!enabled && Math.abs(commandedPower) > 0.01) {
            motor.setMotorEnable();
            reEnables++;
        }

        boolean starved = Math.abs(commandedPower) > 0.05 && amps < 0.05;
        if (starved && !noCurrent) { noCurrent = true; noCurrentTimer.reset(); }
        if (!starved) noCurrent = false;
        if (noCurrent && noCurrentTimer.seconds() > 0.3 && noCurrentTimer.seconds() < 0.35) {
            powerLossEvents++;
            lastLoss = String.format(Locale.US, "t=%.1fs, enabled=%b, overCurrent=%b, %s",
                    opTimer.seconds(), enabled, overCurrent, volts.toString().trim());
        }

        telemetry.addData("Hub voltage", "%s(min %.2fV)", volts, minVolts);
        telemetry.addData("Motor enabled", "%b, overCurrent %b, re-enabled %d times",
                enabled, overCurrent, reEnables);
        telemetry.addData("POWER LOSS", noCurrent && noCurrentTimer.seconds() > 0.3
                ? "NOW - commanded power but ~0 A (hub isn't driving the motor)"
                : "no");
        telemetry.addData("Power loss events", "%d, last: %s", powerLossEvents, lastLoss);
    }

    private void startConstant() {
        constant = true;
        demo = false;
        running = false;
        constantVelocity = RUN_USE_RPM;
        if (motor != null) {
            motor.setMode(constantVelocity ? DcMotor.RunMode.RUN_USING_ENCODER
                    : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    private void stopConstant() {
        constant = false;
        if (motor != null) { motor.setPower(0); applyMode(); }
    }

    @Override
    public void start() {
        opTimer.reset();
        if (CONSTANT_RUN) startConstant();
        else if (AUTO_DEMO) startDemo();
    }

    /** Constant run: hold RUN_POWER / RUN_RPM every loop. Returns after sending telemetry. */
    private void loopConstant(Gamepad gp) {
        if (gp.b && !prev.b) { stopConstant(); return; }
        if (gp.y && !prev.y) direction = -direction;
        if (gp.x && !prev.x) {
            constantVelocity = !constantVelocity;
            motor.setMode(constantVelocity ? DcMotor.RunMode.RUN_USING_ENCODER
                    : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        if (constantVelocity) {
            if (gp.dpad_up && !prev.dpad_up) RUN_RPM = Math.min(MAX_RPM, RUN_RPM + RPM_STEP);
            if (gp.dpad_down && !prev.dpad_down) RUN_RPM = Math.max(0, RUN_RPM - RPM_STEP);
            if (gp.dpad_right && !prev.dpad_right) RUN_RPM = Math.min(MAX_RPM, RUN_RPM + RPM_STEP / 10);
            if (gp.dpad_left && !prev.dpad_left) RUN_RPM = Math.max(0, RUN_RPM - RPM_STEP / 10);
        } else {
            if (gp.dpad_up && !prev.dpad_up) RUN_POWER = Range.clip(RUN_POWER + POWER_STEP, 0, 1);
            if (gp.dpad_down && !prev.dpad_down) RUN_POWER = Range.clip(RUN_POWER - POWER_STEP, 0, 1);
            if (gp.dpad_right && !prev.dpad_right) RUN_POWER = Range.clip(RUN_POWER + POWER_STEP / 10, 0, 1);
            if (gp.dpad_left && !prev.dpad_left) RUN_POWER = Range.clip(RUN_POWER - POWER_STEP / 10, 0, 1);
        }
        prev.copy(gp);

        // Read the tunables every loop so Panels edits take effect immediately.
        double commandedTps = 0;
        if (constantVelocity) {
            commandedTps = Range.clip(RUN_RPM, 0, MAX_RPM) * direction / 60.0 * TICKS_PER_REV;
            motor.setVelocity(commandedTps);
        } else {
            motor.setPower(Range.clip(RUN_POWER, 0, 1) * direction);
        }

        double tps = motor.getVelocity();
        telemetry.addData("CONSTANT RUN", constantVelocity
                ? String.format(Locale.US, "target %.0f RPM (%.1f ticks/s)", RUN_RPM, commandedTps)
                : String.format(Locale.US, "power %.2f", RUN_POWER));
        telemetry.addData("Direction", direction > 0 ? "Forward" : "Reversed");
        telemetry.addData("Measured", "%.1f ticks/s = %.0f RPM, %.2f A",
                tps, rpm(tps), motor.getCurrent(CurrentUnit.AMPS));
        if (constantVelocity) {
            telemetry.addData("Error", "%.0f RPM", Math.abs(rpm(tps)) - RUN_RPM);
        }
        telemetry.addData("Motor power applied", "%.2f", motor.getPower());
        telemetry.addData("Encoder position", motor.getCurrentPosition());
        powerDiagnostics(motor.getPower());
        telemetry.addData("Controls", "dpad up/down = +-%s, left/right = fine, X = power/RPM, "
                        + "Y = reverse, B = stop (LSB restarts constant run)",
                constantVelocity ? String.format(Locale.US, "%.0f RPM", RPM_STEP)
                        : String.format(Locale.US, "%.2f", POWER_STEP));
        reportMotorInfo();
        telemetry.addData("Gamepad", "A=%b B=%b X=%b Y=%b BACK=%b", gp.a, gp.b, gp.x, gp.y, gp.back);
        telemetry.update();
    }

    private static boolean anyControl(Gamepad g) {
        return g.a || g.b || g.x || g.y || g.dpad_up || g.dpad_down
                || g.right_bumper || g.left_bumper;
    }

    private double rpm(double ticksPerSecond) {
        return ticksPerSecond / TICKS_PER_REV * 60.0;
    }

    @Override
    public void loop() {
        Gamepad gp = PanelsGamepad.INSTANCE.getFirstManager().asCombinedFTCGamepad(gamepad1);

        telemetry.addData("Testing motor", boundName);
        if (motor == null) {
            telemetry.addData("PROBLEM", initProblem);
            telemetry.update();
            return;
        }

        if (gp.left_stick_button && !prev.left_stick_button) startConstant();
        if (constant) {
            if (gp.back && !prev.back) { stopConstant(); startDemo(); }
            else { loopConstant(gp); return; }
        }

        if (gp.back && !prev.back) startDemo();
        else if (demo && anyControl(gp)) { demo = false; motor.setPower(0); }

        if (demo) {
            int step = (int) (demoTimer.seconds() / DEMO_STEP_S);
            if (step >= DEMO_POWERS.length) {
                demo = false;
                motor.setPower(0);
            } else {
                motor.setPower(DEMO_POWERS[step]);
                double tps = motor.getVelocity();
                double amps = motor.getCurrent(CurrentUnit.AMPS);
                // Keep the reading from the end of each step (most settled).
                demoRpm[step] = rpm(tps);
                demoAmps[step] = amps;
                telemetry.addData("AUTO DEMO", "step %d/%d: power %.2f (%.1fs) - any button takes "
                                + "over, BACK restarts", step + 1, DEMO_POWERS.length,
                        DEMO_POWERS[step], demoTimer.seconds());
                telemetry.addData("Measured", "%.1f ticks/s = %.0f RPM, %.2f A", tps, rpm(tps), amps);
                telemetry.addData("Encoder position", motor.getCurrentPosition());
                reportDemoResults();
                telemetry.addData("Gamepad", "A=%b B=%b X=%b Y=%b BACK=%b", gp.a, gp.b, gp.x, gp.y, gp.back);
                prev.copy(gp);
                telemetry.update();
                return;
            }
        }

        if (gp.a && !prev.a) {
            running = true;
            runTimer.reset();
            startPosition = motor.getCurrentPosition();
        }
        if (gp.b && !prev.b) running = false;
        if (gp.y && !prev.y) direction = -direction;
        if (gp.x && !prev.x) { velocityMode = !velocityMode; applyMode(); }
        if (gp.dpad_up && !prev.dpad_up) power = Range.clip(power + POWER_STEP, 0, 1);
        if (gp.dpad_down && !prev.dpad_down) power = Range.clip(power - POWER_STEP, 0, 1);
        if (gp.right_bumper && !prev.right_bumper) targetRpm = Math.min(MAX_RPM, targetRpm + RPM_STEP);
        if (gp.left_bumper && !prev.left_bumper) targetRpm = Math.max(0, targetRpm - RPM_STEP);
        prev.copy(gp);

        double commandedTps = 0;
        if (!running) {
            motor.setPower(0);
        } else if (velocityMode) {
            commandedTps = targetRpm * direction / 60.0 * TICKS_PER_REV;
            motor.setVelocity(commandedTps);
        } else {
            motor.setPower(power * direction);
        }

        double measuredTps = motor.getVelocity();
        double amps = motor.getCurrent(CurrentUnit.AMPS);
        int moved = motor.getCurrentPosition() - startPosition;

        telemetry.addData("AUTO DEMO", "done / off - BACK to run it again, LSB = constant run");
        reportDemoResults();
        telemetry.addData("Running", running ? "YES" : "no (press A)");
        telemetry.addData("Mode", velocityMode ? "VELOCITY (X for power)" : "POWER (X for velocity)");
        telemetry.addData("Direction", direction > 0 ? "Forward" : "Reversed");
        if (velocityMode) {
            telemetry.addData("Target RPM", "%.0f  (%.1f ticks/s)", targetRpm, commandedTps);
        } else {
            telemetry.addData("Power", "%.2f", power * direction);
        }
        telemetry.addData("Measured", "%.1f ticks/s = %.0f RPM, %.2f A", measuredTps, rpm(measuredTps), amps);
        telemetry.addData("Motor power applied", "%.2f", motor.getPower());
        telemetry.addData("Encoder position", motor.getCurrentPosition());
        powerDiagnostics(motor.getPower());
        reportMotorInfo();
        telemetry.addData("Gamepad", "A=%b B=%b X=%b Y=%b BACK=%b", gp.a, gp.b, gp.x, gp.y, gp.back);

        if (running && runTimer.seconds() > 0.5) {
            if (Math.abs(moved) < 5) {
                telemetry.addData("DIAG", amps < 0.1
                        ? "No encoder counts and ~0 A: motor isn't getting power. Check the "
                        + "motor power cable and that the port matches config."
                        : "Drawing current but no encoder counts: encoder cable unplugged, or "
                        + "the mechanism is jammed/stalled.");
            } else {
                telemetry.addData("DIAG", "Encoder moving (%d ticks since A) - motor works.", moved);
            }
        }
        telemetry.update();
    }

    private void reportDemoResults() {
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < DEMO_POWERS.length; i++) {
            sb.append(String.format(Locale.US, "%.2f->%.0f RPM/%.1f A  ",
                    DEMO_POWERS[i], demoRpm[i], demoAmps[i]));
        }
        telemetry.addData("Demo results", sb.toString());
    }

    @Override
    public void stop() {
        if (motor != null) motor.setPower(0);
    }
}
