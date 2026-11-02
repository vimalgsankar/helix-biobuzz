package org.firstinspires.ftc.teamcode;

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

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * Test for the shooter temporarily plugged into port 0 ("frontLeft" in the hub config).
 *
 * Noise controls:
 *   - Speed: the biggest lever; a flywheel gets much quieter a little below full power.
 *   - Ramp: eases speed changes (spin-up, stop, reversing) instead of slamming them.
 *   - Coast: lets it spin down on its own instead of braking, which is loud and harsh.
 *   - Runs open-loop (no encoder PID), so the hub's velocity loop can't hunt and buzz.
 *
 * Controls (Panels' virtual gamepad works too):
 *   A = start/stop              Y = reverse direction
 *   dpad up/down = speed        dpad left/right = ramp time
 *   B = toggle coast/brake when stopping
 */
@TeleOp(name = "Port 0 Shooter Test")
public class ShooterTestOpMode extends OpMode {

    private static final double SPEED_STEP = 0.05;
    private static final double RAMP_STEP_S = 0.25;
    private static final double MAX_RAMP_S = 5.0;

    private DcMotorEx motor;
    private final Gamepad prev = new Gamepad();
    private final ElapsedTime loopTimer = new ElapsedTime();

    private boolean running = true;
    private double speed = 0.6;
    private double direction = 1.0;
    // Seconds to ramp from stopped to full power (0 = instant)
    private double rampTimeS = 1.0;
    private boolean coast = true;

    // Power actually sent to the motor right now (follows the target at the ramp rate)
    private double appliedPower = 0.0;

    @Override
    public void init() {
        telemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);

        // Port 0 is normally the front-left drive wheel; a shooter is plugged in for now
        motor = hardwareMap.get(DcMotorEx.class, RobotConfig.FRONT_LEFT);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setPower(0);

        telemetry.addData("Status", "Initialized; press play to spin up");
        telemetry.update();
    }

    @Override
    public void start() {
        loopTimer.reset();
    }

    @Override
    public void loop() {
        double dt = loopTimer.seconds();
        loopTimer.reset();

        Gamepad gp = PanelsGamepad.INSTANCE.getFirstManager().asCombinedFTCGamepad(gamepad1);
        if (gp.a && !prev.a) {
            running = !running;
        }
        if (gp.y && !prev.y) {
            direction = -direction;
        }
        if (gp.dpad_up && !prev.dpad_up) {
            speed = Range.clip(speed + SPEED_STEP, 0.0, 1.0);
        }
        if (gp.dpad_down && !prev.dpad_down) {
            speed = Range.clip(speed - SPEED_STEP, 0.0, 1.0);
        }
        if (gp.dpad_right && !prev.dpad_right) {
            rampTimeS = Range.clip(rampTimeS + RAMP_STEP_S, 0.0, MAX_RAMP_S);
        }
        if (gp.dpad_left && !prev.dpad_left) {
            rampTimeS = Range.clip(rampTimeS - RAMP_STEP_S, 0.0, MAX_RAMP_S);
        }
        if (gp.b && !prev.b) {
            coast = !coast;
            motor.setZeroPowerBehavior(coast ? DcMotor.ZeroPowerBehavior.FLOAT : DcMotor.ZeroPowerBehavior.BRAKE);
        }
        prev.copy(gp);

        // Move the applied power toward the target, at most 1/rampTime per second.
        // Reversing ramps down through zero and back up, so it never slams direction.
        double target = running ? speed * direction : 0.0;
        if (rampTimeS <= 0) {
            appliedPower = target;
        } else {
            double maxChange = dt / rampTimeS;
            appliedPower += Range.clip(target - appliedPower, -maxChange, maxChange);
        }
        motor.setPower(appliedPower);

        telemetry.addData("Running", running ? "yes (A to stop)" : "no (A to start)");
        telemetry.addData("Speed", "%.0f%% (dpad up/down)", speed * 100);
        telemetry.addData("Direction", direction > 0 ? "forward (Y to reverse)" : "reverse (Y to reverse)");
        telemetry.addData("Ramp", "%.2f s to full (dpad left/right)", rampTimeS);
        telemetry.addData("Stopping", coast ? "coast (B to toggle)" : "brake (B to toggle)");
        telemetry.addData("Applied power", "%.2f", appliedPower);
        telemetry.addData("Velocity (ticks/s)", "%.0f", motor.getVelocity());
        telemetry.addData("Current (A)", "%.2f", motor.getCurrent(CurrentUnit.AMPS));
        telemetry.update();
    }

    @Override
    public void stop() {
        motor.setPower(0);
    }
}
