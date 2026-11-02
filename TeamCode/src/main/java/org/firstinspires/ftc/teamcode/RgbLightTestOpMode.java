package org.firstinspires.ftc.teamcode;

import com.bylazar.gamepad.PanelsGamepad;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * Checks every color of the goBILDA RGB Indicator Light, e.g. to find a dead red/green/blue LED.
 *
 * Each step shows the color it should be, plus what it looks like if the red LED is dead.
 * Quickest red check: RED should light up, and WHITE should be white, not cyan (blue-green).
 *
 * Controls (Panels' virtual gamepad works too):
 *   dpad left/right = previous/next color
 *   A = auto-cycle through the colors      X = smooth sweep across the whole color range
 */
@TeleOp(name = "RGB Light Test")
public class RgbLightTestOpMode extends OpMode {

    private static final String[] NAMES = {
            "OFF", "RED", "ORANGE", "YELLOW", "SAGE", "GREEN", "AZURE", "BLUE", "INDIGO", "VIOLET", "WHITE"
    };
    // goBILDA's servo positions for each named color
    private static final double[] POSITIONS = {
            0.0, 0.277, 0.333, 0.388, 0.444, 0.500, 0.555, 0.611, 0.666, 0.722, 1.0
    };
    // What each color looks like with no red LED (it only uses green and blue)
    private static final String[] IF_RED_DEAD = {
            "off", "OFF / dark", "green-ish", "green", "green", "green (same)", "azure (same)",
            "blue (same)", "blue", "blue", "CYAN (blue-green)"
    };

    private static final double CYCLE_S = 1.5;
    private static final double SWEEP_S = 6.0;
    private static final double SWEEP_START = 0.277; // red
    private static final double SWEEP_END = 0.722;   // violet

    private Servo light;
    private final Gamepad prev = new Gamepad();
    private final ElapsedTime timer = new ElapsedTime();

    private int index = 1;
    private boolean autoCycle = false;
    private boolean sweep = false;

    @Override
    public void init() {
        telemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        light = hardwareMap.get(Servo.class, RobotConfig.RGB_LIGHT);
        light.setPosition(0.0);
        telemetry.addData("Status", "Initialized; press play");
        telemetry.update();
    }

    @Override
    public void start() {
        timer.reset();
    }

    @Override
    public void loop() {
        Gamepad gp = PanelsGamepad.INSTANCE.getFirstManager().asCombinedFTCGamepad(gamepad1);
        if (gp.dpad_right && !prev.dpad_right) {
            index = (index + 1) % NAMES.length;
            autoCycle = sweep = false;
        }
        if (gp.dpad_left && !prev.dpad_left) {
            index = (index + NAMES.length - 1) % NAMES.length;
            autoCycle = sweep = false;
        }
        if (gp.a && !prev.a) {
            autoCycle = !autoCycle;
            sweep = false;
            timer.reset();
        }
        if (gp.x && !prev.x) {
            sweep = !sweep;
            autoCycle = false;
            timer.reset();
        }
        prev.copy(gp);

        double position;
        if (sweep) {
            // Red -> violet and back, so every in-between color shows
            double t = (timer.seconds() % (2 * SWEEP_S)) / SWEEP_S;
            double f = t <= 1 ? t : 2 - t;
            position = SWEEP_START + f * (SWEEP_END - SWEEP_START);
            telemetry.addData("Mode", "sweep (X to stop)");
            telemetry.addData("Position", "%.3f", position);
            telemetry.addData("If red is dead", "the red-to-yellow part looks dark or green");
        } else {
            if (autoCycle && timer.seconds() >= CYCLE_S) {
                index = (index + 1) % NAMES.length;
                timer.reset();
            }
            position = POSITIONS[index];
            telemetry.addData("Mode", autoCycle ? "auto-cycle (A to stop)" : "manual (dpad left/right)");
            telemetry.addData("Should look", NAMES[index]);
            telemetry.addData("If red is dead", IF_RED_DEAD[index]);
            telemetry.addData("Position", "%.3f", position);
        }
        light.setPosition(position);

        telemetry.addData("Controls", "dpad = step   A = auto-cycle   X = sweep");
        telemetry.update();
    }

    @Override
    public void stop() {
        light.setPosition(0.0);
    }
}
