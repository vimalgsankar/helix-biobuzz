package org.firstinspires.ftc.teamcode;

import android.graphics.Color;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * REV Color Sensor V3 -> goBILDA RGB Indicator Light.
 *
 * Color: the sensor's hue is shown on the light (low saturation shows white).
 * Proximity: the light can't dim, so it blinks like a car parking sensor:
 * slow blinks when an object is far, faster as it gets closer, solid when touching.
 * Nothing in range -> light off.
 *
 * Controls: dpad up/down = sensor gain, A = toggle proximity blinking.
 */
@TeleOp(name = "Color Sensor + RGB Light Test")
public class ColorLightTestOpMode extends OpMode {

    // goBILDA RGB light is driven like a servo: position 0 = off, 1 = white,
    // 0.277 (red) .. 0.722 (violet) sweeps the hue wheel.
    private static final double LIGHT_OFF = 0.0;
    private static final double LIGHT_WHITE = 1.0;

    // Sensor hue (degrees) -> light position, from goBILDA's named color positions.
    // The light's hue axis isn't linear in degrees, so interpolate between these.
    private static final double[] HUE_DEG = {0, 30, 60, 90, 120, 200, 240, 260, 280};
    private static final double[] HUE_POS = {0.277, 0.333, 0.388, 0.444, 0.500, 0.555, 0.611, 0.666, 0.722};

    // Below this saturation the reading is basically gray/white
    private static final float MIN_SATURATION = 0.25f;

    // Proximity sensor is only useful out to ~10 cm
    private static final double MAX_RANGE_CM = 8.0;
    private static final double SOLID_RANGE_CM = 1.0;
    private static final double MIN_BLINK_PERIOD_S = 0.12; // at SOLID_RANGE_CM
    private static final double MAX_BLINK_PERIOD_S = 1.0;  // at MAX_RANGE_CM

    private static final float GAIN_STEP = 1.0f;

    private NormalizedColorSensor colorSensor;
    private DistanceSensor distanceSensor;
    private Servo light;

    private final ElapsedTime blinkTimer = new ElapsedTime();
    private final float[] hsv = new float[3];

    private float gain = 2.0f;
    private boolean blinkEnabled = true;

    private boolean prevDpadUp = false;
    private boolean prevDpadDown = false;
    private boolean prevA = false;

    @Override
    public void init() {
        colorSensor = hardwareMap.get(NormalizedColorSensor.class, RobotConfig.COLOR_SENSOR);
        distanceSensor = (DistanceSensor) colorSensor;
        light = hardwareMap.get(Servo.class, RobotConfig.RGB_LIGHT);

        colorSensor.setGain(gain);
        light.setPosition(LIGHT_OFF);

        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    @Override
    public void loop() {
        boolean dpadUp = gamepad1.dpad_up;
        boolean dpadDown = gamepad1.dpad_down;
        boolean a = gamepad1.a;

        if (dpadUp && !prevDpadUp) {
            gain += GAIN_STEP;
        }
        if (dpadDown && !prevDpadDown) {
            gain = Math.max(1.0f, gain - GAIN_STEP);
        }
        if (a && !prevA) {
            blinkEnabled = !blinkEnabled;
        }

        prevDpadUp = dpadUp;
        prevDpadDown = dpadDown;
        prevA = a;

        colorSensor.setGain(gain);
        NormalizedRGBA colors = colorSensor.getNormalizedColors();
        Color.colorToHSV(colors.toColor(), hsv);
        double distanceCm = distanceSensor.getDistance(DistanceUnit.CM);

        double colorPos = hsv[1] < MIN_SATURATION ? LIGHT_WHITE : hueToLightPosition(hsv[0]);

        boolean inRange = distanceCm <= MAX_RANGE_CM;
        double blinkPeriod = blinkPeriodFor(distanceCm);
        boolean on;
        if (!inRange) {
            on = false;
        } else if (!blinkEnabled || blinkPeriod <= 0) {
            on = true;
        } else {
            // 50% duty square wave
            on = (blinkTimer.seconds() % blinkPeriod) < blinkPeriod / 2.0;
        }

        light.setPosition(on ? colorPos : LIGHT_OFF);

        telemetry.addData("Distance (cm)", "%.2f", distanceCm);
        telemetry.addData("In range", inRange);
        telemetry.addData("Blink period (s)", blinkPeriod <= 0 ? "solid" : String.format("%.2f", blinkPeriod));
        telemetry.addData("Blinking", blinkEnabled ? "on (A to toggle)" : "off (A to toggle)");
        telemetry.addData("Gain", "%.1f (dpad up/down)", gain);
        telemetry.addData("RGBA", "%.3f %.3f %.3f %.3f", colors.red, colors.green, colors.blue, colors.alpha);
        telemetry.addData("Hue / Sat / Val", "%.1f / %.3f / %.3f", hsv[0], hsv[1], hsv[2]);
        telemetry.addData("Light position", "%.3f", on ? colorPos : LIGHT_OFF);
        telemetry.update();
    }

    @Override
    public void stop() {
        light.setPosition(LIGHT_OFF);
    }

    /** Linear map from distance to blink period; 0 means solid. */
    private static double blinkPeriodFor(double distanceCm) {
        if (distanceCm <= SOLID_RANGE_CM) {
            return 0;
        }
        double t = (Math.min(distanceCm, MAX_RANGE_CM) - SOLID_RANGE_CM) / (MAX_RANGE_CM - SOLID_RANGE_CM);
        return MIN_BLINK_PERIOD_S + t * (MAX_BLINK_PERIOD_S - MIN_BLINK_PERIOD_S);
    }

    private static double hueToLightPosition(float hue) {
        // The light stops at violet; magenta/pink hues past it read as red-ish, so wrap them to red.
        if (hue > 320) {
            return HUE_POS[0];
        }
        if (hue >= HUE_DEG[HUE_DEG.length - 1]) {
            return HUE_POS[HUE_POS.length - 1];
        }
        for (int i = 1; i < HUE_DEG.length; i++) {
            if (hue <= HUE_DEG[i]) {
                double t = (hue - HUE_DEG[i - 1]) / (HUE_DEG[i] - HUE_DEG[i - 1]);
                return HUE_POS[i - 1] + t * (HUE_POS[i] - HUE_POS[i - 1]);
            }
        }
        return HUE_POS[HUE_POS.length - 1];
    }
}
