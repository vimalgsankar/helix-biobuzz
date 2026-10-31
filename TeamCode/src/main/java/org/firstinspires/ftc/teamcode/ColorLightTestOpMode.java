package org.firstinspires.ftc.teamcode;

import android.graphics.Color;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.ColorSensorCalibration;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * REV Color Sensor V3 -> goBILDA RGB Indicator Light, with live sensor calibration.
 *
 * Color: the (calibrated) hue is shown on the light; low saturation shows white.
 * Proximity: the light can't dim, so it blinks like a car parking sensor:
 * slow blinks when an object is far, faster as it gets closer, solid when touching.
 * Nothing in range -> light off.
 *
 * Calibrating:
 *   1. Hold something white ~1-2 cm from the sensor and press X (white balance).
 *   2. Hold a known distance (ruler) and tune Dist offset / Dist scale until it reads true.
 *   3. Nudge Hue offset if colors still look off, then press Y to save to the hub.
 *
 * Controls:
 *   dpad up/down    = select setting      dpad left/right = adjust setting
 *   X = capture white balance             B = reset to defaults
 *   Y = save to hub                       A = toggle proximity blinking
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

    // Proximity sensor is only useful out to ~10 cm
    private static final double MAX_RANGE_CM = 8.0;
    private static final double SOLID_RANGE_CM = 1.0;
    private static final double MIN_BLINK_PERIOD_S = 0.12; // at SOLID_RANGE_CM
    private static final double MAX_BLINK_PERIOD_S = 1.0;  // at MAX_RANGE_CM

    private static final String[] SETTINGS = {
            "Gain", "Hue offset", "Min saturation", "Smoothing", "Dist offset", "Dist scale"
    };

    private NormalizedColorSensor colorSensor;
    private DistanceSensor distanceSensor;
    private Servo light;
    private ColorSensorCalibration cal;

    private final ElapsedTime blinkTimer = new ElapsedTime();
    private final float[] hsv = new float[3];

    // Smoothed raw readings (before white balance / distance correction)
    private double red, green, blue, rawDistanceCm;
    private boolean haveReading = false;

    private int selected = 0;
    private boolean blinkEnabled = true;
    private String lastAction = "Loaded calibration";

    // Previous-loop gamepad state, for "just pressed" edges
    private final Gamepad prev = new Gamepad();

    @Override
    public void init() {
        colorSensor = hardwareMap.get(NormalizedColorSensor.class, RobotConfig.COLOR_SENSOR);
        distanceSensor = (DistanceSensor) colorSensor;
        light = hardwareMap.get(Servo.class, RobotConfig.RGB_LIGHT);

        cal = ColorSensorCalibration.load();
        colorSensor.setGain(cal.gain);
        light.setPosition(LIGHT_OFF);

        telemetry.addData("Status", "Initialized");
        telemetry.addData("Calibration file", ColorSensorCalibration.file().exists() ? "loaded" : "none, using defaults");
        telemetry.update();
    }

    @Override
    public void loop() {
        handleControls();

        colorSensor.setGain(cal.gain);
        NormalizedRGBA colors = colorSensor.getNormalizedColors();
        double distanceRead = distanceSensor.getDistance(DistanceUnit.CM);

        // Exponential smoothing to tame the sensor's noise
        double k = haveReading ? cal.smoothing : 0.0;
        red = k * red + (1 - k) * colors.red;
        green = k * green + (1 - k) * colors.green;
        blue = k * blue + (1 - k) * colors.blue;
        rawDistanceCm = k * rawDistanceCm + (1 - k) * distanceRead;
        haveReading = true;

        double r = red * cal.redScale;
        double g = green * cal.greenScale;
        double b = blue * cal.blueScale;
        toHsv(r, g, b, hsv);
        double hue = ((hsv[0] + cal.hueOffsetDeg) % 360 + 360) % 360;
        double distanceCm = cal.correctDistance(rawDistanceCm);

        double colorPos = hsv[1] < cal.minSaturation ? LIGHT_WHITE : hueToLightPosition(hue);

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

        telemetry.addLine("--- Reading ---");
        telemetry.addData("Distance (cm)", "%.2f (raw %.2f)", distanceCm, rawDistanceCm);
        telemetry.addData("In range", inRange);
        telemetry.addData("Blink period (s)", blinkPeriod <= 0 ? "solid" : String.format("%.2f", blinkPeriod));
        telemetry.addData("Blinking", blinkEnabled ? "on (A to toggle)" : "off (A to toggle)");
        telemetry.addData("Raw RGB", "%.3f %.3f %.3f", red, green, blue);
        telemetry.addData("Balanced RGB", "%.3f %.3f %.3f", r, g, b);
        telemetry.addData("Hue / Sat", "%.1f / %.3f", hue, hsv[1]);
        telemetry.addData("Light position", "%.3f", on ? colorPos : LIGHT_OFF);

        telemetry.addLine("--- Calibration (dpad) ---");
        for (int i = 0; i < SETTINGS.length; i++) {
            telemetry.addData((i == selected ? "> " : "  ") + SETTINGS[i], settingText(i));
        }
        telemetry.addData("WB scales R/G/B", "%.2f / %.2f / %.2f", cal.redScale, cal.greenScale, cal.blueScale);
        telemetry.addData("X", "white balance   B: reset   Y: save");
        telemetry.addData("Last action", lastAction);
        telemetry.update();
    }

    @Override
    public void stop() {
        light.setPosition(LIGHT_OFF);
    }

    private void handleControls() {
        Gamepad gp = gamepad1;

        if (gp.dpad_up && !prev.dpad_up) {
            selected = (selected + SETTINGS.length - 1) % SETTINGS.length;
        }
        if (gp.dpad_down && !prev.dpad_down) {
            selected = (selected + 1) % SETTINGS.length;
        }
        if (gp.dpad_right && !prev.dpad_right) {
            adjust(selected, +1);
        }
        if (gp.dpad_left && !prev.dpad_left) {
            adjust(selected, -1);
        }
        if (gp.x && !prev.x) {
            cal.captureWhiteBalance(red, green, blue);
            lastAction = "Captured white balance";
        }
        if (gp.b && !prev.b) {
            cal = new ColorSensorCalibration();
            lastAction = "Reset to defaults (Y to save)";
        }
        if (gp.y && !prev.y) {
            cal.save();
            lastAction = "Saved to hub";
        }
        if (gp.a && !prev.a) {
            blinkEnabled = !blinkEnabled;
        }

        prev.copy(gp);
    }

    private void adjust(int setting, int dir) {
        switch (setting) {
            case 0: cal.gain = (float) Range.clip(cal.gain + dir * 1.0, 1.0, 50.0); break;
            case 1: cal.hueOffsetDeg = Range.clip(cal.hueOffsetDeg + dir * 5.0, -180.0, 180.0); break;
            case 2: cal.minSaturation = Range.clip(cal.minSaturation + dir * 0.05, 0.0, 1.0); break;
            case 3: cal.smoothing = Range.clip(cal.smoothing + dir * 0.1, 0.0, 0.9); break;
            case 4: cal.distanceOffsetCm = Range.clip(cal.distanceOffsetCm + dir * 0.1, -5.0, 5.0); break;
            case 5: cal.distanceScale = Range.clip(cal.distanceScale + dir * 0.05, 0.1, 5.0); break;
        }
        lastAction = "Adjusted " + SETTINGS[setting] + " (Y to save)";
    }

    private String settingText(int setting) {
        switch (setting) {
            case 0: return String.format("%.0f", cal.gain);
            case 1: return String.format("%+.0f deg", cal.hueOffsetDeg);
            case 2: return String.format("%.2f", cal.minSaturation);
            case 3: return String.format("%.1f", cal.smoothing);
            case 4: return String.format("%+.1f cm", cal.distanceOffsetCm);
            case 5: return String.format("x%.2f", cal.distanceScale);
            default: return "";
        }
    }

    /** HSV from 0..1 floats; scaled to the brightest channel so dim readings still get a hue. */
    private static void toHsv(double r, double g, double b, float[] out) {
        double max = Math.max(r, Math.max(g, b));
        if (max <= 1e-6) {
            out[0] = 0;
            out[1] = 0;
            out[2] = 0;
            return;
        }
        Color.RGBToHSV((int) (255 * r / max), (int) (255 * g / max), (int) (255 * b / max), out);
    }

    /** Linear map from distance to blink period; 0 means solid. */
    private static double blinkPeriodFor(double distanceCm) {
        if (distanceCm <= SOLID_RANGE_CM) {
            return 0;
        }
        double t = (Math.min(distanceCm, MAX_RANGE_CM) - SOLID_RANGE_CM) / (MAX_RANGE_CM - SOLID_RANGE_CM);
        return MIN_BLINK_PERIOD_S + t * (MAX_BLINK_PERIOD_S - MIN_BLINK_PERIOD_S);
    }

    private static double hueToLightPosition(double hue) {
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
