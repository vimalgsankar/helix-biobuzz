package org.firstinspires.ftc.teamcode.config;

import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.IOException;
import java.io.StringReader;
import java.io.StringWriter;
import java.util.Properties;

/**
 * Corrections for the REV Color Sensor V3, which reads colors skewed (usually toward green
 * under its own LED) and distances that vary sensor to sensor.
 *
 * Tuned live in ColorLightTestOpMode and saved on the hub, so any OpMode can
 * {@link #load()} the same values.
 */
public class ColorSensorCalibration {

    private static final String FILE_NAME = "color_sensor_calibration.properties";

    // Sensor gain (higher = brighter readings; too high saturates)
    public float gain = 2.0f;

    // Per-channel white balance multipliers, set by capturing a white target
    public double redScale = 1.0;
    public double greenScale = 1.0;
    public double blueScale = 1.0;

    // Rotates hue (degrees) after white balance, for any remaining skew
    public double hueOffsetDeg = 0.0;

    // Below this saturation the reading counts as white/gray
    public double minSaturation = 0.25;

    // Exponential smoothing on readings: 0 = raw, closer to 1 = smoother but laggier
    public double smoothing = 0.5;

    // correctedCm = (rawCm - distanceOffsetCm) * distanceScale
    public double distanceOffsetCm = 0.0;
    public double distanceScale = 1.0;

    /** Sets the white balance so the given reading (of a white target) comes out neutral. */
    public void captureWhiteBalance(double r, double g, double b) {
        double avg = (r + g + b) / 3.0;
        if (r <= 1e-6 || g <= 1e-6 || b <= 1e-6) {
            return; // too dark to calibrate against
        }
        redScale = avg / r;
        greenScale = avg / g;
        blueScale = avg / b;
    }

    public double correctDistance(double rawCm) {
        return (rawCm - distanceOffsetCm) * distanceScale;
    }

    public static File file() {
        return AppUtil.getInstance().getSettingsFile(FILE_NAME);
    }

    /** Loads saved values, or defaults if nothing has been saved yet. */
    public static ColorSensorCalibration load() {
        ColorSensorCalibration c = new ColorSensorCalibration();
        File f = file();
        if (!f.exists()) {
            return c;
        }
        Properties p = new Properties();
        try {
            p.load(new StringReader(ReadWriteFile.readFile(f)));
        } catch (IOException e) {
            return c;
        }
        c.gain = (float) get(p, "gain", c.gain);
        c.redScale = get(p, "redScale", c.redScale);
        c.greenScale = get(p, "greenScale", c.greenScale);
        c.blueScale = get(p, "blueScale", c.blueScale);
        c.hueOffsetDeg = get(p, "hueOffsetDeg", c.hueOffsetDeg);
        c.minSaturation = get(p, "minSaturation", c.minSaturation);
        c.smoothing = get(p, "smoothing", c.smoothing);
        c.distanceOffsetCm = get(p, "distanceOffsetCm", c.distanceOffsetCm);
        c.distanceScale = get(p, "distanceScale", c.distanceScale);
        return c;
    }

    public void save() {
        Properties p = new Properties();
        p.setProperty("gain", Float.toString(gain));
        p.setProperty("redScale", Double.toString(redScale));
        p.setProperty("greenScale", Double.toString(greenScale));
        p.setProperty("blueScale", Double.toString(blueScale));
        p.setProperty("hueOffsetDeg", Double.toString(hueOffsetDeg));
        p.setProperty("minSaturation", Double.toString(minSaturation));
        p.setProperty("smoothing", Double.toString(smoothing));
        p.setProperty("distanceOffsetCm", Double.toString(distanceOffsetCm));
        p.setProperty("distanceScale", Double.toString(distanceScale));
        StringWriter w = new StringWriter();
        try {
            p.store(w, "REV Color Sensor V3 calibration");
        } catch (IOException e) {
            return;
        }
        ReadWriteFile.writeFile(file(), w.toString());
    }

    private static double get(Properties p, String key, double fallback) {
        try {
            return Double.parseDouble(p.getProperty(key, Double.toString(fallback)));
        } catch (NumberFormatException e) {
            return fallback;
        }
    }
}
