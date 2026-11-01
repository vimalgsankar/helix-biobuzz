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
 * The field defaults are the tuned values, so {@code new ColorSensorCalibration()} works
 * without a saved file. ColorLightTestOpMode can re-tune live and save to the hub; when a
 * saved file exists, {@link #load()} uses it instead of the defaults.
 */
public class ColorSensorCalibration {

    /**
     * BIOBUZZ scoring elements and their expected hue. The manual only names the parts
     * (Gopher ResisDent balls, am-5851_yellow / am-5852_red / am-5852_blue), so these hues
     * were measured from the official photos in Competition Manual Figures 9-13 / 9-14.
     * All three are highly saturated (~0.9+).
     */
    public enum GameElement {
        POLLEN("Pollen (yellow)", 46.0),
        RED_NECTAR("Red nectar", 358.0),
        BLUE_NECTAR("Blue nectar", 225.0);

        public final String label;
        public final double hueDeg;

        GameElement(String label, double hueDeg) {
            this.label = label;
            this.hueDeg = hueDeg;
        }
    }

    // A reading counts as an element if its hue is within this of the element's hue
    public static final double MATCH_TOLERANCE_DEG = 30.0;

    private static final String FILE_NAME = "color_sensor_calibration.properties";

    // Sensor gain (higher = brighter readings; too high saturates)
    public float gain = 2.0f;

    // Per-channel white balance multipliers, set by capturing a white target or by auto adjust.
    // Defaults from auto adjust against all three BIOBUZZ elements on 2026-10-31.
    public double redScale = 1.85;
    public double greenScale = 1.0;
    public double blueScale = 1.16;

    // Rotates hue (degrees) after white balance, for any remaining skew
    public double hueOffsetDeg = 0.0;

    // Below this saturation the reading counts as white/gray
    public double minSaturation = 0.25;

    // Exponential smoothing on readings: 0 = raw, closer to 1 = smoother but laggier
    public double smoothing = 0.5;

    // correctedCm = (rawCm - distanceOffsetCm) * distanceScale
    public double distanceOffsetCm = 0.0;
    public double distanceScale = 1.0;

    // Raw (uncorrected) RGB captured from each game element for auto adjust; null = not captured
    public final double[][] samples = new double[GameElement.values().length][];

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

    /** Stores a raw reading of a known game element and re-fits the channel scales to all captured elements. */
    public void captureSample(GameElement element, double r, double g, double b) {
        samples[element.ordinal()] = new double[]{r, g, b};
        autoAdjust();
    }

    /**
     * Adjusts the red and blue scales (relative to green; overall scale doesn't affect hue)
     * until the corrected hue of every captured element is as close as possible to its
     * expected hue. Starts from the current scales, so with a single captured element it
     * makes the smallest change that fixes that one.
     */
    public void autoAdjust() {
        double startR = Math.log(redScale / greenScale);
        double startB = Math.log(blueScale / greenScale);
        double lr = startR;
        double lb = startB;
        double best = fitCost(lr, lb, startR, startB);

        // Coordinate descent in log-space, halving the step until it's negligible
        for (double step = 0.5; step > 1e-4; step /= 2) {
            boolean improved = true;
            for (int iter = 0; improved && iter < 100; iter++) {
                improved = false;
                double[][] moves = {{step, 0}, {-step, 0}, {0, step}, {0, -step}};
                for (double[] m : moves) {
                    double c = fitCost(lr + m[0], lb + m[1], startR, startB);
                    if (c < best) {
                        best = c;
                        lr += m[0];
                        lb += m[1];
                        improved = true;
                    }
                }
            }
        }

        redScale = Math.exp(lr);
        greenScale = 1.0;
        blueScale = Math.exp(lb);
    }

    private double fitCost(double lr, double lb, double startR, double startB) {
        double rs = Math.exp(lr);
        double bs = Math.exp(lb);
        double cost = 0;
        for (GameElement e : GameElement.values()) {
            double[] s = samples[e.ordinal()];
            if (s == null) {
                continue;
            }
            double hue = wrapHue(hueOf(s[0] * rs, s[1], s[2] * bs) + hueOffsetDeg);
            double err = hueDiff(hue, e.hueDeg);
            cost += err * err;
        }
        // Small pull toward the starting scales so under-constrained fits don't wander
        cost += 1.0 * ((lr - startR) * (lr - startR) + (lb - startB) * (lb - startB));
        return cost;
    }

    /** Hue error (degrees) of a captured element under the current calibration, or NaN if not captured. */
    public double sampleError(GameElement element) {
        double[] s = samples[element.ordinal()];
        if (s == null) {
            return Double.NaN;
        }
        return hueDiff(correctedHue(s[0], s[1], s[2]), element.hueDeg);
    }

    public double correctedHue(double r, double g, double b) {
        return wrapHue(hueOf(r * redScale, g * greenScale, b * blueScale) + hueOffsetDeg);
    }

    public double correctedSaturation(double r, double g, double b) {
        return saturationOf(r * redScale, g * greenScale, b * blueScale);
    }

    /** The game element this raw reading looks like, or null if none match. */
    public GameElement classify(double r, double g, double b) {
        if (correctedSaturation(r, g, b) < minSaturation) {
            return null;
        }
        double hue = correctedHue(r, g, b);
        GameElement best = null;
        double bestErr = MATCH_TOLERANCE_DEG;
        for (GameElement e : GameElement.values()) {
            double err = Math.abs(hueDiff(hue, e.hueDeg));
            if (err <= bestErr) {
                best = e;
                bestErr = err;
            }
        }
        return best;
    }

    public double correctDistance(double rawCm) {
        return (rawCm - distanceOffsetCm) * distanceScale;
    }

    public static double hueOf(double r, double g, double b) {
        double max = Math.max(r, Math.max(g, b));
        double min = Math.min(r, Math.min(g, b));
        double d = max - min;
        if (d <= 1e-9) {
            return 0;
        }
        double h;
        if (max == r) {
            h = 60 * (((g - b) / d) % 6);
        } else if (max == g) {
            h = 60 * ((b - r) / d + 2);
        } else {
            h = 60 * ((r - g) / d + 4);
        }
        return wrapHue(h);
    }

    public static double saturationOf(double r, double g, double b) {
        double max = Math.max(r, Math.max(g, b));
        double min = Math.min(r, Math.min(g, b));
        return max <= 1e-9 ? 0 : (max - min) / max;
    }

    public static double wrapHue(double h) {
        return ((h % 360) + 360) % 360;
    }

    /** Signed shortest difference a - b in degrees, in [-180, 180). */
    public static double hueDiff(double a, double b) {
        return wrapHue(a - b + 180) - 180;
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
        for (GameElement e : GameElement.values()) {
            String s = p.getProperty("sample." + e.name());
            if (s == null) {
                continue;
            }
            String[] parts = s.split(",");
            try {
                c.samples[e.ordinal()] = new double[]{
                        Double.parseDouble(parts[0]), Double.parseDouble(parts[1]), Double.parseDouble(parts[2])
                };
            } catch (RuntimeException ignored) {
                // malformed sample; leave uncaptured
            }
        }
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
        for (GameElement e : GameElement.values()) {
            double[] s = samples[e.ordinal()];
            if (s != null) {
                p.setProperty("sample." + e.name(), s[0] + "," + s[1] + "," + s[2]);
            }
        }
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
