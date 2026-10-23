package org.firstinspires.ftc.teamcode.pathing;

import com.pedropathing.api.Paths;
import com.pedropathing.config.Modifier;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.delays.Delay;
import dev.nextftc.core.commands.groups.SequentialGroup;

/**
 * Loads a Pedro Visualizer {@code .pp} file from the hub and turns it into Pedro 3 paths.
 *
 * Copy files to {@code /sdcard/FIRST/paths/} (see {@link #DIRECTORY}); changing a path then
 * needs no rebuild, just a re-copy and re-Init.
 *
 * Supported: lines and curves (any number of control points), tangential / reversed
 * tangential / linear / constant heading, and waitBeforeMs / waitAfterMs.
 */
public final class PathFile {

    public static final File DIRECTORY = new File(AppUtil.FIRST_FOLDER, "paths");

    /** Where the robot must be placed before Start. */
    public final Pose start;
    /** Paths in the file's sequence order. */
    public final List<Path> paths;

    private final List<Double> waitBefore = new ArrayList<>();
    private final List<Double> waitAfter = new ArrayList<>();

    private PathFile(Pose start, List<Path> paths) {
        this.start = start;
        this.paths = paths;
    }

    /** Loads {@code DIRECTORY/fileName}; every path gets {@code modifiers} (e.g. a speed limit). */
    public static PathFile load(String fileName, Modifier... modifiers) {
        File file = new File(DIRECTORY, fileName);
        try {
            String json = read(file);
            return parse(new JSONObject(json), modifiers);
        } catch (IOException e) {
            throw new IllegalStateException("Can't read " + file + ". Copy the .pp file there first.", e);
        } catch (JSONException e) {
            throw new IllegalStateException(file + " is not a valid Pedro Visualizer file: " + e.getMessage(), e);
        }
    }

    // java.nio.file isn't available on the Control Hub's Android version.
    private static String read(File file) throws IOException {
        try (InputStream in = new FileInputStream(file)) {
            ByteArrayOutputStream out = new ByteArrayOutputStream();
            byte[] buffer = new byte[8192];
            for (int n; (n = in.read(buffer)) != -1; ) out.write(buffer, 0, n);
            return new String(out.toByteArray(), StandardCharsets.UTF_8);
        }
    }

    private static PathFile parse(JSONObject root, Modifier[] modifiers) throws JSONException {
        JSONObject startJson = root.getJSONObject("startPoint");
        Pose start = new Pose(startJson.getDouble("x"), startJson.getDouble("y"),
                Math.toRadians(startJson.optDouble("headingDeg", 0)));

        Map<String, JSONObject> linesById = new HashMap<>();
        JSONArray lines = root.getJSONArray("lines");
        for (int i = 0; i < lines.length(); i++) {
            JSONObject line = lines.getJSONObject(i);
            linesById.put(line.getString("id"), line);
        }

        List<Path> paths = new ArrayList<>();
        PathFile file = new PathFile(start, paths);
        Pose from = start;
        JSONArray sequence = root.getJSONArray("sequence");
        for (int i = 0; i < sequence.length(); i++) {
            JSONObject step = sequence.getJSONObject(i);
            if (!"path".equals(step.optString("kind"))) continue;

            JSONObject line = linesById.get(step.getString("lineId"));
            if (line == null) throw new JSONException("sequence refers to missing line " + step.getString("lineId"));

            Pose to = point(line.getJSONObject("endPoint"));
            paths.add(heading(geometry(from, line, to), line.getJSONObject("heading")).with(modifiers));
            file.waitBefore.add(line.optDouble("waitBeforeMs", 0) / 1000.0);
            file.waitAfter.add(line.optDouble("waitAfterMs", 0) / 1000.0);
            from = to;
        }
        return file;
    }

    private static Path geometry(Pose from, JSONObject line, Pose to) throws JSONException {
        JSONArray controls = line.optJSONArray("controlPoints");
        if (controls == null || controls.length() == 0) return Paths.line(from, to);

        Pose[] points = new Pose[controls.length() + 2];
        points[0] = from;
        for (int i = 0; i < controls.length(); i++) points[i + 1] = point(controls.getJSONObject(i));
        points[points.length - 1] = to;
        return Paths.curve(points);
    }

    private static Path heading(Path path, JSONObject heading) throws JSONException {
        switch (heading.getString("type")) {
            case "tangential":
                return heading.optBoolean("reverse") ? path.reverseTangent() : path.tangent();
            case "linear":
                return path.linear(Math.toRadians(heading.getDouble("startDeg")),
                        Math.toRadians(heading.getDouble("endDeg")));
            case "constant":
                return path.constant(Math.toRadians(heading.getDouble("degrees")));
            default:
                throw new JSONException("unsupported heading type " + heading.getString("type"));
        }
    }

    private static Pose point(JSONObject json) throws JSONException {
        return new Pose(json.getDouble("x"), json.getDouble("y"));
    }

    /** Follows every path in order, including the file's waits. */
    public Command followAll() {
        List<Command> steps = new ArrayList<>();
        for (int i = 0; i < paths.size(); i++) {
            if (waitBefore.get(i) > 0) steps.add(new Delay(waitBefore.get(i)));
            steps.add(new FollowPath(paths.get(i)));
            if (waitAfter.get(i) > 0) steps.add(new Delay(waitAfter.get(i)));
        }
        return new SequentialGroup(steps.toArray(new Command[0]));
    }
}
