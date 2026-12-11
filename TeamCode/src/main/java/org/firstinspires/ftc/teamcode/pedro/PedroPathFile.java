package org.firstinspires.ftc.teamcode.pedro;

import android.content.Context;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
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
import java.util.Collections;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * Loads paths saved from the Pedro Pathing web visualizer (the "Save" .pp.json file),
 * so autos don't need coordinates copied in by hand.
 *
 * <p>Where the file is read from, in order:
 * <ol>
 *   <li>Robot storage: {@code /sdcard/FIRST/autos/<name>} - update without rebuilding:
 *       {@code adb push AutoSeraph.pp.json /sdcard/FIRST/autos/}</li>
 *   <li>Built into the app: {@code TeamCode/src/main/assets/autos/<name>}</li>
 * </ol>
 * Delete the robot-storage copy to go back to the built-in one.
 *
 * <p>Each path segment is looked up by the name given to it in the visualizer, e.g.
 * {@code paths.get("advanceToFirstShot")}. A segment starts where the previous one
 * (in the visualizer's sequence order) ends; the first starts at the start point.
 */
public final class PedroPathFile {
    public static final String FOLDER = "autos";

    private static final PoseFactory DEGREES = PoseFactory.degrees();

    private final String fileName;
    private final String source;
    private final Pose startPose;
    private final Map<String, Path> paths;

    private PedroPathFile(String fileName, String source, Pose startPose, Map<String, Path> paths) {
        this.fileName = fileName;
        this.source = source;
        this.startPose = startPose;
        this.paths = paths;
    }

    /** Loads {@code fileName} (e.g. "AutoSeraph.pp.json"), preferring the copy on robot storage. */
    public static PedroPathFile load(Context context, String fileName) {
        File override = new File(new File(AppUtil.FIRST_FOLDER, FOLDER), fileName);
        String source;
        String json;
        try {
            if (override.isFile()) {
                source = "robot storage (" + override.getPath() + ")";
                try (InputStream in = new FileInputStream(override)) {
                    json = readAll(in);
                }
            } else {
                source = "built into app";
                try (InputStream in = context.getAssets().open(FOLDER + "/" + fileName)) {
                    json = readAll(in);
                }
            }
        } catch (IOException e) {
            throw new IllegalStateException("Path file " + fileName + " not found on robot storage ("
                    + override.getPath() + ") or in app assets/" + FOLDER + "/", e);
        }

        try {
            return parse(fileName, source, json);
        } catch (JSONException | RuntimeException e) {
            throw new IllegalStateException("Path file " + fileName + " from " + source
                    + " is invalid: " + e.getMessage(), e);
        }
    }

    static PedroPathFile parse(String fileName, String source, String json) throws JSONException {
        JSONObject root = new JSONObject(json);

        JSONObject start = root.getJSONObject("startPoint");
        Pose startPose = DEGREES.of(start.getDouble("x"), start.getDouble("y"), start.getDouble("headingDeg"));

        JSONArray lines = root.getJSONArray("lines");
        Map<String, JSONObject> linesById = new HashMap<>();
        List<JSONObject> ordered = new ArrayList<>();
        for (int i = 0; i < lines.length(); i++) {
            JSONObject line = lines.getJSONObject(i);
            linesById.put(line.optString("id"), line);
            ordered.add(line);
        }

        // Use the visualizer's sequence order when present; it is the order the robot drives.
        JSONArray sequence = root.optJSONArray("sequence");
        if (sequence != null && sequence.length() > 0) {
            ordered.clear();
            for (int i = 0; i < sequence.length(); i++) {
                JSONObject step = sequence.getJSONObject(i);
                if (!"path".equals(step.optString("kind"))) {
                    continue; // waits etc. are handled in the OpMode's Java code
                }
                JSONObject line = linesById.get(step.getString("lineId"));
                if (line == null) {
                    throw new JSONException("sequence refers to missing path " + step.getString("lineId"));
                }
                ordered.add(line);
            }
        }

        Map<String, Path> paths = new LinkedHashMap<>();
        Pose previousEnd = startPose;
        for (JSONObject line : ordered) {
            String name = line.getString("name");
            if (name.isEmpty()) {
                throw new JSONException("a path has no name; name every path in the visualizer");
            }
            if (paths.containsKey(name)) {
                throw new JSONException("two paths are named \"" + name + "\"");
            }

            JSONObject end = line.getJSONObject("endPoint");
            Pose endPoint = DEGREES.of(end.getDouble("x"), end.getDouble("y"), 0);

            JSONArray controls = line.optJSONArray("controlPoints");
            Path path;
            if (controls == null || controls.length() == 0) {
                path = Paths.line(previousEnd, endPoint);
            } else {
                Pose[] points = new Pose[controls.length() + 2];
                points[0] = previousEnd;
                for (int i = 0; i < controls.length(); i++) {
                    JSONObject c = controls.getJSONObject(i);
                    points[i + 1] = DEGREES.of(c.getDouble("x"), c.getDouble("y"), 0);
                }
                points[points.length - 1] = endPoint;
                path = Paths.curve(points);
            }

            paths.put(name, withHeading(name, path, line.getJSONObject("heading")));
            previousEnd = endPoint;
        }

        return new PedroPathFile(fileName, source, startPose, Collections.unmodifiableMap(paths));
    }

    private static Path withHeading(String name, Path path, JSONObject heading) throws JSONException {
        String type = heading.getString("type");
        switch (type) {
            case "constant":
                return path.constant(DEGREES.of(0, 0, heading.getDouble("degrees")));
            case "linear":
                return path.linear(DEGREES.of(0, 0, heading.getDouble("startDeg")),
                        DEGREES.of(0, 0, heading.getDouble("endDeg")));
            case "tangential":
            case "tangent":
                return heading.optBoolean("reverse") ? path.reverseTangent() : path.tangent();
            default:
                throw new JSONException("path \"" + name + "\" uses heading type \"" + type
                        + "\", which PedroPathFile doesn't support yet (use constant, linear or tangential)");
        }
    }

    private static String readAll(InputStream in) throws IOException {
        ByteArrayOutputStream out = new ByteArrayOutputStream();
        byte[] buffer = new byte[8192];
        int n;
        while ((n = in.read(buffer)) != -1) {
            out.write(buffer, 0, n);
        }
        return new String(out.toByteArray(), StandardCharsets.UTF_8);
    }

    /** The robot's starting pose from the file; pass to {@code follower.setPose}. */
    public Pose startPose() {
        return startPose;
    }

    /** The path with this name in the visualizer. Fails loudly if it isn't in the file. */
    public Path get(String name) {
        Path path = paths.get(name);
        if (path == null) {
            throw new IllegalArgumentException("Path \"" + name + "\" is not in " + fileName
                    + " (from " + source + "). Paths in the file: " + paths.keySet());
        }
        return path;
    }

    /** Throws now, during init, if any of these names is missing from the file. */
    public void require(String... names) {
        for (String name : names) {
            get(name);
        }
    }

    public List<String> names() {
        return new ArrayList<>(paths.keySet());
    }

    /** Where the file came from, for telemetry: robot storage or built into the app. */
    public String source() {
        return source;
    }

    public String fileName() {
        return fileName;
    }
}
