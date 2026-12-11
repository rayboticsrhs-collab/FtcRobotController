package org.firstinspires.ftc.teamcode.pedro

import android.content.Context
import com.pedropathing.api.Paths
import com.pedropathing.api.PoseFactory
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import org.firstinspires.ftc.robotcore.internal.system.AppUtil
import org.json.JSONArray
import org.json.JSONObject
import java.io.File

/**
 * Loads paths saved from the Pedro Pathing web visualizer (https://visualizer.pedropathing.com),
 * so autos don't need coordinates copied in by hand.
 *
 * Where the file is read from, in order:
 * 1. Robot storage: `/sdcard/FIRST/autos/<name>`. Update without rebuilding:
 *    `adb push AutoSeraph.pp.json /sdcard/FIRST/autos/`
 * 2. Built into the app: `TeamCode/src/main/assets/autos/<name>`
 *
 * Delete the robot-storage copy to go back to the built-in one.
 *
 * Each path is looked up by the name it has in the visualizer, e.g. `paths.get("advanceToFirstShot")`.
 * A path starts where the previous one (in the visualizer's sequence order) ends; the first starts
 * at the start point.
 *
 * From Java: `PedroPathFile.load(...)`, `paths.get("name")`, `paths.getStartPose()`,
 * `paths.getSource()`, `paths.getNames()`.
 */
class PedroPathFile private constructor(
    val fileName: String,
    /** Where the file came from, for telemetry: robot storage or built into the app. */
    val source: String,
    /** The robot's starting pose from the file; pass to `follower.setPose`. */
    val startPose: Pose,
    private val paths: Map<String, Path>,
) {
    /** Path names in driving order. */
    val names: List<String> get() = paths.keys.toList()

    /** The path with this name in the visualizer. Fails loudly if it isn't in the file. */
    fun get(name: String): Path = paths[name]
        ?: throw IllegalArgumentException(
            "Path \"$name\" is not in $fileName (from $source). Paths in the file: $names"
        )

    /** Throws now, during init, if any of these names is missing from the file. */
    fun require(vararg names: String) = names.forEach { get(it) }

    companion object {
        const val FOLDER = "autos"

        private val DEGREES = PoseFactory.degrees()

        /** Loads [fileName] (e.g. "AutoSeraph.pp.json"), preferring the copy on robot storage. */
        @JvmStatic
        fun load(context: Context, fileName: String): PedroPathFile {
            val robotFile = File(File(AppUtil.FIRST_FOLDER, FOLDER), fileName)
            val (source, json) = try {
                if (robotFile.isFile) {
                    "robot storage (${robotFile.path})" to robotFile.readText()
                } else {
                    "built into app" to context.assets.open("$FOLDER/$fileName")
                        .bufferedReader().use { it.readText() }
                }
            } catch (e: java.io.IOException) {
                throw IllegalStateException(
                    "Path file $fileName not found on robot storage (${robotFile.path}) " +
                        "or in app assets/$FOLDER/", e
                )
            }

            return try {
                parse(fileName, source, json)
            } catch (e: Exception) {
                throw IllegalStateException("Path file $fileName from $source is invalid: ${e.message}", e)
            }
        }

        internal fun parse(fileName: String, source: String, json: String): PedroPathFile {
            val root = JSONObject(json)

            val start = root.getJSONObject("startPoint")
            val startPose = DEGREES.of(start.getDouble("x"), start.getDouble("y"), start.getDouble("headingDeg"))

            val lines = root.getJSONArray("lines").objects()
            val linesById = lines.associateBy { it.optString("id") }

            // Use the visualizer's sequence order when present; it is the order the robot drives.
            // Waits and other steps are skipped: timing is handled in the OpMode's code.
            val sequence = root.optJSONArray("sequence")?.objects().orEmpty()
            val ordered = if (sequence.isEmpty()) lines else sequence
                .filter { it.optString("kind") == "path" }
                .map { step ->
                    val id = step.getString("lineId")
                    linesById[id] ?: error("sequence refers to missing path $id")
                }

            val paths = LinkedHashMap<String, Path>()
            var previousEnd = startPose
            for (line in ordered) {
                val name = line.getString("name")
                require(name.isNotEmpty()) { "a path has no name; name every path in the visualizer" }
                require(name !in paths) { "two paths are named \"$name\"" }

                val endPoint = line.getJSONObject("endPoint").toPoint()
                val controlPoints = line.optJSONArray("controlPoints")?.objects().orEmpty().map { it.toPoint() }

                val path = if (controlPoints.isEmpty()) {
                    Paths.line(previousEnd, endPoint)
                } else {
                    Paths.curve(previousEnd, *controlPoints.toTypedArray(), endPoint)
                }

                paths[name] = path.withHeading(name, line.getJSONObject("heading"))
                previousEnd = endPoint
            }

            return PedroPathFile(fileName, source, startPose, paths)
        }

        private fun Path.withHeading(name: String, heading: JSONObject): Path =
            when (val type = heading.getString("type")) {
                "constant" -> constant(degrees(heading.getDouble("degrees")))
                "linear" -> linear(degrees(heading.getDouble("startDeg")), degrees(heading.getDouble("endDeg")))
                "tangential", "tangent" -> if (heading.optBoolean("reverse")) reverseTangent() else tangent()
                else -> error(
                    "path \"$name\" uses heading type \"$type\", which PedroPathFile doesn't support yet " +
                        "(use constant, linear or tangential)"
                )
            }

        /** A pose that only carries a heading, for Pedro's heading methods. */
        private fun degrees(heading: Double): Pose = DEGREES.of(0.0, 0.0, heading)

        private fun JSONObject.toPoint(): Pose = DEGREES.of(getDouble("x"), getDouble("y"), 0.0)

        private fun JSONArray.objects(): List<JSONObject> = (0 until length()).map { getJSONObject(it) }
    }
}
