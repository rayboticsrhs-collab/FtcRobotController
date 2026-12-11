package org.firstinspires.ftc.teamcode.pedro

import com.pedropathing.paths.Path
import org.json.JSONArray
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * Tests for how PedroPathFile reads a visualizer save file.
 * Each test builds a small, made-up file so it checks one behavior at a time.
 *
 * Run them: ./gradlew :TeamCode:testDebugUnitTest
 * (or click the green arrow next to a test in Android Studio)
 */
class PedroPathFileTest {

    @Test
    fun `start pose comes from the file, in degrees`() {
        val file = load(saveFile(start = Triple(10.0, 20.0, 90.0), line("first", 30.0, 20.0)))

        assertEquals(10.0, file.startPose.x(), DELTA)
        assertEquals(20.0, file.startPose.y(), DELTA)
        assertEquals(90.0, Math.toDegrees(file.startPose.heading()), DELTA)
    }

    @Test
    fun `each path starts where the previous one ended`() {
        val file = load(
            saveFile(
                start = Triple(0.0, 0.0, 0.0),
                line("first", 10.0, 0.0),
                line("second", 10.0, 10.0),
            )
        )

        assertPointAt(file.get("first"), t = 0.0, x = 0.0, y = 0.0)
        assertPointAt(file.get("first"), t = 1.0, x = 10.0, y = 0.0)
        assertPointAt(file.get("second"), t = 0.0, x = 10.0, y = 0.0)
        assertPointAt(file.get("second"), t = 1.0, x = 10.0, y = 10.0)
    }

    @Test
    fun `control points make a curve that still ends at the end point`() {
        val file = load(
            saveFile(
                start = Triple(0.0, 0.0, 0.0),
                line("curvy", 20.0, 0.0, controlPoints = listOf(10.0 to 10.0)),
            )
        )
        val path = file.get("curvy")

        assertPointAt(path, t = 1.0, x = 20.0, y = 0.0)
        // Halfway along, the control point has pulled the curve up off the straight line.
        assertTrue("curve should bend toward the control point", path.get(0.5).y() > 1.0)
    }

    @Test
    fun `constant heading holds the same angle the whole way`() {
        val path = load(saveFile(line("p", 10.0, 0.0, heading = constantHeading(45.0)))).get("p")

        assertHeadingAt(path, t = 0.0, degrees = 45.0)
        assertHeadingAt(path, t = 1.0, degrees = 45.0)
    }

    @Test
    fun `linear heading turns from start angle to end angle`() {
        val path = load(saveFile(line("p", 10.0, 0.0, heading = linearHeading(0.0, 90.0)))).get("p")

        assertHeadingAt(path, t = 0.0, degrees = 0.0)
        assertHeadingAt(path, t = 1.0, degrees = 90.0)
    }

    @Test
    fun `paths follow the visualizer's sequence order, not the order they were drawn`() {
        val a = line("drawnFirst", 10.0, 0.0)
        val b = line("drawnSecond", 0.0, 10.0)
        val root = saveFile(start = Triple(0.0, 0.0, 0.0), a, b)
        // The robot drives drawnSecond first, then drawnFirst.
        root.put("sequence", JSONArray().put(pathStep(b)).put(pathStep(a)))

        val file = load(root)

        assertEquals(listOf("drawnSecond", "drawnFirst"), file.names)
        assertPointAt(file.get("drawnFirst"), t = 0.0, x = 0.0, y = 10.0)
    }

    @Test
    fun `asking for a path that isn't in the file lists the names that are`() {
        val file = load(saveFile(line("advanceToFirstShot", 10.0, 0.0)))

        val error = assertThrows(IllegalArgumentException::class.java) {
            file.require("advanceToFirstShot", "advanceToNowhere")
        }
        assertTrue(error.message!!, "advanceToNowhere" in error.message!!)
        assertTrue(error.message!!, "advanceToFirstShot" in error.message!!)
    }

    @Test
    fun `an unsupported heading type is rejected with its name`() {
        val heading = JSONObject().put("type", "piecewise")

        val error = assertThrows(IllegalStateException::class.java) {
            load(saveFile(line("wiggly", 10.0, 0.0, heading = heading)))
        }
        assertTrue(error.message!!, "piecewise" in error.message!!)
        assertTrue(error.message!!, "wiggly" in error.message!!)
    }

    @Test
    fun `two paths with the same name are rejected`() {
        assertThrows(IllegalArgumentException::class.java) {
            load(saveFile(line("same", 10.0, 0.0), line("same", 20.0, 0.0)))
        }
    }

    @Test
    fun `a path with no name is rejected`() {
        assertThrows(IllegalArgumentException::class.java) {
            load(saveFile(line("", 10.0, 0.0)))
        }
    }

    // ---- helpers: build a small save file in the same shape the visualizer writes ----

    private fun load(root: JSONObject) = PedroPathFile.parse("test.pp.json", "test", root.toString())

    private fun saveFile(vararg lines: JSONObject) = saveFile(Triple(0.0, 0.0, 0.0), *lines)

    private fun saveFile(start: Triple<Double, Double, Double>, vararg lines: JSONObject): JSONObject {
        val (x, y, heading) = start
        return JSONObject()
            .put("startPoint", JSONObject().put("x", x).put("y", y).put("headingDeg", heading))
            .put("lines", JSONArray(lines.toList()))
            .put("sequence", JSONArray(lines.map { pathStep(it) }))
    }

    private var nextId = 0

    private fun line(
        name: String,
        x: Double,
        y: Double,
        controlPoints: List<Pair<Double, Double>> = emptyList(),
        heading: JSONObject = constantHeading(0.0),
    ): JSONObject = JSONObject()
        .put("id", "line-${nextId++}")
        .put("name", name)
        .put("endPoint", JSONObject().put("x", x).put("y", y))
        .put("controlPoints", JSONArray(controlPoints.map { (cx, cy) -> JSONObject().put("x", cx).put("y", cy) }))
        .put("heading", heading)

    private fun pathStep(line: JSONObject) = JSONObject().put("kind", "path").put("lineId", line.getString("id"))

    private fun constantHeading(degrees: Double) = JSONObject().put("type", "constant").put("degrees", degrees)

    private fun linearHeading(startDeg: Double, endDeg: Double) =
        JSONObject().put("type", "linear").put("startDeg", startDeg).put("endDeg", endDeg)

    private fun assertPointAt(path: Path, t: Double, x: Double, y: Double) {
        val point = path.get(t)
        assertEquals("x at t=$t", x, point.x(), DELTA)
        assertEquals("y at t=$t", y, point.y(), DELTA)
    }

    private fun assertHeadingAt(path: Path, t: Double, degrees: Double) {
        assertEquals("heading at t=$t", degrees, Math.toDegrees(path.heading(t)), DELTA)
    }

    private companion object {
        const val DELTA = 1e-6
    }
}
