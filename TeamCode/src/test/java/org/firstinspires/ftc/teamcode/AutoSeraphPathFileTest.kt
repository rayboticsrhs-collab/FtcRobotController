package org.firstinspires.ftc.teamcode

import org.firstinspires.ftc.teamcode.pedro.PedroPathFile
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.File

/**
 * Checks the real AutoSeraph path file built into the app, so a bad save from the visualizer
 * is caught on a laptop instead of on the field.
 *
 * Run after replacing AutoSeraph.pp.json: ./gradlew :TeamCode:testDebugUnitTest
 */
class AutoSeraphPathFileTest {

    // Unit tests run from the TeamCode folder.
    private val file = File("src/main/assets/${PedroPathFile.FOLDER}/${AutoSeraph.PATH_FILE}")
    private val paths = PedroPathFile.parse(file.name, "test", file.readText())

    @Test
    fun `file has every path AutoSeraph uses`() {
        // Fails if a path was renamed or deleted in the visualizer.
        paths.require(*AutoSeraph.PATH_NAMES)
    }

    @Test
    fun `paths are in the order AutoSeraph drives them`() {
        assertEquals(AutoSeraph.PATH_NAMES.toList(), paths.names)
    }

    @Test
    fun `everything stays on the field`() {
        val field = 0.0..144.0 // inches
        for (name in paths.names) {
            val path = paths.get(name)
            for (step in 0..20) {
                val point = path.get(step / 20.0)
                assertTrue("$name leaves the field at (${point.x()}, ${point.y()})", point.x() in field && point.y() in field)
            }
        }
    }
}
