package com.ryan.dronerelay.pilot.runner

import com.ryan.dronerelay.pilot.route.WaypointType
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertThrows
import org.junit.Test

class SimpleArgsTest {
    @Test fun parsesKeyValuesAndBooleans() {
        val m = SimpleArgs.parse(arrayOf("--host", "10.0.0.5", "--port", "9931", "--verbose", "--lead", "0.2"))
        assertEquals("10.0.0.5", m["host"])
        assertEquals("9931", m["port"])
        assertEquals("true", m["verbose"])
        assertEquals("0.2", m["lead"])
    }

    @Test fun typedGettersWithDefaults() {
        val m = SimpleArgs.parse(arrayOf("--port", "9931", "--lead", "0.25"))
        assertEquals(9931, SimpleArgs.int(m, "port", 9930))
        assertEquals(9930, SimpleArgs.int(m, "nope", 9930))
        assertEquals(0.25f, SimpleArgs.float(m, "lead", 0.3f), 1e-6f)
        assertEquals("runner.fpvlog.jsonl", SimpleArgs.str(m, "out", "runner.fpvlog.jsonl"))
        assertThrows(IllegalArgumentException::class.java) { SimpleArgs.int(m, "lead", 1) }
    }

    @Test fun rejectsPositional() {
        assertThrows(IllegalArgumentException::class.java) { SimpleArgs.parse(arrayOf("host", "x")) }
    }
}

class SimEndpointResolveTest {
    @Test fun defaultsToSimvmBridge() {
        val e = SimpleArgs.resolveSimEndpoint(emptyMap(), emptyMap())
        assertEquals("192.168.68.98", e.host)
        assertEquals(9930, e.port)
    }

    @Test fun envFallbackWhenNoFlag() {
        val e = SimpleArgs.resolveSimEndpoint(emptyMap(), mapOf("SIM_HOST" to "100.121.140.22:9930"))
        assertEquals("100.121.140.22", e.host)
        assertEquals(9930, e.port)
    }

    @Test fun flagBeatsEnv() {
        val m = SimpleArgs.parse(arrayOf("--sim-host", "10.0.0.5"))
        val e = SimpleArgs.resolveSimEndpoint(m, mapOf("SIM_HOST" to "100.121.140.22:9931"))
        assertEquals("10.0.0.5", e.host)
        assertEquals(9930, e.port)   // no port in value, no --port -> default port
    }

    @Test fun hostColonPortValue() {
        val m = SimpleArgs.parse(arrayOf("--sim-host", "100.121.140.22:9931"))
        val e = SimpleArgs.resolveSimEndpoint(m, emptyMap())
        assertEquals("100.121.140.22", e.host)
        assertEquals(9931, e.port)
    }

    @Test fun portFlagOverridesEmbeddedPort() {
        val m = SimpleArgs.parse(arrayOf("--sim-host", "10.0.0.5:9931", "--port", "9932"))
        val e = SimpleArgs.resolveSimEndpoint(m, emptyMap())
        assertEquals("10.0.0.5", e.host)
        assertEquals(9932, e.port)
    }

    @Test fun portFlagOverridesEnvPort() {
        val e = SimpleArgs.resolveSimEndpoint(SimpleArgs.parse(arrayOf("--port", "9933")), mapOf("SIM_HOST" to "10.0.0.5:9931"))
        assertEquals("10.0.0.5", e.host)
        assertEquals(9933, e.port)
    }

    @Test fun deprecatedHostAliasStillWorks() {
        val m = SimpleArgs.parse(arrayOf("--host", "192.0.2.7:9935"))
        val e = SimpleArgs.resolveSimEndpoint(m, emptyMap())
        assertEquals("192.0.2.7", e.host)
        assertEquals(9935, e.port)
    }

    @Test fun simHostWinsOverDeprecatedHost() {
        val m = SimpleArgs.parse(arrayOf("--host", "192.0.2.7", "--sim-host", "192.0.2.8"))
        assertEquals("192.0.2.8", SimpleArgs.resolveSimEndpoint(m, emptyMap()).host)
    }

    @Test fun bareSimHostFlagFallsThroughToDefault() {
        val m = SimpleArgs.parse(arrayOf("--sim-host", "--lead", "0.2"))
        assertEquals("192.168.68.98", SimpleArgs.resolveSimEndpoint(m, emptyMap()).host)
    }

    @Test fun rejectsBadEndpointValues() {
        assertThrows(IllegalArgumentException::class.java) { SimpleArgs.resolveSimEndpoint(mapOf("sim-host" to "10.0.0.5:notaport"), emptyMap()) }
        assertThrows(IllegalArgumentException::class.java) { SimpleArgs.resolveSimEndpoint(mapOf("sim-host" to "10.0.0.5:99999"), emptyMap()) }
        assertThrows(IllegalArgumentException::class.java) { SimpleArgs.resolveSimEndpoint(mapOf("sim-host" to ":9930"), emptyMap()) }
    }
}

class RouteParseTest {
    @Test fun defaultRouteMatchesCard() {
        val legs = defaultRoute(1.0f)
        assertEquals(3, legs.size)
        assertEquals(-11.7f, legs[0].n, 1e-5f); assertEquals(-3.0f, legs[0].e, 1e-5f)
        assertEquals(5f, legs[0].up, 1e-5f); assertEquals(WaypointType.NORMAL, legs[0].type)
        assertEquals(8.9f, legs[1].n, 1e-5f); assertEquals(-19.4f, legs[1].e, 1e-5f)
        assertEquals(21.4f, legs[2].n, 1e-5f); assertEquals(4.9f, legs[2].e, 1e-5f)
        assertEquals(WaypointType.LANDING, legs[2].type)
    }

    @Test fun parsesOverridesWithDefaultsFilled() {
        val legs = parseRoute("1,2;3,4,7;5,6,2,0.5,hover", 1.0f)
        assertEquals(3, legs.size)
        assertEquals(5f, legs[0].up, 1e-5f)                       // up default
        assertEquals(1.0f, legs[0].speedMps, 1e-5f)               // leg-speed default
        assertEquals(7f, legs[1].up, 1e-5f)
        assertEquals(0.5f, legs[2].speedMps, 1e-5f)
        assertEquals(WaypointType.HOVER, legs[2].type)
    }

    @Test fun rejectsGarbage() {
        assertThrows(IllegalArgumentException::class.java) { parseRoute("", 1f) }
        assertThrows(IllegalArgumentException::class.java) { parseRoute("1", 1f) }
        assertThrows(IllegalArgumentException::class.java) { parseRoute("a,b", 1f) }
        assertThrows(IllegalArgumentException::class.java) { parseRoute("1,2,3,4,BOGUS", 1f) }
    }
}

class RunnerSupportTest {
    private val json = """{"t":1,"pitch":0.1,"roll":0.2,"yaw":90.0,"lat":30.39509,"lon":-85.67,""" +
        """"alt":5.0,"vn":1.0,"ve":0.0,"vd":0.0,"batt":100,"gimbal":0.0,"flying":true,"sats":12,""" +
        """"homeSet":true,"homeLat":30.395,"homeLon":-85.670}"""

    @Test fun bridgeTelemetryFieldsParse() {
        val t = parseTelemetryJson(json, 12345L)
        assertEquals(12345L, t.tMs)                 // LOCAL receive time wins over bridge "t"
        assertEquals("sim", t.source)
        assertEquals(90.0, t.yaw, 1e-9)
        assertEquals(5.0, t.altM, 1e-9)
        assertEquals(1.0, t.velN, 1e-9)
        assertEquals(100, t.batteryPct)
        assertEquals(true, t.flying)
        assertEquals(true, t.homeSet)
        assertEquals(30.395, t.homeLat, 1e-9)
    }

    @Test fun robotOfIsHomeRelativeNed() {
        val t = parseTelemetryJson(json, 1000L)
        val r = robotOf(t, t.homeLat, t.homeLon)
        // lat +0.00009 deg -> +10.0188 m north (111320/deg); lon == home -> e ~ 0; down = -alt
        assertEquals(10.0188f, r.north, 0.01f)
        assertEquals(0f, r.east, 1e-3f)
        assertEquals(-5f, r.down, 1e-5f)
        assertEquals(90f, r.yawDeg, 1e-5f)
        assertEquals(true, r.valid)
    }

    @Test fun poseSourceNeedsHome() {
        val t = parseTelemetryJson(json, 1000L)
        val src = TelemPoseSource { t }
        assertNull(src.latest())                    // home not set yet
        src.homeLat = t.homeLat; src.homeLon = t.homeLon
        assertEquals(true, src.latest()?.valid)
    }

    @Test fun arrivalLinesParseBothFormats() {
        assertEquals(0 to 0.8, arrivalFromLog("wp 0 reached (0.8 m)"))
        assertEquals(1 to 1.9, arrivalFromLog("wp 1 reached (GPS limit: 1.9 m after 8 s close by)"))
        assertNull(arrivalLog("wp 2 skipped"))
        assertNull(arrivalFromLog("route finished (landing)"))
    }

    private fun arrivalLog(line: String) = arrivalFromLog(line)
}
