package com.ryan.dronerelay

import org.junit.Assert.*
import org.junit.Test
import java.io.DataInputStream
import java.io.DataOutputStream
import java.net.ServerSocket
import java.net.Socket
import java.util.concurrent.ConcurrentLinkedQueue
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicInteger

/**
 * JVM regression tests for the sim link against a fake bridge speaking the same length-framed wire protocol
 * ([type:1]['T'|'F'|'V'|'C'][length:4 BE][payload]). Guards the NAV1-R fix: control frames must be written
 * off the CALLER's thread (the Android UI thread threw NetworkOnMainThreadException which was swallowed and
 * logged as "sim enable: not connected"), the done callback must fire exactly once, and a fresh link after a
 * redial must write to the NEW socket only.
 */
class SimLinkTest {

    /** Fake laptop bridge: accepts one client, pushes one telemetry 'T' frame so the link is live, records every frame the phone sends. */
    private class FakeBridge : AutoCloseable {
        private val server = ServerSocket(0)
        val frames = ConcurrentLinkedQueue<Pair<Char, String>>()
        private val frameCount = AtomicInteger()
        @Volatile private var live = true
        @Volatile private var client: Socket? = null

        val port: Int get() = server.localPort
        val received: Int get() = frameCount.get()

        init {
            Thread {
                try {
                    val s = server.accept(); client = s
                    val tele = """{"t":1,"yaw":90,"lat":47.0,"lon":8.0,"alt":10.0,"batt":90,"homeSet":true,"homeLat":47.0,"homeLon":8.0}"""
                    val b = tele.toByteArray()
                    val o = DataOutputStream(s.getOutputStream())
                    synchronized(o) { o.writeByte('T'.code); o.writeInt(b.size); o.write(b); o.flush() }
                    val inp = DataInputStream(s.getInputStream())
                    while (live) {
                        val type = inp.readUnsignedByte().toChar()
                        val len = inp.readInt()
                        val buf = ByteArray(len); inp.readFully(buf)
                        frames.add(type to String(buf))
                        frameCount.incrementAndGet()
                    }
                } catch (_: Exception) { }   // socket closed at test teardown: expected
            }.apply { isDaemon = true; name = "fake-bridge" }.start()
        }

        fun awaitFrames(n: Int, ms: Long = 5000): Boolean {
            val deadline = System.currentTimeMillis() + ms
            while (frameCount.get() < n && System.currentTimeMillis() < deadline) Thread.sleep(10)
            return frameCount.get() >= n
        }

        override fun close() {
            live = false
            try { client?.close() } catch (_: Exception) { }
            try { server.close() } catch (_: Exception) { }
        }
    }

    private fun waitConnected(link: SimLink, ms: Long = 5000) {
        val deadline = System.currentTimeMillis() + ms
        while (link.status != "simulator connected" && System.currentTimeMillis() < deadline) Thread.sleep(10)
        assertEquals("link never connected", "simulator connected", link.status)
    }

    @Test fun enableControlReachesBridgeAndDoneFiresOkOnce() {
        FakeBridge().use { bridge ->
            val link = SimLink("127.0.0.1", bridge.port)
            link.onLog = { }
            link.connect()
            waitConnected(link)
            val dl = CountDownLatch(1)
            val calls = AtomicInteger()
            var result: Pair<Boolean, String>? = null
            link.enableControl { ok, msg -> result = ok to msg; calls.incrementAndGet(); dl.countDown() }
            assertTrue("enable done callback never fired", dl.await(5, TimeUnit.SECONDS))
            assertEquals("done callback must fire exactly once", 1, calls.get())
            assertEquals(true to "ok", result)
            assertTrue("bridge never received any frame", bridge.awaitFrames(1))
            val c = bridge.frames.first { it.first == 'C' }
            assertTrue("C frame was not the enable command: ${c.second}", c.second.contains("\"enable\""))
            // controlOn is now set: a velocity command must reach the bridge as a 'V' frame too
            assertTrue(link.sendVel(VelCmd(1.0f, 0.0f, 0.0f, 0.0f)))
            assertTrue("V frame never arrived at the bridge", bridge.awaitFrames(2))
            assertTrue(bridge.frames.any { it.first == 'V' && it.second.contains("\"fwd\":1.0") })
            link.disconnect()
        }
    }

    @Test fun controlAfterRedialLandsOnNewConnectionOnly() {
        FakeBridge().use { old ->
            val l1 = SimLink("127.0.0.1", old.port)
            l1.onLog = { }
            l1.connect(); waitConnected(l1)
            val dl1 = CountDownLatch(1); l1.enableControl { _, _ -> dl1.countDown() }
            assertTrue(dl1.await(5, TimeUnit.SECONDS))
            assertTrue(old.awaitFrames(1))
            l1.disconnect()
            val staleCount = old.received

            FakeBridge().use { fresh ->
                val l2 = SimLink("127.0.0.1", fresh.port)
                l2.onLog = { }
                l2.connect(); waitConnected(l2)
                val dl2 = CountDownLatch(1)
                var ok2 = false
                l2.enableControl { ok, _ -> ok2 = ok; dl2.countDown() }
                assertTrue("enable on redial never completed", dl2.await(5, TimeUnit.SECONDS))
                assertTrue("enable on redial failed", ok2)
                assertTrue("new bridge never got the enable frame", fresh.awaitFrames(1))
                assertTrue(fresh.frames.any { it.first == 'C' && it.second.contains("\"enable\"") })
                Thread.sleep(200)   // give any stale-stream write a chance to show up
                assertEquals("old (disconnected) bridge received traffic after the redial", staleCount, old.received)
                l2.disconnect()
            }
        }
    }

    @Test fun controlFromForeignThreadStillDelivers() {
        FakeBridge().use { bridge ->
            val link = SimLink("127.0.0.1", bridge.port)
            link.onLog = { }
            link.connect(); waitConnected(link)
            val dl = CountDownLatch(1)
            var ok = false
            // Stand in for the Android main thread: a thread that is neither the link thread nor the tx thread.
            val caller = Thread { link.takeoff { o, _ -> ok = o; dl.countDown() } }
            caller.start(); caller.join(5000)
            assertTrue("takeoff done callback never fired", dl.await(5, TimeUnit.SECONDS))
            assertTrue("takeoff from foreign thread failed", ok)
            assertTrue("takeoff frame never arrived at the bridge", bridge.awaitFrames(1))
            assertTrue(bridge.frames.any { it.first == 'C' && it.second.contains("takeoff") })
            link.disconnect()
        }
    }
}
