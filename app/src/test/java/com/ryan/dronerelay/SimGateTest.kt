package com.ryan.dronerelay

import org.junit.Assert.*
import org.junit.Test

/**
 * The real decision function DjiLink.sendVel/sendGroundVel uses (SimGate is pure JVM; DjiLink itself is not JVM-instantiable).
 * The invariant under test: sim-off -> the send stick refuses, even with control armed.
 */
class SimGateTest {
    @Test fun freshGateRefusesStickEvenWithControlArmed() {
        val g = SimGate()
        assertFalse(g.simConfirmed)                                                   // never true by default
        assertFalse(SimGate.permitStick(g.simConfirmed, true))                        // sim-off + control on -> sendStick refuses
    }
    @Test fun confirmedSimLetsTheStickThrough() {
        val g = SimGate()
        g.confirmStarted(System.currentTimeMillis())
        assertTrue(g.simConfirmed)
        assertTrue(SimGate.permitStick(g.simConfirmed, true))                         // sim-on + control on -> passes
    }
    @Test fun controlOffStillRefusedEvenWithSimOn() {
        val g = SimGate(); g.confirmStarted(1L)
        assertFalse(SimGate.permitStick(g.simConfirmed, false))                       // disarm still gates
    }
    @Test fun stoppedGateRefusesAgain() {
        val g = SimGate()
        g.confirmStarted(1L); g.confirmStopped()
        assertFalse(g.simConfirmed)
        assertFalse(SimGate.permitStick(g.simConfirmed, true))                        // stop closes the gate again
    }
    @Test fun confirmStartedStoresStartedMs() {
        val g = SimGate()
        g.confirmStarted(1_700_000_000_000L)
        assertTrue(g.simStartedMs > 0)
    }

    @Test fun liveFlightUnlockPermitsStickAndRelocksCleanly() {
        val g = SimGate()
        assertFalse(g.liveFlightUnlocked)
        assertFalse(g.permitStickLive(true))
        g.unlockLiveFlight()
        assertTrue(g.liveFlightUnlocked)
        assertTrue(g.permitStickLive(true))
        assertFalse(g.permitStickLive(false))
        g.lockLiveFlight()
        assertFalse(g.liveFlightUnlocked)
        assertFalse(g.permitStickLive(true))
    }

    @org.junit.Test fun simHomeSkipsNanAndZero() {
        org.junit.Assert.assertFalse(SimGate.validHome(Double.NaN, Double.NaN))
        org.junit.Assert.assertFalse(SimGate.validHome(0.0, 0.0))
        org.junit.Assert.assertTrue(SimGate.validHome(32.4, -86.3))
        org.junit.Assert.assertEquals(32.4 to -86.3, SimGate.pickHome(listOf(Double.NaN to Double.NaN, null, 0.0 to 0.0, 32.4 to -86.3, 1.0 to 1.0)))
        org.junit.Assert.assertNull(SimGate.pickHome(listOf(Double.NaN to 1.0, null)))
    }
}
