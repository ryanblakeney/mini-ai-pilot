package com.ryan.dronerelay.pilot.runner

import org.junit.Assert.assertEquals
import org.junit.Assert.assertThrows
import org.junit.Test

class Plan3dArgsTest {

    @Test fun rangesAndLists() {
        assertEquals((5000..5031).toList(), parseSeedSpec("5000-5031"))
        assertEquals(listOf(5000, 6000, 6001, 6002), parseSeedSpec("5000,6000-6002"))
        assertEquals(listOf(5001, 5000), parseSeedSpec("5001,5000"))   // order preserved, no sort
        assertEquals(listOf(5000), parseSeedSpec("5000,5000"))          // dedup
    }

    @Test fun blanksTolerated() {
        assertEquals(listOf(5000), parseSeedSpec(" 5000 ,, "))
    }

    @Test fun garbageRejected() {
        assertThrows(IllegalArgumentException::class.java) { parseSeedSpec("abc") }
        assertThrows(IllegalArgumentException::class.java) { parseSeedSpec("5031-5000") }
    }
}
