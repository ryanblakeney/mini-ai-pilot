package com.ryan.dronerelay.pilot.core

object Geo {
    /** World north/east/down velocity -> body forward/right/down using heading (degrees clockwise from north). */
    fun nedToBody(vn: Float, ve: Float, vd: Float, headingDeg: Float): Triple<Float, Float, Float> {
        val h = Math.toRadians(headingDeg.toDouble())
        val c = Math.cos(h).toFloat(); val s = Math.sin(h).toFloat()
        return Triple(vn * c + ve * s, -vn * s + ve * c, vd)
    }
    /** Body forward/right -> world north/east. */
    fun bodyToNe(fwd: Float, right: Float, headingDeg: Float): Pair<Float, Float> {
        val h = Math.toRadians(headingDeg.toDouble())
        val c = Math.cos(h).toFloat(); val s = Math.sin(h).toFloat()
        return Pair(fwd * c - right * s, fwd * s + right * c)
    }
    /** Metres north/east of (lat0,lon0) to (lat,lon); flat-earth, fine for < 1 km. */
    fun northEast(lat0: Double, lon0: Double, lat: Double, lon: Double): Pair<Float, Float> {
        val n = (lat - lat0) * 111_320.0
        val e = (lon - lon0) * 111_320.0 * Math.cos(Math.toRadians(lat0))
        return Pair(n.toFloat(), e.toFloat())
    }
}
