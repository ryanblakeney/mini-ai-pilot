package com.ryan.dronerelay

/**
 * DJI MSDK v4 virtual-stick argument order, pinned by a unit test (DjiAxesTest).
 *
 * FlightControlData(pitch, roll, yaw, verticalThrottle) - the constructor stores arg 1 in `pitch` and arg 2 in `roll`
 * (verified by disassembling dji-sdk-provided-4.18.jar, 2026-11-15). In VELOCITY mode DJI defines
 *   pitch = velocity along the Y axis (BODY: right, GROUND: east)
 *   roll  = velocity along the X axis (BODY: forward, GROUND: north)
 * (DJI API reference DJIVirtualStickFlightControlData; DJI's sample app maps the joystick's horizontal axis to pitch.)
 * The names are counter-intuitive; until 0.13.3 the app passed forward/north as arg 1 (= pitch) and the real aircraft
 * would have flown sideways - the simulator link never exercised this path.
 * Throttle: positive = UP. Yaw: deg/s, positive = clockwise.
 */
object DjiAxes {
    /** Body frame: forward, right, down (m/s, down positive) and yaw rate -> constructor args (pitch, roll, yaw, throttle). */
    fun body(fwd: Float, right: Float, down: Float, yawRate: Float): FloatArray = floatArrayOf(right, fwd, yawRate, -down)

    /** Ground frame: north, east, down (m/s, down positive) and yaw rate -> constructor args (pitch, roll, yaw, throttle). */
    fun ground(vn: Float, ve: Float, vd: Float, yawRate: Float): FloatArray = floatArrayOf(ve, vn, yawRate, -vd)
}
