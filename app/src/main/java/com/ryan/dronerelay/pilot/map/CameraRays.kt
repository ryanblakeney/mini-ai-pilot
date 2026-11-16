package com.ryan.dronerelay.pilot.map

/**
 * Depth pixel -> world ray directions (MAP1_GUIDE.md step 5, convention in M5_DESIGN §4):
 * subsample the depth frame to cfg.raysY x cfg.raysX unit directions in the world NED frame,
 * row-major, FloatArray(3 * raysX * raysY).
 */
object CameraRays {
    fun directions(pose: GridPose, frame: DepthFrame, cfg: GridConfig): FloatArray = TODO("MAP-1 step 5: pixel ray normalize(u*r + v*dcam + f) with f=(cos psi cos b, sin psi cos b, -sin b), r=(-sin psi, cos psi, 0), dcam=cross(f,r) — see docs/MAP1_GUIDE.md")
}
