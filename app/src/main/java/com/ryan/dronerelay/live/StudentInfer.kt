package com.ryan.dronerelay.live

/**
 * The IMIT-2 student policy as LiveMapper sees it: 465 observation features -> action (a0, a1)
 * in -1..1 (twin units). Pure interface so JVM tests can inject a fake; the real implementation
 * is StudentNet (ONNX Runtime, Android assets). SHADOW ONLY: the output goes to the gate + the
 * log, never to a command channel.
 */
fun interface StudentInfer {
    fun infer(obs: FloatArray): FloatArray
}
