package com.ryan.dronerelay.pilot.runner

/**
 * Minimal `--key value` CLI parsing (no library on this tiny module).
 * A flag with no value (or followed by another --flag) becomes "true".
 * Throws IllegalArgumentException on a bare positional argument — Main turns that into usage + exit 64.
 */
object SimpleArgs {
    fun parse(args: Array<String>): Map<String, String> {
        val m = LinkedHashMap<String, String>()
        var i = 0
        while (i < args.size) {
            val a = args[i]
            require(a.startsWith("--")) { "unexpected argument '$a' (expected --key value)" }
            val key = a.substring(2)
            if (i + 1 < args.size && !args[i + 1].startsWith("--")) { m[key] = args[i + 1]; i += 2 }
            else { m[key] = "true"; i += 1 }
        }
        return m
    }

    fun str(m: Map<String, String>, key: String, def: String): String = m[key] ?: def
    fun int(m: Map<String, String>, key: String, def: Int): Int =
        m[key]?.toIntOrNull() ?: (m[key]?.let { throw IllegalArgumentException("--$key: not an int: $it") } ?: def)
    fun float(m: Map<String, String>, key: String, def: Float): Float =
        m[key]?.toFloatOrNull() ?: (m[key]?.let { throw IllegalArgumentException("--$key: not a number: $it") } ?: def)
}
