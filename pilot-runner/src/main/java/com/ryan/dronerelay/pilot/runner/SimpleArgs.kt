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

    /** Resolved bridge endpoint (host + effective port). */
    data class SimEndpoint(val host: String, val port: Int)

    /**
     * Resolve the sim bridge endpoint.
     * Precedence: --sim-host flag (or deprecated --host alias) > SIM_HOST env > DEFAULT_SIM_HOST:DEFAULT_SIM_PORT.
     * Value format is `host` or `host:port`; an explicit --port flag overrides the port part of any value.
     * env is injectable for testability; defaults to the process environment.
     * These defaults live ONLY in the runner — the :pilot module must never hard-code a sim IP
     * (it ships inside the phone app); PilotSourcePurityTest enforces that.
     */
    fun resolveSimEndpoint(m: Map<String, String>, env: Map<String, String> = System.getenv()): SimEndpoint {
        val portOverride = m["port"]?.toIntOrNull()
            ?: m["port"]?.let { throw IllegalArgumentException("--port: not an int: $it") }
        val raw = (m["sim-host"] ?: m["host"] ?: env["SIM_HOST"])
            ?.trim()?.takeIf { it.isNotEmpty() && it != "true" }   // bare "--sim-host" with no value -> fall through
        var host = DEFAULT_SIM_HOST
        var port = DEFAULT_SIM_PORT
        if (raw != null) {
            val colon = raw.lastIndexOf(':')
            if (colon >= 0) {
                host = raw.substring(0, colon)
                val p = raw.substring(colon + 1).toIntOrNull()
                require(p != null && p in 1..65535) { "bad sim endpoint '$raw' (expected host or host:port)" }
                port = p
            } else host = raw
            require(host.isNotEmpty()) { "bad sim endpoint '$raw' (empty host)" }
        }
        return SimEndpoint(host, portOverride ?: port)
    }

    const val DEFAULT_SIM_HOST = "192.168.68.98"   // Linux sim VM 'simvm' — nav1_simlink-compatible bridge
    const val DEFAULT_SIM_PORT = 9930
}
