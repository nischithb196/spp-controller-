package com.esp32.rccarcontroller.data.bluetooth

import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.CoroutineDispatcher
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.channels.Channel
import kotlinx.coroutines.delay
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import kotlinx.coroutines.selects.select
import java.io.IOException
import java.io.OutputStream

/** Conflated command writer; it emits at most one frame every 50 ms. */
class CommandQueue(
    private val outputStreamProvider: () -> OutputStream?,
    private val onWriteFailure: (IOException) -> Unit,
    private val dispatcher: CoroutineDispatcher = Dispatchers.IO,
    private val clockMillis: () -> Long = System::currentTimeMillis
) {
    // Continuous joystick movement is intentionally conflated, but safety and
    // mode frames must never be overwritten by a newer joystick position.
    private val criticalChannel = Channel<String>(Channel.UNLIMITED)
    private val movementChannel = Channel<String>(Channel.CONFLATED)
    private var job: Job? = null
    private var lastWriteAt = 0L

    fun start(scope: CoroutineScope) {
        if (job?.isActive == true) return
        job = scope.launch(dispatcher) {
            while (isActive) {
                val immediateCritical = criticalChannel.tryReceive().getOrNull()
                var isCritical = immediateCritical != null
                var command = immediateCritical ?: (select<Pair<String, Boolean>?> {
                    criticalChannel.onReceiveCatching { it.getOrNull()?.let { frame -> frame to true } }
                    movementChannel.onReceiveCatching { it.getOrNull()?.let { frame -> frame to false } }
                } ?: break).let { queued ->
                    isCritical = queued.second
                    queued.first
                }
                val remainingDelay = (MIN_INTERVAL_MS - (clockMillis() - lastWriteAt)).coerceAtLeast(0)
                if (remainingDelay > 0) delay(remainingDelay)

                // A mode/stop frame which arrived during the rate-limit delay
                // takes priority over any stale joystick frame.
                criticalChannel.tryReceive().getOrNull()?.let {
                    command = it
                    isCritical = true
                }
                if (!isCritical) {
                    while (true) {
                        val latest = movementChannel.tryReceive().getOrNull() ?: break
                        command = latest
                    }
                }
                try {
                    val stream = outputStreamProvider() ?: throw IOException("Bluetooth is not connected")
                    stream.write((command + "\n").toByteArray(Charsets.UTF_8))
                    stream.flush()
                    lastWriteAt = clockMillis()
                } catch (error: IOException) {
                    onWriteFailure(error)
                }
            }
        }
    }

    /** Queue a current joystick position; older movement frames are discarded. */
    fun offer(command: String) { movementChannel.trySend(command) }

    /** Queue a mode or braking command reliably, ahead of pending movement. */
    fun offerCritical(command: String) {
        while (movementChannel.tryReceive().isSuccess) Unit
        criticalChannel.trySend(command)
    }

    fun stop() { job?.cancel(); job = null }
    fun close() {
        stop()
        criticalChannel.close()
        movementChannel.close()
    }

    private companion object { const val MIN_INTERVAL_MS = 50L }
}
