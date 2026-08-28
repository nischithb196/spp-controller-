package com.esp32.rccarcontroller.data.bluetooth

import java.io.OutputStream
import kotlinx.coroutines.test.StandardTestDispatcher
import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.runTest
import org.junit.Assert.assertTrue
import org.junit.Test

class CommandQueueTest {
    @Test fun `rapid joystick updates never exceed twenty frames per second`() = runTest {
        val output = RecordingOutputStream()
        val queue = CommandQueue(
            outputStreamProvider = { output },
            onWriteFailure = { throw it },
            dispatcher = StandardTestDispatcher(testScheduler),
            clockMillis = { testScheduler.currentTime }
        )
        queue.start(backgroundScope)
        repeat(100) { index ->
            queue.offer("F${index.toString().padStart(2, '0')}R00")
            advanceTimeBy(10)
        }
        queue.stop()
        assertTrue("Expected no more than 20 writes in 1 second; got ${output.frames.size}", output.frames.size <= 20)
    }

    private class RecordingOutputStream : OutputStream() {
        val frames = mutableListOf<String>()
        override fun write(value: Int) = Unit
        override fun write(bytes: ByteArray, offset: Int, length: Int) {
            frames += String(bytes, offset, length, Charsets.UTF_8).trim()
        }
    }
}
