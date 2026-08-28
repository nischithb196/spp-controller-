package com.esp32.rccarcontroller.data.bluetooth

import android.annotation.SuppressLint
import android.bluetooth.BluetoothAdapter
import android.bluetooth.BluetoothManager
import android.bluetooth.BluetoothSocket
import android.content.Context
import com.esp32.rccarcontroller.domain.model.ConnectionState
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.CoroutineExceptionHandler
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.cancel
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.SharedFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asSharedFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.launch
import java.io.BufferedInputStream
import java.io.IOException
import java.util.UUID

/**
 * Process-singleton SPP transport, provided by AppModule. Socket work is isolated to Dispatchers.IO.
 */
class BluetoothService(context: Context) {
    private val adapter: BluetoothAdapter? = context.getSystemService(BluetoothManager::class.java)?.adapter
    private val exceptionHandler = CoroutineExceptionHandler { _, throwable ->
        _connectionState.value = ConnectionState.Error(throwable.message ?: "Bluetooth background worker failed")
    }
    private val scope = CoroutineScope(SupervisorJob() + Dispatchers.IO + exceptionHandler)
    private var socket: BluetoothSocket? = null
    private var target: ConnectionTarget? = null
    private var reconnectJob: Job? = null
    private val _connectionState = MutableStateFlow<ConnectionState>(ConnectionState.Disconnected)
    val connectionState: StateFlow<ConnectionState> = _connectionState.asStateFlow()
    private val _incomingLines = MutableSharedFlow<String>(extraBufferCapacity = 64)
    val incomingLines: SharedFlow<String> = _incomingLines.asSharedFlow()
    private val commandQueue = CommandQueue(
        outputStreamProvider = { socket?.outputStream },
        onWriteFailure = ::handleWriteFailure
    )

    init { commandQueue.start(scope) }

    @SuppressLint("MissingPermission")
    fun connect(name: String, macAddress: String) {
        val requestedTarget = ConnectionTarget(name, macAddress)
        target = requestedTarget
        reconnectJob?.cancel()
        scope.launch {
            _connectionState.value = ConnectionState.Connecting
            try {
                val freshSocket = establishSocket(requestedTarget)
                socket = freshSocket
                _connectionState.value = ConnectionState.Connected(requestedTarget.name, requestedTarget.macAddress)
                readLoop(freshSocket)
            } catch (error: IOException) {
                handleIoFailure(error)
            } catch (error: Exception) {
                _connectionState.value = ConnectionState.Error(error.message ?: "Bluetooth connection failed")
            }
        }
    }

    /** Every app-to-ESP32 command is serialized by the throttled queue. */
    /** Mode, brake, and discrete controls must not be overwritten by a joystick update. */
    fun enqueueCommand(frame: String) = commandQueue.offerCritical(frame)

    /** Joystick movement is deliberately conflated to keep latency bounded. */
    fun enqueueMovement(frame: String) = commandQueue.offer(frame)

    @SuppressLint("MissingPermission")
    private fun scheduleReconnect() {
        if (reconnectJob?.isActive == true) return
        val reconnectTarget = target ?: return
        reconnectJob = scope.launch {
            for (attempt in 0 until MAX_RETRY_ATTEMPTS) {
                delay(RETRY_DELAYS_MS[attempt])
                if (target != reconnectTarget || socket != null) return@launch
                try {
                    _connectionState.value = ConnectionState.Connecting
                    val freshSocket = establishSocket(reconnectTarget)
                    socket = freshSocket
                    _connectionState.value = ConnectionState.Connected(reconnectTarget.name, reconnectTarget.macAddress)
                    launch { readLoop(freshSocket) }
                    return@launch
                } catch (_: IOException) {
                    closeActiveSocket()
                } catch (error: Exception) {
                    closeActiveSocket()
                    _connectionState.value = ConnectionState.Error(error.message ?: "Bluetooth reconnection failed")
                    return@launch
                }
            }
            if (target == reconnectTarget && socket == null) {
                _connectionState.value = ConnectionState.Error("Connection lost. Tap to reconnect.")
            }
        }
    }

    @SuppressLint("MissingPermission")
    private fun establishSocket(connectionTarget: ConnectionTarget): BluetoothSocket {
        adapter?.cancelDiscovery()
        closeActiveSocket()
        val device = adapter?.getRemoteDevice(connectionTarget.macAddress) ?: throw IOException("Bluetooth is unavailable")
        return device.createRfcommSocketToServiceRecord(SPP_UUID).apply { connect() }
    }

    private suspend fun readLoop(activeSocket: BluetoothSocket) {
        try {
            BufferedInputStream(activeSocket.inputStream).use { input ->
                val line = StringBuilder()
                while (true) {
                    when (val nextByte = input.read()) {
                        -1 -> throw IOException("Bluetooth stream closed")
                        '\n'.code -> {
                            if (line.isNotEmpty()) _incomingLines.emit(line.toString().trim())
                            line.clear()
                        }
                        '\r'.code -> Unit
                        else -> if (line.length < MAX_LINE_LENGTH) line.append(nextByte.toChar())
                    }
                }
            }
        } catch (error: IOException) {
            if (socket === activeSocket) handleIoFailure(error)
        } finally {
            if (socket === activeSocket) closeActiveSocket()
        }
    }

    private fun handleWriteFailure(error: IOException) { handleIoFailure(error) }

    private fun handleIoFailure(@Suppress("UNUSED_PARAMETER") error: IOException) {
        closeActiveSocket()
        if (target == null) {
            _connectionState.value = ConnectionState.Disconnected
            return
        }
        _connectionState.value = ConnectionState.Connecting
        scheduleReconnect()
    }

    private fun closeActiveSocket() {
        runCatching { socket?.inputStream?.close() }
        runCatching { socket?.outputStream?.close() }
        runCatching { socket?.close() }
        socket = null
    }

    fun disconnect() {
        target = null
        reconnectJob?.cancel()
        reconnectJob = null
        closeActiveSocket()
        _connectionState.value = ConnectionState.Disconnected
    }

    fun close() {
        disconnect()
        commandQueue.close()
        scope.cancel()
    }

    private data class ConnectionTarget(val name: String, val macAddress: String)

    private companion object {
        val SPP_UUID: UUID = UUID.fromString("00001101-0000-1000-8000-00805F9B34FB")
        val RETRY_DELAYS_MS = longArrayOf(1_000L, 2_000L, 4_000L, 8_000L, 16_000L)
        const val MAX_RETRY_ATTEMPTS = 5
        const val MAX_LINE_LENGTH = 512
    }
}
