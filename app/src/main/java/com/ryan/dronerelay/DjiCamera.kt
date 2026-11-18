package com.ryan.dronerelay

import dji.common.camera.SettingsDefinitions
import dji.common.camera.SystemState
import dji.common.error.DJIError
import dji.common.util.CommonCallbacks
import dji.sdk.camera.Camera
import dji.sdk.products.Aircraft
import dji.sdk.sdkmanager.DJISDKManager

/**
 * VID-1a: the ONLY place the app touches the drone's camera recording APIs. HARD SAFETY RULE: nothing here
 * may reach flight control or the gimbal — just the camera component (dji.sdk.camera.Camera via
 * DJISDKManager -> product -> getCamera) and its MediaManager.
 *
 * Every call is wrapped twice: the SDK call itself (unsupported APIs on the Mavic Mini may THROW) and the
 * completion callback (DJIError -> honest "code + description"). A failure is always delivered as
 * (false, detail) to [CameraRecorder], which logs exactly one line and never retry-spams.
 *
 * Signatures verified with javap against dji-sdk-provided-4.18 (see the VID-1a commit notes):
 *   Camera.startRecordVideo(CommonCallbacks$CompletionCallback) / stopRecordVideo(same)
 *   Camera.setMode(SettingsDefinitions$CameraMode, ..) / setFlatMode(SettingsDefinitions$FlatCameraMode, ..)
 *   Camera.setSystemStateCallback(dji.common.camera.SystemState$Callback); SystemState.getCurrentVideoRecordingTimeInSeconds(): int
 *   Camera.getMediaManager(): dji.sdk.media.MediaManager
 *   MediaManager.refreshFileListOfStorageLocation(SettingsDefinitions$StorageLocation, ..), getSDCardFileListSnapshot(): List<MediaFile>
 * NOTE: the card text said MediaType.VIDEO — 4.18 actually uses SettingsDefinitions.StorageLocation.SDCARD,
 * and isMediaDownloadModeSupported() lives on Camera (not MediaManager); MediaDataFetcher does not exist in 4.18.
 */
class DjiCameraOps(private val link: () -> DjiLink?) : DroneCameraOps {

    /** The aircraft's camera component (null = simulator / nothing attached). Read-only lookup, sends nothing. */
    private fun cam(): Camera? = runCatching { (DJISDKManager.getInstance().product as? Aircraft)?.camera }.getOrNull()

    override fun available(): Boolean = link() != null && cam() != null

    override fun prepareForVideo(done: (Boolean, String) -> Unit) {
        val c = cam() ?: return done(false, "no camera component")
        runCatching {
            c.setMode(SettingsDefinitions.CameraMode.RECORD_VIDEO, cb("setMode RECORD_VIDEO") { modeOk, modeDetail ->
                if (!modeOk) return@cb done(false, modeDetail)
                runCatching {
                    c.setFlatMode(SettingsDefinitions.FlatCameraMode.VIDEO_NORMAL, cb("setFlatMode VIDEO_NORMAL") { flatOk, flatDetail ->
                        done(flatOk, if (flatOk) "RECORD_VIDEO + VIDEO_NORMAL ok" else flatDetail)
                    })
                }.onFailure { done(false, "setFlatMode threw ${it.javaClass.simpleName}: ${it.message}") }
            })
        }.onFailure { done(false, "setMode threw ${it.javaClass.simpleName}: ${it.message}") }
    }

    override fun startRecord(done: (Boolean, String) -> Unit) {
        val c = cam() ?: return done(false, "no camera component")
        runCatching { c.startRecordVideo(cb("startRecordVideo") { ok, d -> done(ok, if (ok) "startRecordVideo ok" else d) }) }
            .onFailure { done(false, "startRecordVideo threw ${it.javaClass.simpleName}: ${it.message}") }
    }

    override fun stopRecord(done: (Boolean, String) -> Unit) {
        val c = cam() ?: return done(false, "no camera component")
        runCatching { c.stopRecordVideo(cb("stopRecordVideo") { ok, d -> done(ok, if (ok) "stopRecordVideo ok" else d) }) }
            .onFailure { done(false, "stopRecordVideo threw ${it.javaClass.simpleName}: ${it.message}") }
    }

    override fun watchRecordingSeconds(onSeconds: (Int) -> Unit): (() -> Unit)? {
        val c = cam() ?: return null
        return try {
            c.setSystemStateCallback(SystemState.Callback { s -> runCatching { onSeconds(s?.currentVideoRecordingTimeInSeconds ?: -1) } })
            val stop: () -> Unit = { runCatching { c.setSystemStateCallback(null) } }
            stop
        } catch (t: Throwable) { null }
    }

    override fun newestVideoFile(done: (String?, String) -> Unit) {
        val c = cam() ?: return done(null, "no camera component")
        val mm = runCatching { c.mediaManager }.getOrNull() ?: return done(null, "no MediaManager on this camera")
        runCatching {
            mm.refreshFileListOfStorageLocation(SettingsDefinitions.StorageLocation.SDCARD, cb("refreshFileListOfStorageLocation SDCARD") { _, refreshDetail ->
                val list = runCatching { mm.getSDCardFileListSnapshot() }.getOrNull()
                if (list.isNullOrEmpty()) { done(null, if (refreshDetail == "ok") "SD listing empty (file may not be flushed yet)" else refreshDetail); return@cb }
                val newest = list.filter { !it.fileName.isNullOrBlank() }.maxByOrNull { it.timeCreated } ?: list.last()
                done(newest.fileName, "${list.size} file(s) on SD, index ${newest.index}, refresh: $refreshDetail")
            })
        }.onFailure { done(null, "refreshFileListOfStorageLocation threw ${it.javaClass.simpleName}: ${it.message}") }
    }

    /** DJIError -> honest "code + description" text (never null-deref, never empty). */
    private fun cb(what: String, done: (Boolean, String) -> Unit) = object : CommonCallbacks.CompletionCallback<DJIError> {
        override fun onResult(e: DJIError?) {
            val ok = e == null
            done(ok, if (ok) "ok" else "$what failed code=${e?.errorCode} '${e?.description}'")
        }
    }
}
