package io.github.esko997.vectorbrain.data

import android.content.Context
import io.github.esko997.vectorbrain.BuildConfig

class ServerPrefs(context: Context) {
    private val prefs = context.getSharedPreferences("vector_cockpit_prefs", Context.MODE_PRIVATE)

    fun getServerUrl(): String {
        val saved = prefs.getString(KEY_SERVER_URL, null)?.trim().orEmpty()
        if (saved.isNotEmpty()) return DriveMath.normalizeServerUrl(saved)
        val builtIn = BuildConfig.DEFAULT_SERVER_URL.trim()
        return DriveMath.normalizeServerUrl(builtIn)
    }

    fun setServerUrl(rawUrl: String): String {
        val normalized = DriveMath.normalizeServerUrl(rawUrl)
        val editor = prefs.edit().putString(KEY_SERVER_URL, normalized)
        if (normalized.isNotEmpty()) {
            val recent = getRecentUrls().toMutableList()
            recent.remove(normalized)
            recent.add(0, normalized)
            editor.putString(KEY_RECENT_URLS, recent.take(5).joinToString("\n"))
        }
        editor.apply()
        return normalized
    }

    fun getRecentUrls(): List<String> {
        val raw = prefs.getString(KEY_RECENT_URLS, "").orEmpty()
        val list = raw.split('\n').map { it.trim() }.filter { it.isNotEmpty() }.toMutableList()
        val builtIn = DriveMath.normalizeServerUrl(BuildConfig.DEFAULT_SERVER_URL)
        if (builtIn.isNotEmpty() && !list.contains(builtIn)) {
            list.add(builtIn)
        }
        return list
    }

    fun getCallerName(): String {
        val saved = prefs.getString(KEY_CALLER_NAME, "").orEmpty()
        return CallProtocol.sanitizeCallerName(saved)
    }

    fun setCallerName(rawName: String): String {
        val clean = CallProtocol.sanitizeCallerName(rawName)
        prefs.edit().putString(KEY_CALLER_NAME, clean).apply()
        return clean
    }

    companion object {
        private const val KEY_SERVER_URL = "server_url"
        private const val KEY_RECENT_URLS = "recent_urls"
        private const val KEY_CALLER_NAME = "caller_name"
    }
}
