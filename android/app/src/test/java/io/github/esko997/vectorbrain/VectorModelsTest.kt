package io.github.esko997.vectorbrain

import io.github.esko997.vectorbrain.protocol.BatteryStatus
import io.github.esko997.vectorbrain.protocol.CapabilitiesResponse
import io.github.esko997.vectorbrain.protocol.CockpitWsEvent
import io.github.esko997.vectorbrain.protocol.MapSummary
import io.github.esko997.vectorbrain.protocol.StatusResponse
import io.github.esko997.vectorbrain.protocol.VectorJson
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class VectorModelsTest {
    @Test
    fun decodesRustStatusPayload() {
        val raw = """
            {
              "robot": {"connected": true, "esn": "deadbeef", "hw_version": 32, "os_version": "3.0.2.36d", "lcd_width": 160, "lcd_height": 80},
              "mode": "curious_roam",
              "pose": {"x_mm": 420.5, "y_mm": -110.0, "yaw_rad": 1.57},
              "telemetry": {
                "seq": 99, "timestamp_ms": 123456, "cliffs": [240, 255, 230, 210],
                "battery_volts": 4.05, "charger_volts": 0.0, "on_charger": false,
                "body_temp_c": 37, "prox": {"raw_range_mm": 310},
                "safety_trip": "none", "cam_luma": 62.5, "flashlight": "off",
                "cliff_mask": 0, "cliff_gray_mask": 2
              },
              "battery": {"volts": 3.89, "percent": 50, "state": "charging", "est_runtime_mins": 20, "on_charger": true, "return_volts": 3.65},
              "vision": {"charger_detected": true, "charger_cx_norm": 0.1, "charger_size_norm": 0.25, "charger_dist_mm": 420.0, "charger_source": "visual"},
              "flashlight_policy": "visor",
              "quiet_enabled": true,
              "quiet_now": false,
              "map_revision": 7,
              "schedule": {"enabled": true, "start_hour": 23, "end_hour": 6, "interval_mins": 90, "max_run_mins": 8, "min_launch_volts": 4.0, "silent_night_mode": true, "last_run_ms": 0, "consecutive_dock_failures": 2, "completed_runs": 5},
              "dock_stats": {"attempts": 6, "successes": 5, "last_stage": "docked", "last_result": "ok", "last_duration_ms": 14200, "active_run_scheduled": true},
              "logs": [{"ts_ms": 1700000000000, "kind": "mode", "message": "Switched mode"}]
            }
        """.trimIndent()
        val parsed = VectorJson.decodeFromString<StatusResponse>(raw)
        assertTrue(parsed.robot.connected)
        assertEquals("deadbeef", parsed.robot.esn)
        assertEquals("curious_roam", parsed.mode)
        assertEquals("visor", parsed.flashlightPolicy)
        assertEquals(7L, parsed.mapRevision)
        assertEquals(2, parsed.telemetry.cliffGrayMask)
        assertEquals(420f, parsed.vision.chargerDistMm, 1e-3f)
        assertEquals(50, parsed.battery?.percent)
        assertEquals("charging", parsed.battery?.state)
        assertEquals(20, parsed.battery?.estRuntimeMins)
        assertTrue(parsed.battery?.onCharger == true)
        assertNull(parsed.battery?.reading)
        assertNull(parsed.battery?.warning)
        assertTrue(parsed.schedule.enabled)
        assertTrue(parsed.schedule.isPaused)
        assertEquals(5, parsed.schedule.completedRuns)
        assertEquals(6, parsed.dockStats.attempts)
        assertEquals("docked", parsed.dockStats.lastStage)
        assertTrue(parsed.dockStats.activeRunScheduled)
        assertEquals(1, parsed.logs.size)
    }

    @Test
    fun decodesMapWithKeepoutLinesAndFrontier() {
        val raw = """
            {
              "width_cells": 2, "height_cells": 2, "cell_mm": 40.0,
              "pose": {"x_mm": 0.0, "y_mm": 0.0, "yaw_rad": 0.0},
              "charger_pose": {"x_mm": 0.0, "y_mm": 0.0, "yaw_rad": 0.0},
              "explored_area_m2": 1.2, "bounding_width_m": 2.0, "bounding_height_m": 1.5,
              "landmarks": [], "rooms": [], "objects": [], "hazards": [],
              "keepout_lines": [{"id": 1, "label": "Stairs", "x1_mm": 100.0, "y1_mm": 200.0, "x2_mm": 500.0, "y2_mm": 200.0, "margin_mm": 150.0, "auto_learned": false}],
              "keyframes": [], "charger_templates": 2,
              "active_frontier": [320.0, -160.0],
              "cells": [-10, 0, 20, -8]
            }
        """.trimIndent()
        val map = VectorJson.decodeFromString<MapSummary>(raw)
        assertEquals(1, map.keepoutLines.size)
        assertEquals("Stairs", map.keepoutLines[0].label)
        assertEquals(320f to -160f, map.activeFrontierPoint())
        assertEquals(4, map.cells.size)
    }

    @Test
    fun decodesCapabilitiesAndWsSyncEvents() {
        val caps = VectorJson.decodeFromString<CapabilitiesResponse>(
            """{"api_version":1,"modes":[{"id":"idle","label":"Idle"}],"emotions":[{"id":"happy","label":"Happy","chirp":"happy"}],"flashlight_policies":[{"id":"auto","label":"Auto"}],"features":{"keepout_lines":true}}""",
        )
        assertEquals(1, caps.modes.size)
        val wsEv = VectorJson.decodeFromString<CockpitWsEvent>("""{"type":"map_updated","revision":42}""")
        assertEquals("map_updated", wsEv.type)
        assertEquals(42L, wsEv.revision)

        val schedEv = VectorJson.decodeFromString<CockpitWsEvent>(
            """{"type":"schedule","schedule":{"enabled":true,"start_hour":22,"end_hour":7,"interval_mins":60,"max_run_mins":10},"dock_stats":{"attempts":3,"successes":3,"last_stage":"charging"}}""",
        )
        assertEquals("schedule", schedEv.type)
        assertEquals(60, schedEv.schedule?.intervalMins)
        assertEquals(3, schedEv.dockStats?.successes)
    }

    @Test
    fun decodesBatteryReadingAndWarningVariants() {
        val heldWarn = VectorJson.decodeFromString<BatteryStatus>(
            """{"volts":4.07,"percent":null,"state":"low","est_runtime_mins":null,"on_charger":false,"return_volts":3.65,"reading":"held","warning":"low"}""",
        )
        assertEquals(4.07f, heldWarn.volts, 1e-3f)
        assertNull(heldWarn.percent)
        assertNull(heldWarn.estRuntimeMins)
        assertEquals("held", heldWarn.reading)
        assertEquals("low", heldWarn.warning)

        val fullFloat = VectorJson.decodeFromString<BatteryStatus>(
            """{"volts":3.56,"percent":100,"state":"full","on_charger":true,"reading":"full_float","warning":null}""",
        )
        assertEquals("full_float", fullFloat.reading)
        assertNull(fullFloat.warning)

        val chargerHot = VectorJson.decodeFromString<BatteryStatus>(
            """{"volts":3.88,"on_charger":true,"reading":"external","warning":"charger_overheat"}""",
        )
        assertEquals("external", chargerHot.reading)
        assertEquals("charger_overheat", chargerHot.warning)
        assertNull(chargerHot.percent)
        assertNull(chargerHot.estRuntimeMins)
    }
}
