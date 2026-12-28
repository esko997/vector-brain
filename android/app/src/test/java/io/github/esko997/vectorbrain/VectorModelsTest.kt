package io.github.esko997.vectorbrain

import io.github.esko997.vectorbrain.protocol.BatteryStatus
import io.github.esko997.vectorbrain.protocol.CapabilitiesResponse
import io.github.esko997.vectorbrain.protocol.CockpitWsEvent
import io.github.esko997.vectorbrain.protocol.JournalResponse
import io.github.esko997.vectorbrain.protocol.MapSummary
import io.github.esko997.vectorbrain.protocol.RoutePreviewResponse
import io.github.esko997.vectorbrain.protocol.RouteSaveResponse
import io.github.esko997.vectorbrain.protocol.ScheduleResponse
import io.github.esko997.vectorbrain.protocol.StatusResponse
import io.github.esko997.vectorbrain.protocol.SurveyResponse
import io.github.esko997.vectorbrain.protocol.VectorJson
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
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
        assertNull(parsed.schedule.shortSurvey)
        assertFalse(parsed.schedule.supportsShortSurvey)
        assertFalse(parsed.schedule.isShortSurveyEnabled)
        assertNull(parsed.schedule.shortRequireTag)
        assertFalse(parsed.schedule.supportsShortRequireTag)
        assertNull(parsed.chargeProgress)
        assertNull(parsed.mappingStorageIssue)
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
        assertNull(map.epoch)
        assertEquals(1, map.keepoutLines.size)
        assertEquals("Stairs", map.keepoutLines[0].label)
        assertEquals(320f to -160f, map.activeFrontierPoint())
        assertEquals(4, map.cells.size)

        val mapWithEpoch = VectorJson.decodeFromString<MapSummary>("""{"epoch":5,"width_cells":2,"height_cells":2,"cell_mm":40.0}""")
        assertEquals(5, mapWithEpoch.epoch)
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
            """{"type":"schedule","schedule":{"enabled":true,"start_hour":22,"end_hour":7,"interval_mins":60,"max_run_mins":10,"short_survey":true},"dock_stats":{"attempts":3,"successes":3,"last_stage":"charging"}}""",
        )
        assertEquals("schedule", schedEv.type)
        assertEquals(60, schedEv.schedule?.intervalMins)
        assertEquals(true, schedEv.schedule?.shortSurvey)
        assertTrue(schedEv.schedule?.supportsShortSurvey == true)
        assertTrue(schedEv.schedule?.isShortSurveyEnabled == true)
        assertEquals(3, schedEv.dockStats?.successes)

        val schedOffEv = VectorJson.decodeFromString<CockpitWsEvent>(
            """{"type":"schedule","schedule":{"enabled":false,"start_hour":23,"end_hour":6,"interval_mins":90,"max_run_mins":8,"short_survey":false}}""",
        )
        assertEquals(false, schedOffEv.schedule?.shortSurvey)
        assertTrue(schedOffEv.schedule?.supportsShortSurvey == true)
        assertFalse(schedOffEv.schedule?.isShortSurveyEnabled == true)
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

    @Test
    fun decodesJournalRoutesAndCapabilitiesCompatibility() {
        val legacyCaps = VectorJson.decodeFromString<CapabilitiesResponse>(
            """{"api_version":1,"features":{"keepout_lines":true}}""",
        )
        assertFalse(legacyCaps.features.mapRoutes)

        val newCaps = VectorJson.decodeFromString<CapabilitiesResponse>(
            """{"api_version":1,"features":{"keepout_lines":true,"map_routes":true}}""",
        )
        assertTrue(newCaps.features.mapRoutes)

        val journalJson = """
            {
              "version":1,"epoch":2,"window":"all","since_ms":100,"now_ms":500,"cell_mm":80,
              "cells":[{"x_mm":40,"y_mm":40,"travel_mm":100,"visits":4,"stuck":1}],
              "trail":[{"x_mm":100,"y_mm":50},{"x_mm":220,"y_mm":90,"break_before":true}],
              "events":[
                {"at_ms":123,"located":true,"x_mm":100,"y_mm":40,"kind":"stall","detail":"wheel slip"},
                {"at_ms":145,"located":false,"x_mm":null,"y_mm":null,"kind":"stuck","detail":"position lost"},
                {"at_ms":160,"x_mm":80,"y_mm":20,"kind":"dock","detail":"legacy event omits located"}
              ],
              "stats":{"travel_mm":1200,"unlocated_travel_mm":350.5,"unlocated_stuck":2,"stuck":3,"dock_attempts":4,"dock_successes":2,"dock_failures":1,"since_ms":123},
              "landmarks":[
                {"id":"hall","label":"Hallway","at_s":26,"x":0.4,"y":0.2,"kind":"place","x_mm":null,"y_mm":null,"note":"Narrow turn","links":["dock"]},
                {"id":"dock","label":"Dock","at_s":0,"x":0.1,"y":0.9,"kind":"dock","x_mm":0,"y_mm":0,"links":["hall"]},
                {"id":"drop","label":"Steps","at_s":35,"x":0.8,"y":0.4,"kind":"hazard","note":"Watch stair lip","links":["hall"]}
              ],
              "routes":[
                {"id":1,"revision":4,"name":"Window","points":[{"x_mm":300,"y_mm":100}],"return_home":true},
                {"id":2,"name":"LegacyNoRev","points":[{"x_mm":100,"y_mm":50}],"return_home":false}
              ],
              "active":{"id":1,"name":"Window","index":0,"total":2,"phase":"following","path":[{"x_mm":0,"y_mm":0},{"x_mm":300,"y_mm":100}]},
              "storage_error":"journal disk read-only",
              "live":{"connected":true,"anchored":true,"age_ms":120,"quiet":false,"mode":"idle","on_charger":true,"blocked":"quiet_hours","battery_volts":4.02}
            }
        """.trimIndent()
        val journal = VectorJson.decodeFromString<JournalResponse>(journalJson)
        assertEquals(2, journal.epoch)
        assertEquals(100L, journal.sinceMs)
        assertEquals(500L, journal.nowMs)
        assertEquals(80f, journal.cellMm, 1e-3f)
        assertEquals(1, journal.cells.size)
        assertEquals(4, journal.cells[0].visits)
        assertEquals(2, journal.trail.size)
        assertFalse(journal.trail[0].breakBefore)
        assertTrue(journal.trail[1].breakBefore)
        assertEquals(3, journal.events.size)
        assertEquals("stall", journal.events[0].kind)
        assertTrue(journal.events[0].located)
        assertTrue(journal.events[0].hasCoordinates)
        assertFalse(journal.events[1].located)
        assertNull(journal.events[1].xMm)
        assertNull(journal.events[1].yMm)
        assertFalse(journal.events[1].hasCoordinates)
        assertTrue(journal.events[2].located) // default when omitted
        assertTrue(journal.events[2].hasCoordinates)
        assertEquals(1200f, journal.stats.travelMm, 1e-3f)
        assertEquals(350.5f, journal.stats.unlocatedTravelMm, 1e-3f)
        assertEquals(2, journal.stats.unlocatedStuck)
        assertEquals(3, journal.stats.stuck)
        assertEquals(1, journal.stats.dockFailures)
        assertEquals(3, journal.landmarks.size)
        assertFalse(journal.landmarks[0].isMapped)
        assertEquals("Narrow turn", journal.landmarks[0].note)
        assertEquals(listOf("dock"), journal.landmarks[0].links)
        assertTrue(journal.landmarks[1].isMapped)
        assertTrue(journal.landmarks[1].isDock)
        assertTrue(journal.landmarks[2].isHazard)
        assertEquals("Watch stair lip", journal.landmarks[2].note)
        assertEquals("journal disk read-only", journal.storageError)
        assertTrue(journal.live?.connected == true)
        assertTrue(journal.live?.anchored == true)
        assertEquals(120L, journal.live?.ageMs)
        assertEquals("quiet_hours", journal.live?.blocked)
        assertEquals(2, journal.routes.size)
        assertEquals("Window", journal.routes[0].name)
        assertEquals(4, journal.routes[0].revision)
        assertEquals(1, journal.routes[1].revision) // default revision = 1
        assertEquals("following", journal.active?.phase)
        assertEquals(2, journal.active?.path?.size)

        // Legacy journal stats without unlocated_* or dock_failures decode with zero defaults
        val legacyJournal = VectorJson.decodeFromString<JournalResponse>(
            """{"version":1,"epoch":1,"stats":{"travel_mm":500,"stuck":1,"dock_attempts":1,"dock_successes":1}}""",
        )
        assertEquals(0f, legacyJournal.stats.unlocatedTravelMm, 1e-5f)
        assertEquals(0, legacyJournal.stats.unlocatedStuck)
        assertEquals(0, legacyJournal.stats.dockFailures)

        val saveResp = VectorJson.decodeFromString<RouteSaveResponse>(
            """{"ok":true,"route":{"id":3,"revision":2,"name":"Patrol","points":[{"x_mm":250,"y_mm":50}],"return_home":false}}""",
        )
        assertTrue(saveResp.ok)
        assertEquals(3, saveResp.route?.id)
        assertEquals(2, saveResp.route?.revision)
        assertFalse(saveResp.route?.returnHome ?: true)

        val prevResp = VectorJson.decodeFromString<RoutePreviewResponse>(
            """{"ok":true,"path":[{"x_mm":0,"y_mm":0},{"x_mm":300,"y_mm":100}],"length_mm":1234}""",
        )
        assertTrue(prevResp.ok)
        assertEquals(2, prevResp.path.size)
        assertEquals(1234f, prevResp.lengthMm, 1e-3f)
    }

    @Test
    fun decodesChargeProgressShortRequireTagAndSurveyWithOptionalTripStatus() {
        val statusWithCharge = VectorJson.decodeFromString<StatusResponse>(
            """
            {
              "robot": {"connected": true, "esn": "deadbeef"},
              "mode": "charging",
              "telemetry": {"on_charger": true, "battery_volts": 4.12},
              "battery": {"volts": 4.12, "reading": "charging", "warning": null, "on_charger": true},
              "charge_progress": {
                "phase": "high",
                "high_s": 140,
                "high_required_s": 285,
                "since_cutoff_s": null,
                "settle_required_s": 30,
                "remaining_s": null,
                "expires_before_interval": false
              },
              "schedule": {"enabled": true, "short_survey": true, "short_require_tag": true}
            }
            """.trimIndent(),
        )
        assertEquals("high", statusWithCharge.chargeProgress?.phase)
        assertEquals(140L, statusWithCharge.chargeProgress?.highS)
        assertEquals(285L, statusWithCharge.chargeProgress?.highRequiredS)
        assertTrue(statusWithCharge.schedule.isShortSurveyEnabled)
        assertTrue(statusWithCharge.schedule.isShortRequireTagEnabled)

        val surveyJson = """
            {
              "version": 1,
              "epoch": 3,
              "window": "7d",
              "since_ms": 1700000000000,
              "now_ms": 1700000500000,
              "storage_error": null,
              "survey": {
                "trips": [
                  {
                    "id": 1,
                    "views": [
                      {"at_ms": 1700000100000, "stamp_ms": 5000, "x_mm": 120.0, "y_mm": -10.0, "yaw_rad": 0.25, "range_mm": 310, "signal_rate_mcps": 18, "spad_count": 42, "ambient": 3, "sigma_mm": 2, "samples": 5, "spread_mm": 4}
                    ]
                  },
                  {
                    "id": 2,
                    "views": [],
                    "status": {
                      "departed_ms": 1700000200000,
                      "sampling_end": {"at_ms": 1700000220000, "reason": "docking_turn"},
                      "return_check": {
                        "at_ms": 1700000235000,
                        "reason": "settled_contact",
                        "residual": {"contact_ms": 1700000233000, "dx_mm": -84.0, "dy_mm": 73.0, "dyaw_rad": 0.05236}
                      }
                    }
                  }
                ]
              }
            }
        """.trimIndent()
        val survey = VectorJson.decodeFromString<SurveyResponse>(surveyJson)
        assertEquals(1, survey.version)
        assertEquals(3, survey.epoch)
        assertEquals("7d", survey.window)
        assertEquals(1700000000000L, survey.sinceMs)
        assertEquals(2, survey.survey.trips.size)
        assertNull(survey.survey.trips[0].status)
        assertEquals(310, survey.survey.trips[0].views[0].rangeMm)
        assertEquals("docking_turn", survey.survey.trips[1].status?.samplingEnd?.reason)
        assertEquals("settled_contact", survey.survey.trips[1].status?.returnCheck?.reason)
        assertEquals(-84f, survey.survey.trips[1].status?.returnCheck?.residual?.dxMm!!, 1e-3f)

        // Incomplete residual must deserialize missing fields as null (NOT 0f), while explicit 0,0,0 decodes 0f
        val partialAndZeroJson = """
            {
              "version": 1, "epoch": 3, "window": "all", "since_ms": 0, "now_ms": 1000,
              "survey": {
                "trips": [
                  {
                    "id": 3, "views": [],
                    "status": {
                      "departed_ms": 100,
                      "return_check": {
                        "at_ms": 200, "reason": "settled_contact",
                        "residual": {"contact_ms": 190, "dx_mm": 5.0}
                      }
                    }
                  },
                  {
                    "id": 4, "views": [],
                    "status": {
                      "departed_ms": 300,
                      "return_check": {
                        "at_ms": 400, "reason": "settled_contact",
                        "residual": {"contact_ms": 390, "dx_mm": 0.0, "dy_mm": 0.0, "dyaw_rad": 0.0}
                      }
                    }
                  }
                ]
              }
            }
        """.trimIndent()
        val parsedPartial = VectorJson.decodeFromString<SurveyResponse>(partialAndZeroJson)
        val incompleteRes = parsedPartial.survey.trips[0].status?.returnCheck?.residual
        assertEquals(5f, incompleteRes?.dxMm!!, 1e-3f)
        assertNull(incompleteRes.dyMm)
        assertNull(incompleteRes.dyawRad)

        val zeroRes = parsedPartial.survey.trips[1].status?.returnCheck?.residual
        assertEquals(0f, zeroRes?.dxMm!!, 1e-5f)
        assertEquals(0f, zeroRes.dyMm!!, 1e-5f)
        assertEquals(0f, zeroRes.dyawRad!!, 1e-5f)

        // Status and schedule payloads with mapping_storage_issue + ok:false (and legacy payloads without them)
        val statusWithIssue = VectorJson.decodeFromString<StatusResponse>(
            """{"robot":{"connected":true},"mapping_storage_issue":"Map save failed. Automatic departures are paused until a save succeeds."}""",
        )
        assertEquals(
            "Map save failed. Automatic departures are paused until a save succeeds.",
            statusWithIssue.mappingStorageIssue,
        )

        val failedSched = VectorJson.decodeFromString<ScheduleResponse>(
            """{"ok":false,"error":"Schedule save failed.","mapping_storage_issue":"Schedule save failed.","schedule":{"enabled":false,"start_hour":23,"end_hour":6,"interval_mins":90,"max_run_mins":8},"dock_stats":{"attempts":1,"successes":1}}""",
        )
        assertFalse(failedSched.ok)
        assertFalse(failedSched.schedule.enabled)
        assertEquals("Schedule save failed.", failedSched.error)
        assertEquals("Schedule save failed.", failedSched.mappingStorageIssue)

        // Legacy GET /api/schedule omitting ok/error/mapping_storage_issue still decodes cleanly
        val legacyGetSched = VectorJson.decodeFromString<ScheduleResponse>(
            """{"schedule":{"enabled":true,"start_hour":22,"end_hour":5,"interval_mins":60,"max_run_mins":8},"dock_stats":{"attempts":0,"successes":0}}""",
        )
        assertTrue(legacyGetSched.ok)
        assertNull(legacyGetSched.error)
        assertNull(legacyGetSched.mappingStorageIssue)

        // Capabilities features.call and status.call decoding (and legacy defaults)
        val capsWithCall = VectorJson.decodeFromString<CapabilitiesResponse>(
            """{"api_version":1,"features":{"call":true}}""",
        )
        assertTrue(capsWithCall.features.call)
        val capsLegacy = VectorJson.decodeFromString<CapabilitiesResponse>(
            """{"api_version":1,"features":{}}""",
        )
        assertFalse(capsLegacy.features.call)

        val statusWithCall = VectorJson.decodeFromString<StatusResponse>(
            """{"robot":{"connected":true},"call":{"state":"ringing","name":"SAM","seconds":4}}""",
        )
        assertEquals("ringing", statusWithCall.call?.state)
        assertEquals("SAM", statusWithCall.call?.name)
        assertEquals(4L, statusWithCall.call?.seconds)
    }
}
