#include "Tracker.h"

#if AP_AEROGUARD_RX_ENABLED
#include <AP_SerialManager/AP_SerialManager.h>
#include "AeroGuardRx.h"

#if AP_GPS_ENABLED
bool AP_Arming_Tracker::gps_checks(bool report)
{
    // Radar pointing uses a local origin, not GPS position or a geographic home.
    if (tracker.g.ag_auto >= 1 && tracker.g.ag_auto <= 3) {
        return true;
    }
    return AP_Arming::gps_checks(report);
}
#endif

static AeroGuardRx rx;
static AeroGuardBootHeading boot_heading;

bool Tracker::aeroguard_pointing()
{
    const bool use_boot = g.ag_auto == 3;
    if (use_boot && !boot_heading.ready(rx.sequence)) {
        return false;
    }
    const float heading = use_boot ? boot_heading.degrees_value() : g.ag_heading.get();
    return AP::ahrs().healthy() && !nav_status.manual_control_yaw && !nav_status.manual_control_pitch &&
           rx.pointing(AP_HAL::millis(), use_boot ? 2 : g.ag_auto.get(), heading, g.distance_min,
                       nav_status.bearing, nav_status.pitch, nav_status.distance);
}

void Tracker::aeroguard_receive()
{
    static AP_HAL::UARTDriver * const port = AP::serialmanager().find_serial(
                AP_SerialManager::SerialProtocol_AeroGuardRx, 0);
    if (port == nullptr) {
        return;
    }
    static uint32_t logged_sequence;
    static uint32_t last_log_ms;
    static uint32_t last_status_ms;
    static uint32_t bytes;
    const uint32_t now = AP_HAL::millis();
    // Also sample in STOP so the reference does not depend on mode entry or first reception.
    const auto &attitude = AP::ahrs();
    const bool settled = attitude.initialised() && attitude.healthy() &&
                         attitude.get_gyro().length() < radians(1.0f);
    if (boot_heading.update(now, settled, attitude.yaw_sensor, rx.sequence)) {
        const float heading = boot_heading.degrees_value();
        logger.Write("AGHD", "TimeUS,Heading", "Qf", AP_HAL::micros64(), heading);
        if (g.ag_auto == 3) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "AeroGuard zero %.2f deg", (double)heading);
        }
    }
    rx.expire(now);
    uint8_t buffer[128];
    for (uint8_t chunk = 0; chunk < 20 && port->available() > 0; chunk++) {
        const ssize_t n = port->read(buffer, sizeof(buffer));
        if (n <= 0) {
            break;
        }
        bytes += n;
        for (ssize_t i = 0; i < n; i++) {
            rx.feed(buffer[i], now);
            if (logged_sequence == rx.sequence) {
                continue;
            }
            logged_sequence = rx.sequence;
            const uint64_t us = AP_HAL::micros64();
            logger.Write("AGFR", "TimeUS,BootUS,FID,UploadMS,Start,End,Ref,Mode,N", "QqqqiiBBI",
                         us, rx.boot_us, rx.frame_id, rx.uploaded_ms, rx.scan_start, rx.scan_end,
                         rx.reference, rx.scan_mode, rx.track_count);
            for (uint32_t j = 0; j < rx.track_count; j++) {
                const auto &t = rx.tracks[j];
                // Preserve wire integers for exact replay. Position is cm, velocity cm/s.
                logger.Write("AGTR", "TimeUS,ID,X,Y,Z,VX,VY,VZ,UpdateMS,Sel", "QIiiiiiiqi",
                             us, t.id, t.x, t.y, t.z, t.vx, t.vy, t.vz, t.updated_ms, t.selected);
                logger.Write("AGQL", "TimeUS,ID,SNR,Echo,Points,Type,Life,Az,El", "QIhhhbbhh",
                             us, t.id, t.snr, t.echo, t.points, t.type, t.life, t.azimuth, t.elevation);
                const float horizontal = hypotf(t.x, t.y) * 0.01f;
                const float slant = hypotf(horizontal, t.z * 0.01f);
                const float speed = sqrtf(sq(t.vx * 0.01f) + sq(t.vy * 0.01f) + sq(t.vz * 0.01f));
                // Both timestamps use the radar clock. -1 marks inconsistent timestamps.
                const float lag = t.updated_ms > 0 && rx.uploaded_ms >= t.updated_ms ?
                                  float(double(rx.uploaded_ms) - double(t.updated_ms)) * 0.001f : -1.0f;
                logger.Write("AGTG", "TimeUS,ID,Horiz,Slant,Speed,Lag", "s-mmns", "F-0000", "QIffff",
                             us, t.id, horizontal, slant, speed, lag);
            }
        }
        if (n < ssize_t(sizeof(buffer))) {
            break;
        }
    }
    if (now - last_status_ms >= 200) {
        last_status_ms = now;
        uint32_t selected_id = 0;
        uint32_t selected_count = 0;
        for (uint32_t i = 0; i < rx.track_count; i++) {
            if (rx.tracks[i].selected != 0) {
                selected_id = rx.tracks[i].id;
                selected_count++;
            }
        }
        const bool use_boot = g.ag_auto == 3;
        const bool zero_ready = !use_boot || boot_heading.ready(rx.sequence);
        const float heading = use_boot ? boot_heading.degrees_value() : g.ag_heading.get();
        float bearing = NAN, pitch = NAN, distance = NAN;
        const bool observation_ready = zero_ready &&
                                       rx.pointing(now, use_boot ? 2 : g.ag_auto.get(), heading, g.distance_min, bearing, pitch, distance);
        const bool healthy = attitude.healthy();
        const bool manual = nav_status.manual_control_yaw || nav_status.manual_control_pitch;
        const bool safe = hal.util->safety_switch_state() != AP_HAL::Util::SAFETY_DISARMED;
        // Independent bits explain why a received observation did not move the servos.
        const uint16_t flags = (rx.fresh(now) ? 1U : 0U) |
                               (selected_count == 1 ? 2U : 0U) |
                               (zero_ready ? 4U : 0U) |
                               (observation_ready ? 8U : 0U) |
                               (healthy ? 16U : 0U) |
                               (!manual ? 32U : 0U) |
                               (mode == &mode_auto ? 64U : 0U) |
                               (hal.util->get_soft_armed() ? 128U : 0U) |
                               (safe ? 256U : 0U);
        // These angles precede trim/limits and are not applied servo commands.
        logger.Write("AGST", "TimeUS,ID,Age,Flags,Bearing,Pitch,Dist,Heading,Auto,Mode",
                     "s-s-ddmh--", "F-C-0000--", "QIIHffffbB",
                     AP_HAL::micros64(), selected_count == 1 ? selected_id : 0,
                     rx.age_ms(now), flags, bearing, pitch, distance, zero_ready ? heading : NAN,
                     g.ag_auto.get(), uint8_t(mode->number()));
    }
    if (now - last_log_ms >= 1000) {
        last_log_ms = now;
        logger.Write("AGRX", "TimeUS,Bytes,Frames,Errors,LastN", "QIIII",
                     AP_HAL::micros64(), bytes, rx.frames, rx.errors, rx.records);
    }
}
#endif
