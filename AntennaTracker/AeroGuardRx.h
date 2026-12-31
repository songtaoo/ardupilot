#pragma once

#include <stdint.h>

#include <math.h>

// Capture the fixed radar +Y direction once, before the camera starts tracking.
class AeroGuardBootHeading
{
public:
    bool update(uint32_t now, bool stationary, int32_t yaw_cd, uint32_t sequence)
    {
        if (locked) {
            return false;
        }
        if (!stationary || yaw_cd < 0 || yaw_cd >= 36000) {
            sampling = false;
            return false;
        }
        const int32_t delta = yaw_cd - anchor_cd;
        // Within one degree of the first sample, including across north.
        if (!sampling || now - last_ms > 100 ||
            ((delta > 100 || delta < -100) && delta > -35900 && delta < 35900)) {
            sampling = true;
            start_ms = now;
            anchor_cd = yaw_cd;
        }
        last_ms = now;
        if (now - start_ms < 2000) {
            return false;
        }
        locked = true;
        heading_cd = yaw_cd;
        lock_sequence = sequence;
        return true;
    }

    bool ready(uint32_t sequence) const
    {
        return locked && sequence != lock_sequence;
    }

    float degrees_value() const
    {
        return heading_cd * 0.01f;
    }

private:
    uint32_t start_ms = 0;
    uint32_t last_ms = 0;
    uint32_t lock_sequence = 0;
    int32_t anchor_cd = 0;
    int32_t heading_cd = 0;
    bool sampling = false;
    bool locked = false;
};

// AeroGuard 1.0.2, section 2.3.7. Keep the last verified snapshot during reception.
class AeroGuardRx
{
public:
    static constexpr uint32_t MAX_TRACKS = 32;
    static constexpr uint32_t TIMEOUT_MS = 1000;

    struct Track {
        int32_t x, y, z; // cm
        int32_t vx, vy, vz; // cm/s
        uint32_t id;
        int16_t snr, echo, points;
        int8_t type, life;
        int64_t updated_ms;
        int16_t azimuth, elevation; // beam, tenths of a degree
        int32_t selected;
    } tracks[MAX_TRACKS] {};

    int64_t boot_us = 0;
    int64_t frame_id = 0;
    int64_t uploaded_ms = 0;
    int32_t scan_start = 0;
    int32_t scan_end = 0;
    uint8_t reference = 0;
    uint8_t scan_mode = 0;
    uint32_t frames = 0;
    uint32_t sequence = 0;
    uint32_t track_count = 0;
    uint32_t errors = 0;
    uint32_t records = 0; // Last transport count, including retransmissions

    // Receiver time is monotonic milliseconds. UINT32_MAX means no accepted snapshot.
    uint32_t age_ms(uint32_t now) const
    {
        return sequence == 0 ? UINT32_MAX : now - received_ms;
    }
    bool fresh(uint32_t now) const
    {
        return valid && age_ms(now) < TIMEOUT_MS;
    }

    bool pointing(uint32_t now, int8_t source, float heading, float min_distance,
                  float &bearing, float &pitch, float &distance) const
    {
        if (!valid || now - received_ms >= TIMEOUT_MS ||
            !((source == 1 && reference == 0) || (source == 2 && reference == 1)) ||
            (source == 2 && !(heading >= 0 && heading < 360))) {
            return false;
        }
        const Track *target = nullptr;
        for (uint32_t i = 0; i < track_count; i++) {
            if (tracks[i].selected == 0) {
                continue;
            }
            if (target != nullptr || tracks[i].selected != 1) {
                return false;
            }
            target = &tracks[i];
        }
        if (!target || target->updated_ms <= 0 || uploaded_ms < target->updated_ms ||
            uploaded_ms - target->updated_ms >= TIMEOUT_MS - (now - received_ms) ||
            (target->x == 0 && target->y == 0)) {
            return false;
        }
        const float horizontal = hypotf(target->x, target->y);
        if (horizontal < min_distance * 100.0f) {
            return false;
        }
        constexpr float to_deg = 57.2957795f;
        bearing = atan2f(target->x, target->y) * to_deg + (source == 2 ? heading : 0);
        pitch = atan2f(target->z, horizontal) * to_deg;
        distance = horizontal * 0.01f;
        return true;
    }

    void expire(uint32_t now)
    {
        if (now - received_ms >= TIMEOUT_MS) {
            valid = false;
        }
        if (pos != 0 && now - last_ms > 200) {
            reject();
        }
    }

    void feed(uint8_t byte, uint32_t now)
    {
        last_ms = now;
        word = (word << 8) | byte;
        if (pos == 0) {
            if (word == 0x7effdc01U) {
                pos = 4;
                crc = 0xffff;
                command = 0;
                count = 0;
            }
            return;
        }
        pos++;
        if (pos <= 8) {
            if (pos == 8) {
                // Bound wire length independently of available memory.
                if (word < 10 || word > 65535) {
                    reject();
                    return;
                }
                length = word;
            }
            return;
        }
        if (pos <= length + 6) {
            if (pos >= 17 && pos - 17 < sizeof(payload)) {
                payload[pos - 17] = byte;
            }
            crc ^= byte;
            for (uint8_t bit = 0; bit < 8; bit++) {
                crc = (crc >> 1) ^ ((crc & 1) ? 0xa001 : 0);
            }
            if (pos == 12) {
                command = word;
            } else if (pos == 54) {
                count = word;
            }
        } else if (pos == length + 8) {
            // CRC16-MODBUS is little endian, unlike the frame length.
            if (crc != uint16_t(((word & 0xff) << 8) | ((word >> 8) & 0xff))) {
                reject();
            }
        } else if (pos == length + 12) {
            if (word != 0x7effdc02U) {
                reject();
                return;
            }
            pos = 0;
            if (command == 6) {
                if (length < 49 || (length - 49) % 52 != 0 || count != (length - 49) / 52) {
                    reject();
                    return;
                }
                if (count > MAX_TRACKS) {
                    valid = false;
                    reject();
                    return;
                }
                const int64_t boot = read64(payload);
                const int64_t id = read64(payload + 8);
                const int64_t stamp = read64(payload + 16);
                records = count;
                frames++;
                if (sequence != 0 && boot == boot_us && (id <= frame_id || stamp < uploaded_ms)) {
                    return;
                }
                boot_us = boot;
                frame_id = id;
                uploaded_ms = stamp;
                scan_start = read32(payload + 24);
                scan_end = read32(payload + 28);
                reference = payload[33];
                scan_mode = payload[38];
                for (uint32_t i = 0; i < count; i++) {
                    const uint8_t *p = payload + 39 + i * 52;
                    tracks[i] = {
                        read32(p), read32(p+4), read32(p+8),
                        read32(p+12), read32(p+16), read32(p+20),
                        uint32_t(read32(p+24)), read16(p+28), read16(p+30), read16(p+32),
                        int8_t(p[34]), int8_t(p[35]), read64(p+36),
                        read16(p+44), read16(p+46), read32(p+48)
                    };
                }
                received_ms = now;
                valid = scan_mode <= 4 && id >= 0;
                track_count = count;
                sequence++;
            }
        }
    }

private:
    static int16_t read16(const uint8_t *p)
    {
        return int16_t((uint16_t(p[0]) << 8) | p[1]);
    }

    static int32_t read32(const uint8_t *p)
    {
        return int32_t((uint32_t(uint16_t(read16(p))) << 16) | uint16_t(read16(p+2)));
    }

    static int64_t read64(const uint8_t *p)
    {
        return int64_t((uint64_t(uint32_t(read32(p))) << 32) | uint32_t(read32(p+4)));
    }

    uint8_t payload[39 + 52 * MAX_TRACKS] {};
    uint32_t received_ms = 0;
    bool valid = false;

    void reject()
    {
        errors++;
        pos = 0;
        word = 0;
    }

    uint32_t word = 0;
    uint32_t pos = 0;
    uint32_t length = 0;
    uint32_t command = 0;
    uint32_t count = 0;
    uint32_t last_ms = 0;
    uint16_t crc = 0;
};
