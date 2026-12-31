// Host-only transport tests. Compile with g++ -std=c++11.
#include "../../AntennaTracker/AeroGuardRx.h"
#include <cassert>
#include <cstdio>
#include <vector>

using Frame = std::vector<uint8_t>;

static void checksum(Frame &f)
{
    unsigned crc = 65535;
    for (size_t i = 8; i < f.size()-6; i++) {
        crc ^= f[i];
        for (int j = 0; j < 8; j++) {
            crc = crc & 1 ? (crc >> 1) ^ 40961 : crc >> 1;
        }
    }
    f[f.size()-6] = crc;
    f[f.size()-5] = crc >> 8;
}

int main()
{
    AeroGuardBootHeading heading;
    assert(!heading.ready(0));
    for (uint32_t ms = 0; ms < 2000; ms += 20) {
        assert(!heading.update(ms, true, 35980, 0));
    }
    assert(!heading.update(2000, false, 35980, 0));
    assert(!heading.update(2020, true, 9000, 0));
    assert(!heading.update(2040, true, 35980, 0));
    for (uint32_t ms = 2060; ms < 4040; ms += 20) {
        assert(!heading.update(ms, true, 20, 3));
    }
    assert(heading.update(4040, true, 20, 3));
    assert(!heading.ready(3) && heading.ready(4));
    assert(!heading.update(9000, true, 18000, 5));
    assert(fabsf(heading.degrees_value() - 0.2f) < 0.001f);

    // Section 3.4, V1.0.2.
    const char sample[] =
        "7effdc0100000065000000060000000100000000000f424000000000000000c5"
        "00000193234de994fffcf2c000030d4000000000000100fff93e1a0002108f"
        "00003bdcfffffce20000018900000023000e72c012e908340003000800000193"
        "234de98c0000000000000000ad827effdc02";
    Frame good;
    for (size_t i = 0; i < sizeof(sample)-1; i += 2) {
        unsigned b;
        assert(sscanf(sample+i, "%2x", &b) == 1);
        good.push_back(b);
    }
    assert(good.size() == 113);
    AeroGuardRx rx;
    assert(rx.age_ms(1000) == UINT32_MAX && !rx.fresh(1000));
    auto send = [&](const Frame &f) {
        for (uint8_t b : f) {
            rx.feed(b, 1000);
        }
    };
    send({0, 255, 126});
    send(good);
    send(good);
    assert(rx.frames == 2 && rx.records == 1 && rx.errors == 0);
    Frame empty = good;
    empty.erase(empty.begin()+55, empty.begin()+107);
    empty[7] = 49;
    empty[53] = 0;
    checksum(empty);
    send(empty);
    assert(rx.frames == 3 && rx.records == 0);
    Frame multi = good;
    multi.insert(multi.begin()+55, 52, 0);
    multi[7] += 52;
    multi[53] = 2;
    checksum(multi);
    send(multi);
    assert(rx.frames == 4 && rx.records == 2);
    Frame bad = good;
    bad[55] ^= 1;
    send(bad);
    bad = good;
    bad.back() = 0;
    send(bad);
    bad = good;
    bad[53] = 255;
    checksum(bad);
    send(bad);
    bad = good;
    bad[4] = 255;
    send(bad);
    send(Frame(good.begin(), good.begin()+18));
    rx.expire(1201);
    assert(rx.errors == 5 && rx.frames == 4 && rx.records == 2);
    send(good);
    assert(rx.frames == 5 && rx.records == 1);
    assert(rx.age_ms(1000) == 0 && rx.fresh(1000));
    assert(!rx.fresh(2000));
    assert(rx.sequence == 1 && rx.frame_id == 197 && rx.boot_us == 1000000);
    assert(rx.uploaded_ms == 0x193234de994LL && rx.scan_start == -200000 && rx.scan_end == 200000);
    const auto &t = rx.tracks[0];
    assert(t.x == -442854 && t.y == 135311 && t.z == 15324);
    assert(t.vx == -798 && t.vy == 393 && t.vz == 35 && t.id == 946880);
    assert(t.snr == 4841 && t.echo == 2100 && t.points == 3 && t.type == 0 && t.life == 8);
    assert(t.updated_ms == rx.uploaded_ms - 8 && t.selected == 0);
    float yaw, pitch, distance;
    auto point = [&](uint32_t now, int8_t source, float heading = 0) {
        return rx.pointing(now, source, heading, 5, yaw, pitch, distance);
    };
    assert(!point(1000, 1));
    auto next = [&](Frame &f, uint8_t id) {
        f[31] = id;
        checksum(f);
        send(f);
    };
    good[106] = 1;
    next(good, 198);
    assert(!point(1000, 0) && !point(1000, 2));
    assert(point(1000, 1) && yaw < -72 && yaw > -74 && pitch > 1 && pitch < 2);
    assert(point(1991, 1) && !point(1992, 1));
    for (uint8_t b : good) {
        rx.feed(b, 1990);
    }
    assert(!point(1992, 1));
    next(empty, 199);
    assert(rx.track_count == 0 && !point(1000, 1));
    multi[49] = 1;
    multi[106] = 1;
    multi[57] = multi[65] = 0x03;
    multi[58] = multi[66] = 0xe8;
    for (unsigned i = 91; i < 99; i++) {
        multi[i] = good[i];
    }
    next(multi, 200);
    assert(!point(1000, 1) && !point(1000, 2, -1));
    assert(point(1000, 2, 30) && yaw == 120 && pitch == 45 && distance == 10);
    multi[158] = 1;
    next(multi, 201);
    assert(!point(1000, 2));
    multi[158] = 0;
    multi[58] = 0;
    multi[57] = 1;
    next(multi, 202);
    assert(!point(1000, 2));
    next(good, 203);
    assert(point(1000, 1));
    Frame overflow = good;
    overflow.insert(overflow.begin()+55, 32*52, 0);
    overflow[6] = (overflow.size()-12) >> 8;
    overflow[7] = overflow.size()-12;
    overflow[53] = 33;
    next(overflow, 204);
    assert(rx.errors == 6 && !point(1000, 1));
    puts("AeroGuard transport, observation and pointing tests passed");
}
