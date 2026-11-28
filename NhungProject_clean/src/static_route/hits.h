#pragma once
// Collisions and near misses ("va cham") during a run: printed live (#HIT) and kept in the
// flash map (#MAP_HIT, up to MaxMapHits per run) so tools/map_report.py can explain each one
// (nearest MAP box, cross-track error, sensors) and the history shows what to improve.
// Detectors (MapHit::kinds bits, letters in the text lines):
//   N  NEAR   a straight beam (J9/J10) below the stop distance (the OBSTACLE_STOP check)
//   B  BUMP   horizontal acceleration jump > BumpG (MPU6050 accelerometer, read in the same
//             I2C burst as the gyro)
//   P  PUSH   a driven wheel that was running drops below 30 % of its target for 0.3 s
//   S  SLIP   wheel slip (the WHEEL_SLIP check)
//   T  TWIST  gyro turn and wheel turn disagree (GYRO_ENCODER_DISAGREE): knocked sideways
//   K  STUCK  no progress along the route for 4.5 s (NO_TRACK_PROGRESS)
// Detections within HitMergeMs make one hit: pose, speed, ranges and the nearest MAP box from
// the first one; detector, sensor and wheel bits and the worst bump from all of them. A hit
// that only repeats the kinds of the previous one waits HitRepeatMs (a car pushing a box for
// seconds is one hit, not eight).
// Included inside namespace StaticRoute after rangeNow() (uses mapRec, pose, wheels, cross).

enum HitKind : uint8_t { HitNear = 1, HitBump = 2, HitPush = 4, HitSlip = 8, HitTwist = 16, HitStuck = 32 };
constexpr uint32_t HitMergeMs = 700, HitRepeatMs = 3000;
constexpr float BumpG = 0.5f;  // set from #MAP_ACCEL: the largest jump of a run without contact
float accelX = 0, accelY = 0;  // horizontal acceleration, g (target: readGyro; host test: set directly)

struct HitState {
    bool open = false;
    uint32_t at = 0, closedAt = 0;
    uint8_t lastKinds = 0, total = 0;
    MapHit h{};
    float baseX = 0, baseY = 0;  // slow baseline: board tilt / gravity leak, not a bump
    bool based = false;
    float vRecent = 0;           // decaying peak speed = the speed just before a hit
    float blocked[2]{};          // s a driven wheel has been nearly stopped
    uint32_t movingAt[2]{};      // last time it ran at >= 60 % of its target (0 = not yet)
    float bumpPeak = 0;          // largest jump of the run, g (-> #MAP_ACCEL)
} hit;

void hitsBegin() { hit = HitState{}; }

void closeHit(uint32_t now) {
    if (!hit.open) return;
    hit.open = false; hit.closedAt = now; hit.lastKinds = hit.h.kinds;
    if (mapRec.hitCount < MaxMapHits) mapRec.hits[mapRec.hitCount++] = hit.h;
    char line[128];
    formatHit(line, sizeof(line), "HIT", ++hit.total, hit.h);
    tx.push(line);
}

void noteHit(uint8_t kind, uint8_t which, uint32_t now) {
    if (hit.open && now-hit.at > HitMergeMs) closeHit(now);
    if (!hit.open) {
        if (!(kind & ~hit.lastKinds) && now-hit.closedAt < HitRepeatMs) return;  // same story again
        hit.open = true; hit.at = now;
        MapHit &h = hit.h;
        h = MapHit{};
        const uint32_t t = (now-runAt)/10;
        h.t10 = uint16_t(t > 65535 ? 65535 : t);
        h.x = clamp16(pose.x); h.y = clamp16(pose.y); h.yaw10 = clamp16(pose.h/Rad*10);
        h.speed4 = uint8_t(lroundf(bound(hit.vRecent*0.25f, 0, 255)));
        h.cross = clamp8(cross);
        h.where = mapWhere();
        for (unsigned i = 0; i < 4; ++i) h.r[i] = packRange(rangeNow(i, now));
        // Nearest MAP box to the car body by the estimate: fixed 1..13, random spots 14..17.
        const float c = cosf(pose.h), s = sinf(pose.h);
        float best = 1.0e9f;
        auto nearest = [&](const StaticMap::Obstacle &o) {
            const float g = footprintGap(pose.x, pose.y, c, s, o.x, o.y, 0.5f*o.width, 0.5f*o.length);
            if (g < best) { best = g; h.box = o.id; }
        };
        for (const auto &o : StaticMap::FIXED_OBSTACLES) nearest(o);
        for (const auto &o : StaticMap::POSSIBLE_OBSTACLES) nearest(o);
        h.gap = uint8_t(lroundf(fminf(100.0f, best)));
    }
    hit.h.kinds |= kind;
    hit.h.which |= which;
}

// Every control step while the route runs (after actuate): speed memory, bump and push.
void serviceHits(float dt, uint32_t now) {
    const float v = 0.5f*(speed(0)+speed(1));
    hit.vRecent = fmaxf(v, hit.vRecent - 100.0f*dt);  // forgets 100 mm/s per second: a push is
                                                       // confirmed 0.3 s after the wheel slowed
    if (!hit.based) { hit.baseX = accelX; hit.baseY = accelY; hit.based = true; }
    const float jx = accelX-hit.baseX, jy = accelY-hit.baseY, j = sqrtf(jx*jx + jy*jy);
    const float a = dt/(0.3f+dt);
    hit.baseX += a*jx; hit.baseY += a*jy;
    hit.bumpPeak = fmaxf(hit.bumpPeak, j);
    if (j > BumpG) noteHit(HitBump, 0, now);
    if (hit.open) hit.h.bump = uint8_t(fmaxf(hit.h.bump, fminf(255.0f, j*50)));
    for (unsigned i = 0; i < 2; ++i) {
        const float want = fabsf(wheels[i].targetCps), got = fabsf(wheels[i].cps);
        if (legPhase != LegPhase::TRACK || want < 120) { hit.blocked[i] = 0; continue; }
        if (got >= 0.6f*want) hit.movingAt[i] = now;
        const float before = hit.blocked[i];
        hit.blocked[i] = got < 0.3f*want ? before + dt : 0;
        if (before < 0.3f && hit.blocked[i] >= 0.3f && hit.movingAt[i] && now-hit.movingAt[i] < 1000)
            noteHit(HitPush, uint8_t(16u << i), now);
    }
    if (hit.open && now-hit.at > HitMergeMs) closeHit(now);
}
