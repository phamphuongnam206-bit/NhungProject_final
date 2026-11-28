#pragma once
// Run map kept in flash: the last run survives power-off and is read back over UART
// (or HC-05) with "$MAP", for viewing and tuning on the web tool (tools/web/sa_ban.html).
// Included inside namespace StaticRoute after the obstacle map (uses pose, obstacles, tune).
//
// Recorded during RUN_ROUTE: the pose every MapRecord::interval ms (point k at k*interval)
// with the 4 corrected VL53 ranges, both wheels' applied PWM, measured and target CPS, the
// cross-track error, phase and leg (enough to see where the car is slow or wobbles, and
// why), the final obstacle estimates, up to MaxMapHits collisions / near misses (hits.h),
// the run's warnings (goal first), per-sensor beam residuals against the fixed boxes (see
// noteBeamFit) and the run summary. Written once after the car stops: a flash
// erase/program stalls the CPU (~60-120 ms), so never while the motors run.
// tools/read_map_stlink.py decodes this record directly (keep its layout in step).
//
// Flash layout (STM32F103C8, 1 KB pages): pages 62..63 = 0x0800F800..0x0800FFFF hold the
// record. Page 63 is also the STM32duino EEPROM page of the old competition firmware
// (xe_full); the route firmware does not use EEPROM. platformio.ini caps the program at
// 62 KB (board_upload.maximum_size = 63488) so an upload never erases the map. A full
// chip erase does; a corrupted record is rejected by its check value (#MAP_EMPTY), and so
// is a record of another MapVersion. Long runs keep every other point when the buffer fills
// (200 ms -> 400 ms ...): 86 points = 17 s at 200 ms, 34 s at 400 ms.

constexpr uint32_t MapMagic = 0x50414D4EUL;  // "NMAP"
constexpr uint16_t MapVersion = 2;  // 2: wheel data per point, hits, warnings (1: pose + ranges)
constexpr unsigned MapFlashBytes = 2*1024;
constexpr unsigned MaxMapPoints = 86;
constexpr unsigned MaxMapHits = 8;
constexpr unsigned MapParamSlots = 22;
constexpr uint16_t MapNoRange = 255;  // range byte: mm/4, 255 = no target

struct MapPoint {
    int16_t x, y, yaw10;  // mm, 0.1 deg
    uint8_t r[4];         // corrected VL53 range mm/4, 255 = none
    int8_t pwm[2];        // applied PWM / 2 (left, right)
    int8_t cps[2];        // measured wheel counts/s / 8
    int8_t tgt[2];        // target counts/s / 8
    int8_t cross;         // cross-track error, mm (clamped to +-127)
    uint8_t where;        // bits 0-1 phase (0 ALIGN, 1 TRACK, 2 SETTLE), bit 2 detour, bits 4-6 next node
};
struct MapHit {           // a collision or near miss (hits.h)
    uint16_t t10;         // 10 ms since START
    int16_t x, y, yaw10;
    uint8_t kinds;        // HitKind bits
    uint8_t bump;         // worst horizontal acceleration jump, 0.02 g
    uint8_t speed4;       // mm/s / 4, just before
    uint8_t where;        // as MapPoint::where
    int8_t cross;
    uint8_t box, gap;     // nearest MAP box id (0 none), body gap to it by the estimate (mm, 100 = far)
    uint8_t which;        // bits 0-3 straight beams (sensor index) below the stop distance, bit 4/5 left/right wheel blocked
    uint8_t r[4];
};
struct MapObstacle { int16_t x, y; uint8_t id, kind, hits, pad; };
struct MapBeam { uint16_t n; int16_t mean10; uint16_t rms10, pad; };  // residual mm x10
struct alignas(4) MapRecord {
    uint32_t magic;
    uint16_t version, bytes;
    uint16_t runNumber, points;
    uint16_t interval, obstacleCount;
    uint16_t paramCount, hitCount;
    uint32_t totalMs;
    float travelled, finalX, finalY, finalYaw, goalError, maxCross;
    char reason[24];
    uint16_t warned, bumpPeak;  // Warn bits of the run; largest acceleration jump, 0.01 g
    float params[MapParamSlots];
    MapBeam beams[4];
    MapObstacle obstacles[MaxObstacles];
    MapHit hits[MaxMapHits];
    MapPoint pts[MaxMapPoints];
    uint32_t check;  // FNV-1a of every byte before it
};
static_assert(sizeof(MapPoint) == 18 && sizeof(MapHit) == 20, "tools/read_map_stlink.py layout");
static_assert(sizeof(MapRecord) <= MapFlashBytes, "Run map does not fit the 2 flash pages");
static_assert(TuneCount <= MapParamSlots, "Raise MapParamSlots");
static_assert(MaxObstacles <= 16, "MapObstacle array sized for 16");
static_assert(WarnCount <= 16, "MapRecord::warned is 16 bits");

uint32_t mapCheck(const MapRecord &r) {
    const uint8_t *p = reinterpret_cast<const uint8_t*>(&r);
    uint32_t h = 2166136261UL;
    for (unsigned i = 0; i < offsetof(MapRecord, check); ++i) { h ^= p[i]; h *= 16777619UL; }
    return h;
}

#ifdef STATIC_ROUTE_HOST_TEST
alignas(4) uint8_t hostFlash[MapFlashBytes];
bool hostFlashInit = false;
const MapRecord *storedMap() {
    if (!hostFlashInit) { memset(hostFlash, 0xFF, sizeof(hostFlash)); hostFlashInit = true; }
    return reinterpret_cast<const MapRecord*>(hostFlash);
}
bool flashWriteMap(const MapRecord &r) {
    storedMap();
    memcpy(hostFlash, &r, sizeof(r));
    return true;
}
#else
constexpr uint32_t MapFlashAddr = 0x0800F800UL;
const MapRecord *storedMap() { return reinterpret_cast<const MapRecord*>(MapFlashAddr); }
bool flashWriteMap(const MapRecord &r) {
    HAL_FLASH_Unlock();
    FLASH_EraseInitTypeDef erase{};
    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.Banks = FLASH_BANK_1;
    erase.PageAddress = MapFlashAddr;
    erase.NbPages = MapFlashBytes/1024;
    uint32_t badPage = 0;
    bool ok = HAL_FLASHEx_Erase(&erase, &badPage) == HAL_OK;
    const uint16_t *half = reinterpret_cast<const uint16_t*>(&r);
    for (unsigned i = 0; ok && i < sizeof(r)/2; ++i)
        ok = HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, MapFlashAddr + 2*i, half[i]) == HAL_OK;
    HAL_FLASH_Lock();
    return ok && memcmp(storedMap(), &r, sizeof(r)) == 0;
}
#endif
bool storedMapValid() {
    const MapRecord &m = *storedMap();
    return m.magic == MapMagic && m.version == MapVersion && m.bytes == sizeof(MapRecord) &&
           m.points <= MaxMapPoints && m.obstacleCount <= MaxObstacles && m.hitCount <= MaxMapHits &&
           m.check == mapCheck(m);
}

MapRecord mapRec;  // built in RAM during the run
struct BeamAcc { uint16_t n; float sum, sq; } beamAcc[4];
uint32_t mapNextAt = 0, mapStartAt = 0;
bool mapSavePending = false;
uint32_t mapEndedAt = 0;

// Beam residual against a fixed box: reading (already offset-corrected) minus the range the
// estimated pose predicts. A constant mean on one sensor = its offset (add it to RANGE_OFS_i).
// The wider 60 mm gate (the position fix uses 30 mm) still catches a 20-30 mm offset.
void noteBeamFit(unsigned i, float residual) {
    if (i >= 4 || fabsf(residual) > 60) return;
    BeamAcc &a = beamAcc[i];
    if (a.n == 0xFFFF) return;
    ++a.n; a.sum += residual; a.sq += residual*residual;
}
float beamMean(unsigned i) { return beamAcc[i].n ? beamAcc[i].sum/beamAcc[i].n : 0; }
float beamRms(unsigned i) { return beamAcc[i].n ? sqrtf(beamAcc[i].sq/beamAcc[i].n) : 0; }

uint8_t packRange(float mm) {
    if (!(mm >= 0)) return MapNoRange;
    const long q = lroundf(mm*0.25f);
    return q >= 254 ? 254 : uint8_t(q);
}
int16_t clamp16(float v) { return int16_t(lroundf(bound(v, -32000, 32000))); }
int8_t clamp8(float v) { return int8_t(lroundf(bound(v, -127, 127))); }
// Phase, detour and leg in one byte (MapPoint::where, MapHit::where).
uint8_t mapWhere() {
    const unsigned phase = legPhase == LegPhase::ALIGN ? 0 : legPhase == LegPhase::TRACK ? 1 :
                           legPhase == LegPhase::SETTLE ? 2 : 3;  // 3 = BACKUP
    return uint8_t(phase | (avoiding(station) ? 4u : 0u) | ((target & 7u) << 4));
}
const char *wherePhase(uint8_t w) {
    return (w & 4) ? "AVOID" : (w & 3) == 0 ? "ALIGN" : (w & 3) == 2 ? "SETTLE" : (w & 3) == 3 ? "BACKUP" : "TRACK";
}
void mapBegin(uint32_t now) {
    memset(&mapRec, 0, sizeof(mapRec));
    mapRec.interval = 200;
    for (auto &a : beamAcc) a = BeamAcc{};
    mapNextAt = mapStartAt = now;
    mapSavePending = false;  // a newer run replaces an unsaved older one
}
// ranges[i]: corrected mm, or < 0 for no target. Point k is taken at START + k*interval.
void mapSample(uint32_t now, const float ranges[4]) {
    if (int32_t(now - mapNextAt) < 0) return;
    if (mapRec.points == MaxMapPoints) {  // full: keep every other point, halve the rate
        for (unsigned k = 0; k < MaxMapPoints/2; ++k) mapRec.pts[k] = mapRec.pts[2*k];
        mapRec.points = MaxMapPoints/2;
        mapRec.interval = uint16_t(mapRec.interval*2);
    }
    MapPoint &p = mapRec.pts[mapRec.points++];
    p.x = clamp16(pose.x); p.y = clamp16(pose.y); p.yaw10 = clamp16(pose.h/Rad*10);
    for (unsigned i = 0; i < 4; ++i) p.r[i] = packRange(ranges[i]);
    for (unsigned i = 0; i < 2; ++i) {
        p.pwm[i] = clamp8(wheels[i].applied*0.5f);
        p.cps[i] = clamp8(wheels[i].cps*0.125f);
        p.tgt[i] = clamp8(wheels[i].targetCps*0.125f);
    }
    p.cross = clamp8(cross);
    p.where = mapWhere();
    mapNextAt = mapStartAt + uint32_t(mapRec.points)*mapRec.interval;
}
// One hit as a text line: "#<tag>,n,t,kinds,x,y,yaw,speed,cross,phase,node,box,gap,sensors,
// wheels,bump_cg,r0,r1,r2,r3" (live #HIT and the dump's #MAP_HIT; tools/map_report.py).
void formatHit(char *line, size_t size, const char *tag, unsigned n, const MapHit &h) {
    static const char Letters[] = "NBPSTK";
    char kinds[8], sensors[16] = "", wheelsTxt[4] = "";
    unsigned k = 0;
    for (unsigned b = 0; b < 6; ++b) if (h.kinds & (1u << b)) kinds[k++] = Letters[b];
    kinds[k] = 0;
    for (unsigned i = 0; i < 4; ++i)
        if (h.which & (1u << i)) snprintf(sensors+strlen(sensors), sizeof(sensors)-strlen(sensors), "J%u", i+8);
    if (h.which & 16) strcat(wheelsTxt, "L");
    if (h.which & 32) strcat(wheelsTxt, "R");
    int r[4];
    for (unsigned i = 0; i < 4; ++i) r[i] = h.r[i] == MapNoRange ? -1 : 4*h.r[i];
    snprintf(line, size, "#%s,%u,%lu,%s,%d,%d,%s,%u,%d,%s,%u,%u,%u,%s,%s,%u,%d,%d,%d,%d\r\n", tag, n,
             (unsigned long)h.t10*10UL, kinds, int(h.x), int(h.y), Decimal(h.yaw10*0.1f).text,
             unsigned(h.speed4)*4, int(h.cross), wherePhase(h.where), unsigned(h.where >> 4),
             unsigned(h.box), unsigned(h.gap), *sensors ? sensors : "-", *wheelsTxt ? wheelsTxt : "-",
             unsigned(h.bump)*2, r[0], r[1], r[2], r[3]);
}
void mapFinish(uint32_t now, uint32_t runAtMs, const char *why, float goalErr, uint32_t warnBits, float bumpPeakG) {
    mapRec.magic = MapMagic; mapRec.version = MapVersion; mapRec.bytes = sizeof(MapRecord);
    mapRec.runNumber = uint16_t(runNumber);
    mapRec.totalMs = now - runAtMs;
    mapRec.travelled = travelled; mapRec.finalX = pose.x; mapRec.finalY = pose.y;
    mapRec.finalYaw = pose.h/Rad; mapRec.goalError = goalErr; mapRec.maxCross = maxCross;
    strncpy(mapRec.reason, why, sizeof(mapRec.reason)-1);
    mapRec.warned = uint16_t(warnBits);
    mapRec.bumpPeak = uint16_t(lroundf(fminf(60000.0f, bumpPeakG*100)));
    mapRec.paramCount = uint16_t(TuneCount);
    for (unsigned k = 0; k < TuneCount; ++k) mapRec.params[k] = tune.*(TuneTable[k].field);
    for (unsigned i = 0; i < 4; ++i)
        mapRec.beams[i] = {beamAcc[i].n, clamp16(beamMean(i)*10), uint16_t(lroundf(fminf(6000, beamRms(i)*10))), 0};
    unsigned n = 0;
    for (unsigned k = 0; k < obstacles.count && n < MaxObstacles; ++k) {
        const Obstacle &o = obstacles.items[k];
        if (!o.confirmed || o.kind == 'X' || o.kind == 'F') continue;
        mapRec.obstacles[n++] = {clamp16(o.x), clamp16(o.y), o.id, uint8_t(o.kind), o.hits, 0};
    }
    mapRec.obstacleCount = uint16_t(n);
    mapRec.check = mapCheck(mapRec);
    mapSavePending = true; mapEndedAt = now;
}
void logBeamFit() {
    char line[64];
    for (unsigned i = 0; i < 4; ++i) {
        snprintf(line, sizeof(line), "#BEAM_FIT,%u,%u,%s,%s\r\n", i, unsigned(beamAcc[i].n),
                 Decimal(beamMean(i)).text, Decimal(beamRms(i)).text);
        tx.push(line);
    }
}
// Called from the main loop when the car is not running. Returns true if it wrote flash
// (the caller must then forgive the stall: the IMU/control timers saw no samples).
bool serviceMapSave(uint32_t now, bool stopped) {
    if (!mapSavePending || !stopped || now - mapEndedAt < 600) return false;
    mapSavePending = false;
    const bool ok = flashWriteMap(mapRec);
    char line[48];
    snprintf(line, sizeof(line), "#MAP_SAVED,%u,%s\r\n", unsigned(mapRec.points), ok ? "OK" : "FAIL");
    tx.push(line);
    return true;
}

// "$MAP": stream the stored record as text lines, a few per loop so the TX queue never
// overflows (~4 KB in all, ~0.4 s at 115200 baud).
struct MapDump { bool active = false; unsigned step = 0; } mapDump;
void startMapDump() {
    if (!storedMapValid()) { tx.push("#MAP_EMPTY\r\n"); return; }
    mapDump = MapDump{}; mapDump.active = true;
}
void serviceMapDump() {
    if (!mapDump.active) return;
    const MapRecord &m = *storedMap();
    const unsigned params = m.paramCount < TuneCount ? m.paramCount : TuneCount;
    char line[128];
    while (mapDump.active && TxQueue::Capacity - tx.count > 400) {
        const unsigned s = mapDump.step++;
        unsigned k = s;
        if (k == 0) {
            snprintf(line, sizeof(line), "#MAP_BEGIN,%u,%u,%u,%u\r\n", unsigned(m.runNumber), unsigned(m.points),
                     unsigned(m.interval), unsigned(m.obstacleCount));
        } else if ((k -= 1) < params) {
            snprintf(line, sizeof(line), "#MAP_PARAM,%s,%s\r\n", TuneTable[k].name, Number(m.params[k]).text);
        } else if ((k -= params) < m.points) {
            // #MAP_PT,t,x,y,yaw,r0..r3,pwmL,pwmR,cpsL,cpsR,tgtL,tgtR,cross,phase,node
            const MapPoint &p = m.pts[k];
            int r[4];
            for (unsigned i = 0; i < 4; ++i) r[i] = p.r[i] == MapNoRange ? -1 : 4*p.r[i];
            snprintf(line, sizeof(line), "#MAP_PT,%lu,%d,%d,%s,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%s,%u\r\n",
                     (unsigned long)k*m.interval, int(p.x), int(p.y), Decimal(p.yaw10*0.1f).text,
                     r[0], r[1], r[2], r[3], 2*p.pwm[0], 2*p.pwm[1], 8*p.cps[0], 8*p.cps[1],
                     8*p.tgt[0], 8*p.tgt[1], int(p.cross), wherePhase(p.where), unsigned(p.where >> 4));
        } else if ((k -= m.points) < m.obstacleCount) {
            const MapObstacle &o = m.obstacles[k];
            snprintf(line, sizeof(line), "#MAP_OBS,%u,%s,%d,%d,%u\r\n", unsigned(o.id),
                     o.kind == 'R' ? "RANDOM" : "UNKNOWN", int(o.x), int(o.y), unsigned(o.hits));
        } else if ((k -= m.obstacleCount) < m.hitCount) {
            formatHit(line, sizeof(line), "MAP_HIT", k+1, m.hits[k]);
        } else if ((k -= m.hitCount) < 4) {
            const MapBeam &b = m.beams[k];
            snprintf(line, sizeof(line), "#BEAM_FIT,%u,%u,%s,%s\r\n", k, unsigned(b.n),
                     Decimal(b.mean10*0.1f).text, Decimal(b.rms10*0.1f).text);
        } else if ((k -= 4) < WarnCount) {
            if (!(m.warned & (1u << k))) continue;  // only the checks that fired
            snprintf(line, sizeof(line), "#MAP_WARN,%s\r\n", WarnNames[k]);
        } else if ((k -= WarnCount) == 0) {
            snprintf(line, sizeof(line), "#MAP_ACCEL,%u\r\n", unsigned(m.bumpPeak));
        } else if (k == 1) {
            char why[sizeof(m.reason)];
            memcpy(why, m.reason, sizeof(why)); why[sizeof(why)-1] = 0;
            snprintf(line, sizeof(line), "#MAP_RESULT,%s,%lu,%s,%s,%s,%s\r\n", why, (unsigned long)m.totalMs,
                     Decimal(m.travelled).text, Decimal(m.goalError).text, Decimal(m.maxCross).text,
                     Decimal(m.finalYaw).text);
        } else {
            snprintf(line, sizeof(line), "#MAP_END,%u\r\n", unsigned(m.runNumber));
            mapDump.active = false;
        }
        tx.push(line);
    }
}
