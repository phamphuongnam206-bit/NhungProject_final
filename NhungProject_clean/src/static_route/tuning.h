#pragma once
// Runtime-tunable parameters. Defaults come from build flags (-DSTATIC_ROUTE_...);
// the web tool (tools/web/sa_ban.html) changes them over UART or HC-05 Bluetooth with
// "$SET,NAME,VALUE" while the car is not running. RAM only: a reboot restores defaults.
// Included inside namespace StaticRoute after wheel_calibration.h.

#ifndef STATIC_ROUTE_CRUISE_CPS
#define STATIC_ROUTE_CRUISE_CPS 400.0f  // First floor test. Change to 700 only after validation.
#endif
#ifndef STATIC_ROUTE_APPROACH_CPS
#define STATIC_ROUTE_APPROACH_CPS 200.0f
#endif
#ifndef STATIC_ROUTE_AVOID_CPS
#define STATIC_ROUTE_AVOID_CPS 300.0f
#endif
#ifndef STATIC_ROUTE_LAT_ACCEL
#define STATIC_ROUTE_LAT_ACCEL 300.0f
#endif
#ifndef STATIC_ROUTE_LATERAL_GAIN
#define STATIC_ROUTE_LATERAL_GAIN 2.8e-4f
#endif
#ifndef STATIC_ROUTE_HEADING_GAIN
#define STATIC_ROUTE_HEADING_GAIN 0.027f
#endif
#ifndef STATIC_ROUTE_FILLET_MM
#define STATIC_ROUTE_FILLET_MM 150.0f
#endif
#ifndef STATIC_ROUTE_SAFE_MARGIN_MM
#define STATIC_ROUTE_SAFE_MARGIN_MM float(StaticMap::SAFE_MARGIN)
#endif
#ifndef STATIC_ROUTE_DETECT_MM
#define STATIC_ROUTE_DETECT_MM 650.0f
#endif

#ifndef STATIC_ROUTE_GYRO_SCALE
#define STATIC_ROUTE_GYRO_SCALE 1.0f  // web: calibration page, "xoay tay 360 do"
#endif
#ifndef STATIC_ROUTE_SYNC_GAIN
#define STATIC_ROUTE_SYNC_GAIN 3.0f   // 1/s: cross-coupled wheel sync (0 = off)
#endif
#ifndef STATIC_ROUTE_START_FIX
#define STATIC_ROUTE_START_FIX 1.0f   // 1: fit the hand-placed START pose from the VL53 beams
#endif
#ifndef STATIC_ROUTE_RANGE_FIX
#define STATIC_ROUTE_RANGE_FIX 1.0f   // 1: correct the position from beams on fixed boxes
#endif
// Per-sensor VL53L0X offset in mm (sensor 0..3 = XSHUT PA2..PA5 = J8..J11), subtracted from
// every reading: offset = reading - true distance. Measure with a flat board ($RANGE) or
// from a run's #BEAM_FIT (web tool, "Bản đồ & hiệu chỉnh cảm biến").
// Floor echoes (sensors tilted down see the floor, see floorEcho in localize.h):
// readings up to FLOOR_MAX_MM may be floor (0 = filter off); within FLOOR_MARGIN of the
// learned floor range they are dropped.
#ifndef STATIC_ROUTE_FLOOR_MAX_MM
#define STATIC_ROUTE_FLOOR_MAX_MM 360.0f
#endif
#ifndef STATIC_ROUTE_FLOOR_MARGIN_MM
#define STATIC_ROUTE_FLOOR_MARGIN_MM 40.0f
#endif
// Breakaway PWM: a wheel that is commanded to move but still stands needs more than its
// running PWM to overcome static friction (left wheel: PWM 18 still stood, log 28/11). 0 = off.
#ifndef STATIC_ROUTE_KICK_PWM_L
#define STATIC_ROUTE_KICK_PWM_L 25.0f
#endif
#ifndef STATIC_ROUTE_KICK_PWM_R
#define STATIC_ROUTE_KICK_PWM_R 0.0f
#endif
// 1: stop (WHEEL_L/R_STALL_DIR) when a driven wheel gives no pulse for 750 ms or turns
// backwards. 0: keep driving (NO_TRACK_PROGRESS still stops a car that makes no progress).
#ifndef STATIC_ROUTE_STALL_STOP
#define STATIC_ROUTE_STALL_STOP 1.0f
#endif
#ifndef STATIC_ROUTE_RANGE_OFS_0
#define STATIC_ROUTE_RANGE_OFS_0 0.0f
#endif
#ifndef STATIC_ROUTE_RANGE_OFS_1
#define STATIC_ROUTE_RANGE_OFS_1 0.0f
#endif
#ifndef STATIC_ROUTE_RANGE_OFS_2
#define STATIC_ROUTE_RANGE_OFS_2 0.0f
#endif
#ifndef STATIC_ROUTE_RANGE_OFS_3
#define STATIC_ROUTE_RANGE_OFS_3 0.0f
#endif

struct Tuning {
    float cruiseCps, approachCps, avoidCps;  // per-wheel CPS limits: cruise, near GOAL, in a detour
    float latAccel;                          // mm/s^2 allowed in curves
    float lateralGain, headingGain;          // tracking feedback (1/mm^2, 1/mm)
    float filletMm;                          // corner radius at N1..N3 (applies at the next START)
    float safeMarginMm;                      // extra gap beside the car body when planning detours
    float detectMm;                          // ignore range echoes farther than this
    float gyroScale;                         // multiplies the gyro rate (360 / measured turn)
    float startFix, rangeFix;                // 0/1 switches, see localize.h
    float syncGain;                          // wheel sync: mm/s of correction per mm of lag
    float rangeOfs0, rangeOfs1, rangeOfs2, rangeOfs3;  // VL53L0X offsets, mm (see rangeMm)
    float floorMaxMm, floorMarginMm;                   // floor-echo filter (localize.h)
    float kickPwmL, kickPwmR;                          // breakaway PWM of a standing wheel
    float stallStop;                                   // 0/1: wheel stall/direction guard
};
constexpr Tuning DefaultTuning = {STATIC_ROUTE_CRUISE_CPS, STATIC_ROUTE_APPROACH_CPS, STATIC_ROUTE_AVOID_CPS,
                                  STATIC_ROUTE_LAT_ACCEL, STATIC_ROUTE_LATERAL_GAIN, STATIC_ROUTE_HEADING_GAIN,
                                  STATIC_ROUTE_FILLET_MM, STATIC_ROUTE_SAFE_MARGIN_MM, STATIC_ROUTE_DETECT_MM,
                                  STATIC_ROUTE_GYRO_SCALE, STATIC_ROUTE_START_FIX, STATIC_ROUTE_RANGE_FIX,
                                  STATIC_ROUTE_SYNC_GAIN, STATIC_ROUTE_RANGE_OFS_0, STATIC_ROUTE_RANGE_OFS_1,
                                  STATIC_ROUTE_RANGE_OFS_2, STATIC_ROUTE_RANGE_OFS_3,
                                  STATIC_ROUTE_FLOOR_MAX_MM, STATIC_ROUTE_FLOOR_MARGIN_MM,
                                  STATIC_ROUTE_KICK_PWM_L, STATIC_ROUTE_KICK_PWM_R, STATIC_ROUTE_STALL_STOP};
Tuning tune = DefaultTuning;

struct TuneParam { const char *name; float Tuning::*field; float lo, hi; };
constexpr TuneParam TuneTable[] = {
    {"CRUISE_CPS",   &Tuning::cruiseCps,    200.0f, 700.0f},
    {"APPROACH_CPS", &Tuning::approachCps,  100.0f, 300.0f},
    {"AVOID_CPS",    &Tuning::avoidCps,     150.0f, 700.0f},
    {"LAT_ACCEL",    &Tuning::latAccel,     100.0f, 800.0f},
    {"LATERAL_GAIN", &Tuning::lateralGain,  0.5e-4f, 10e-4f},
    {"HEADING_GAIN", &Tuning::headingGain,  0.005f, 0.08f},
    {"FILLET_MM",    &Tuning::filletMm,     60.0f, 300.0f},
    {"SAFE_MARGIN",  &Tuning::safeMarginMm, 0.0f,  50.0f},
    {"DETECT_MM",    &Tuning::detectMm,     250.0f, 1200.0f},
    {"GYRO_SCALE",   &Tuning::gyroScale,    0.8f,  1.25f},
    {"START_FIX",    &Tuning::startFix,     0.0f,  1.0f},
    {"RANGE_FIX",    &Tuning::rangeFix,     0.0f,  1.0f},
    {"SYNC_GAIN",    &Tuning::syncGain,     0.0f,  8.0f},
    {"RANGE_OFS_0",  &Tuning::rangeOfs0,  -60.0f, 60.0f},
    {"RANGE_OFS_1",  &Tuning::rangeOfs1,  -60.0f, 60.0f},
    {"RANGE_OFS_2",  &Tuning::rangeOfs2,  -60.0f, 60.0f},
    {"RANGE_OFS_3",  &Tuning::rangeOfs3,  -60.0f, 60.0f},
    {"FLOOR_MAX_MM", &Tuning::floorMaxMm,   0.0f, 600.0f},
    {"FLOOR_MARGIN", &Tuning::floorMarginMm, 10.0f, 120.0f},
    {"KICK_PWM_L",   &Tuning::kickPwmL,     0.0f,  40.0f},
    {"KICK_PWM_R",   &Tuning::kickPwmR,     0.0f,  40.0f},
    {"STALL_STOP",   &Tuning::stallStop,    0.0f,  1.0f},
};
constexpr unsigned TuneCount = sizeof(TuneTable)/sizeof(TuneTable[0]);
constexpr bool defaultsInRange(unsigned i = 0) {
    return i >= TuneCount || (DefaultTuning.*(TuneTable[i].field) >= TuneTable[i].lo &&
                              DefaultTuning.*(TuneTable[i].field) <= TuneTable[i].hi && defaultsInRange(i+1));
}
static_assert(defaultsInRange(), "A -DSTATIC_ROUTE_... default is outside its allowed range");

// Old names kept so the control code reads the same as before.
float &CruiseCps = tune.cruiseCps, &ApproachCps = tune.approachCps, &AvoidCps = tune.avoidCps;
float &LatAccelMm = tune.latAccel, &LateralGain = tune.lateralGain, &HeadingGain = tune.headingGain;
float &DetectMm = tune.detectMm;
// Offset-corrected VL53L0X reading in mm (raw must not be RangeSensors::NoTarget).
float rangeMm(unsigned i, uint16_t raw) {
    const float ofs = i == 0 ? tune.rangeOfs0 : i == 1 ? tune.rangeOfs1 : i == 2 ? tune.rangeOfs2 : tune.rangeOfs3;
    return float(raw) - ofs;
}
