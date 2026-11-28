// 5-node route with smooth (filleted) corners + measured-feedforward PI wheels.
// The car rounds corners while moving and sidesteps blocking boxes seen by the
// four front VL53L0X sensors with a smooth lateral offset (no stop-and-pivot).
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include "static_route/config.h"
#include "static_route/telemetry.h"
#include "navigation/range_sensors.h"
#ifndef STATIC_ROUTE_HOST_TEST
#include <Arduino.h>
#include <Wire.h>
#endif
#ifndef STATIC_ROUTE_BAUD
#define STATIC_ROUTE_BAUD 115200
#endif

namespace StaticRoute {
constexpr float Pi = 3.14159265f, Rad = Pi/180.0f;
// sinf/cosf/tanf for the angles used here (|x| up to a few hundred rad). newlib's versions
// carry a full-range argument reduction (~3 KB of flash, the chip has no FPU).
// Max error ~1e-7 (Taylor to x^11 on [-pi/2, pi/2]).
float sinf(float x) {
    x -= 6.28318531f*float(lroundf(x*0.159154943f));  // -> [-pi, pi]
    if (x > 0.5f*Pi) x = Pi - x; else if (x < -0.5f*Pi) x = -Pi - x;
    const float q = x*x;
    return x*(1 + q*(-1.66666667e-1f + q*(8.33333333e-3f + q*(-1.98412698e-4f
               + q*(2.75573192e-6f + q*-2.50521084e-8f)))));
}
float cosf(float x) { return sinf(x + 0.5f*Pi); }
float tanf(float x) { return sinf(x)/cosf(x); }
#include "navigation/wheel_calibration.h"
float bound(float v, float lo, float hi) { return fmaxf(lo, fminf(hi, v)); }
float wrap(float a) {
    while (a > Pi) a -= 2*Pi;
    while (a < -Pi) a += 2*Pi;
    return a;
}
struct Pose { float x, y, h; };
struct Motion { float v, w; };
#include "static_route/tuning.h"
#include "static_route/path.h"
#include "static_route/avoid.h"
constexpr Pose StartPose{float(START_X), float(START_Y), START_HEADING_DEG*Rad};
Pose pose = StartPose;
Motion request{};
float gyroBias = 0, yawRate = 0;
int32_t encoderTotal[2]{};
// Route-only motor control.
// CPS limits are per wheel, not a command to force both wheels to equal CPS.
// CruiseCps/ApproachCps/AvoidCps live in tuning.h (runtime adjustable, 200..700 cruise).
constexpr float TurnCps = 200.0f;
constexpr float MaxCountsPerMm = CountsPerMm[0] > CountsPerMm[1] ? CountsPerMm[0] : CountsPerMm[1];
constexpr float RouteAccel = 700.0f / MaxCountsPerMm;
constexpr float RouteDecel = 900.0f / MaxCountsPerMm;
// Wheel speed loop = the floor model PROVEN on this car (NhungProject, branch
// stm32-autonomous-robot, robot_config.h / speed_pi.c / motor_control.c: that firmware drove the
// whole course). There, duty = |v|/gain + 0.16 + 0.0006*err + I (v mm/s, I <= 0.3, duty <= 140/255),
// gain L 1000 / R 1085.68 mm/s, 5.666 / 5.124 counts/mm. In PWM and counts/s: 40.8 PWM to get going
// plus 0.0450 (L) / 0.0458 (R) PWM per CPS; Kp 0.028 PWM per CPS, Ki 0.14 PWM per CPS*s.
// (The earlier bench table needed only ~16 PWM for 400 CPS: on the floor the wheels lagged.)
constexpr float RouteKp[2] = {0.028f, 0.028f};
constexpr float RouteKi[2] = {0.14f, 0.14f};
constexpr float RouteFfOffset = 40.8f, RouteFfSlope[2] = {0.0450f, 0.0458f};
constexpr float RoutePwmMax = 140.0f, RouteIntegralMax = 76.5f;
constexpr float RoutePwmRise = 300.0f, RoutePwmFall = 300.0f;  // duty slew, PWM/s
// Breakaway, same as the proven firmware: a wheel asked for more than 40 mm/s that turns below 35 %
// of it gets at least 78 PWM, rising 0.1275 PWM per ms of lag (140 after ~0.5 s).
constexpr float BoostStartPwm = 78.0f, BoostPwmPerMs = 0.1275f, BoostMinMmS = 40.0f;
static_assert(EncoderSign[0] == -1 && EncoderSign[1] == 1, "Check encoder polarity");

// Smooth tracking (Kanayama-style, gains per mm so the response is speed independent).
// curvature = path curvature - LateralGain*lateralError + HeadingGain*sin(headingError)
// LateralGain, HeadingGain, LatAccelMm and AvoidCps are in tuning.h.
constexpr float LateralSatMm = 60.0f;
constexpr float MaxCurv = 1.0f/50.0f;          // radius 50 mm: inner wheel still forward (Track/2 = 45 mm)
constexpr float PlanDecel = 0.8f*RouteDecel;  // planner brakes a bit softer than the slew allows
constexpr float AlignStartDeg = 35.0f;         // pivot in place only if the start heading is this far off
constexpr float OffPathMm = 100.0f;

// VL53L0X mounts from the competition car (J8..J11): forward/left of the centre, yaw (+ left).
struct Mount { float forward, left, yaw; };
constexpr Mount Mounts[RangeSensors::Count] = {
    {45, 25, 35.43f*Rad}, {45, 25, 0}, {45, -25, 0}, {45, -25, -35.43f*Rad}};
constexpr float HardStopMm = 90.0f;  // straight beam this close = stop now (DetectMm: tuning.h)
constexpr float LookAheadMm = 900.0f;

// Feedforward: the proven floor model above (both directions).
float routeFeedforward(unsigned i, int, float magnitude) { return RouteFfOffset + RouteFfSlope[i]*magnitude; }

struct Wheel {
    float cps = 0, integral = 0, duty = 0, targetCps = 0;
    uint32_t lastPulse = 0, stoppedAt = 0, startedAt = 0;
    int direction = 0, wrong = 0, applied = 0;
    float lowMs = 0;  // how long it has run below 35 % of its target (breakaway)
    bool watching = false;
    void stop(uint32_t now) {
        if (applied || duty > 0) stoppedAt = now;
        duty = integral = targetCps = lowMs = 0;
        wrong = applied = 0; watching = false;
        // Keep filtered cps: SETTLE must observe actual coast, not zeroed feedback.
    }
    bool observe(int ticks, float dt, uint32_t now) {
        const float tau = fabsf(targetCps) <= 400.0f ? 0.065f : 0.040f;
        cps += dt/(tau+dt) * (ticks/dt-cps);
        if (!watching) return true;
        const int forward = ticks*direction;
        if (forward > 0) { lastPulse = now; wrong = 0; }
        if (forward < 0) wrong -= forward;
        // Keep the original 750 ms no-pulse and wrong-direction protection.
        return now-lastPulse < 750 && (now-startedAt < 125 || wrong < 24);
    }
    int output(float ref, unsigned index, float dt, uint32_t now) {
        if (fabsf(ref) < 5) { stop(now); return 0; }
        const int sign = ref > 0 ? 1 : -1;
        if (direction && direction != sign) {
            if (applied || duty > 0) { stop(now); return 0; }
            if (now-stoppedAt < 50 || fabsf(cps) > 30) return 0;
            integral = 0; wrong = 0; watching = false;
        }
        if (direction != sign) { direction = sign; watching = false; }
        targetCps = ref;
        const float magnitude = fabsf(ref);
        // Start monitoring every commanded motion, including very low CPS.
        // Do not reset the no-pulse timer when the target changes magnitude.
        if (!watching) { watching = true; lastPulse = startedAt = now; wrong = 0; }
        const float error = magnitude - sign*cps;
        const float ff = routeFeedforward(index, sign, magnitude);
        const float rise = RouteKi[index]*error;
        const float nextI = bound(integral + rise*dt, -RouteIntegralMax, RouteIntegralMax);
        // Anti-windup for saturation and duty slew. No forced PWM 42/78.
        const float lo = fmaxf(0, duty-RoutePwmFall*dt);
        const float hi = fminf(RoutePwmMax, duty+RoutePwmRise*dt);
        const float proposed = ff + RouteKp[index]*error + nextI;
        if ((proposed >= lo && proposed <= hi) || (proposed > hi && error < 0) || (proposed < lo && error > 0))
            integral = nextI;
        duty = bound(ff + RouteKp[index]*error + integral, lo, hi);
        // Breakaway: while the wheel still stands (< 30 CPS) output at least KICK_PWM. Only the
        // output: the PI state (duty) is untouched, so once the wheel turns it drops straight
        // back to the PI value (kinetic friction is lower) and does not run ahead of the other.
        const float kick = fminf(index ? tune.kickPwmR : tune.kickPwmL, RoutePwmMax);
        // Breakaway of the proven firmware: asked > 40 mm/s, turning forward below 35 % of it ->
        // at least 78 PWM, +0.1275 PWM per ms of lag (output only, like the kick).
        float boost = 0;
        if (magnitude > BoostMinMmS*CountsPerMm[index] && sign*cps >= 0 && sign*cps < 0.35f*magnitude) {
            lowMs = fminf(500.0f, lowMs + dt*1000.0f);
            boost = fminf(RoutePwmMax, BoostStartPwm + BoostPwmPerMs*lowMs);
        } else lowMs = 0;
        applied = sign*int(lroundf(fmaxf(fabsf(cps) < 30 ? fmaxf(duty, kick) : duty, boost)));
        return applied;
    }
} wheels[2];

// Original odometry and gyro-bias code (route-only copy from the supplied ZIP).
#define STATIC_ROUTE_ODOMETRY_ONLY
struct BiasEstimator {
    unsigned n=0;
    float sum=0, minimum=0, maximum=0;
    bool sample(float raw, bool moved) {
        if (moved || fabsf(raw)>8) { n=0; return false; }
        if (!n) { sum=0; minimum=maximum=raw; }
        minimum=fminf(minimum,raw); maximum=fmaxf(maximum,raw);
        if (maximum-minimum>1.8f) { n=0; return false; }
        sum+=raw;
        if (++n<180) return false;
        gyroBias=sum/n;
        return true;
    }
} bias;

#ifndef STATIC_ROUTE_ODOMETRY_ONLY
struct Ray { float x, y, dx, dy; };
Ray rayFrom(const Pose &p, int i) {
    const Mount &m=Mounts[i];
    const float u=cosf(p.h), v=sinf(p.h);
    return {p.x+m.forward*u-m.left*v,p.y+m.forward*v+m.left*u,
            cosf(p.h+m.yaw),sinf(p.h+m.yaw)};
}
#endif
float separation(const Pose &a, const Pose &b) {
    return hypotf(a.x-b.x,a.y-b.y);
}
float travelled=0, positionError=5, headingError=2*Rad, slipTime=0, lastRate=0;
struct TimedPose { Pose value; uint32_t at; };
TimedPose history[12]{};
uint8_t historyNext=0, historySize=0;
void rememberPose(uint32_t now) {
    history[historyNext]={pose,now};
    historyNext=(historyNext+1)%12;
    if (historySize<12) ++historySize;
}
Pose sampleOrigin(uint32_t at) {
    Pose result=pose;
    for (int i=0;i<historySize;++i) {
        const TimedPose &p=history[(historyNext+11-i)%12];
        result=p.value;
        if (int32_t(at-p.at)>=0) break;
    }
    return result;
}
void resetOdometry(Pose origin, uint32_t now) {
    pose=origin; travelled=0; encoderTotal[0]=encoderTotal[1]=0;
    slipTime=0; positionError=5; headingError=2*Rad; lastRate=yawRate;
    historySize=historyNext=0; rememberPose(now);
}
#ifndef STATIC_ROUTE_ODOMETRY_ONLY
bool predicting() {
    return phase==Phase::MANUAL_MAPPING || phase==Phase::TRACKING ||
           phase==Phase::OBSTACLE_AVOIDANCE;
}
#endif
void predict(int left, int right, float dt, uint32_t now) {
    const float dl=left/CountsPerMm[0], dr=right/CountsPerMm[1];
    const float ds=(dl+dr)*0.5f, encTurn=(dr-dl)/Track;
    const float gyroTurn=(yawRate+lastRate)*0.5f*dt;
    lastRate=yawRate;
    const float mismatch=fabsf(encTurn-gyroTurn);
    const bool slipping=mismatch>0.012f+0.55f*dt;
    slipTime=bound(slipTime+(slipping?dt:-0.45f*dt),0,1);
    const bool still=!left && !right && fabsf(yawRate)<0.45f*Rad;
    const float gyroWeight=slipping?0.96f:0.82f;
    const float dh=still?0:gyroWeight*gyroTurn+(1-gyroWeight)*encTurn;
    pose.x+=ds*cosf(pose.h+dh*0.5f);
    pose.y+=ds*sinf(pose.h+dh*0.5f);
    pose.h=wrap(pose.h+dh);
    travelled+=fabsf(ds);
    headingError=fminf(0.6f,headingError+0.003f*fabsf(dh)+0.00018f*dt+0.027f*mismatch);
    positionError=fminf(150,positionError+0.0035f*fabsf(ds)+0.12f*mismatch+0.012f*slipping);
    encoderTotal[0]+=left; encoderTotal[1]+=right;
    rememberPose(now);
}

#undef STATIC_ROUTE_ODOMETRY_ONLY

enum class RobotState { INITIALIZATION, WAIT_START, RUN_ROUTE, FINISH_BLINK, FAULT };
// ALIGN: pivot only when the start heading is far off. TRACK: continuous smooth
// following (corners and avoidance included). SETTLE: final stop at GOAL.
enum class LegPhase { ALIGN, TRACK, SETTLE };
enum class ImuRead { NewSample, NotReady, BusError };
RobotState state = RobotState::INITIALIZATION;
LegPhase legPhase = LegPhase::ALIGN;
uint32_t stateAt = 0, runAt = 0, legPhaseAt = 0, lastGoodAt = 0, lastLogAt = 0;
uint32_t lastProgressAt = 0, stillSince = 0, compareAt = 0;
uint16_t previousCount[2]{};
unsigned target = 1, runNumber = 0;  // target = next MAP node to pass
float bestProgress = 0, encoderTurn = 0, gyroTurn = 0, maxCross = 0;
float remaining = 0, cross = 0, angleError = 0, targetDistance = 0;
bool settlingStill = false;
const char *stopReason = "BOOT";
TxQueue tx;
#include "static_route/localize.h"

Path path;
unsigned pathSeg = 0;
float station = 0, offsetNow = 0, refCurv = 0;
uint32_t fixedSeen = 0;     // bit per fixed MAP box id already reported this run
uint32_t maxControlUs = 0;  // worst control() duration this run, measured on the target
constexpr float CoastDecelMm = 300.0f;  // assumed coast deceleration after a cut (measure it)
ObstacleMap obstacles;
Avoidance avoid[2];
uint32_t rangeSeenAt[RangeSensors::Count]{};
Shift shiftAt(float s) {
    const Shift a = avoid[0].at(s), b = avoid[1].at(s);  // zones never overlap
    return {a.d+b.d, a.slope+b.slope, a.curv+b.curv};
}
bool avoiding(float s) {
    for (const auto &a : avoid) if (a.active && s > a.s0 && s < a.s3) return true;
    return false;
}
// Goal first switch and the run checks it turns into warnings (softFault below). The map keeps
// the Warn bits of each run (#MAP_WARN): WarnNames must follow the enum order.
#ifndef STATIC_ROUTE_GOAL_FIRST
#define STATIC_ROUTE_GOAL_FIRST 0
#endif
bool goalFirst = STATIC_ROUTE_GOAL_FIRST;
constexpr float GoalNearMm = 60.0f;      // goal first: stuck this close to GOAL counts as arrived
constexpr uint32_t StuckEndMs = 15000;   // goal first: stuck this long elsewhere ends the run
enum Warn : unsigned { WarnAvoid, WarnObstacleStop, WarnRangeStale, WarnMapFull, WarnSlip,
                       WarnGyroEncoder, WarnOffPath, WarnGoalPassed, WarnNotSettled, WarnGoalFar,
                       WarnNoProgress, WarnTurn, WarnCount };
constexpr const char *WarnNames[] = {"AVOID_FAIL", "OBSTACLE_STOP", "RANGE_STALE", "OBSTACLE_MAP_FULL",
                                     "WHEEL_SLIP", "GYRO_ENCODER_DISAGREE", "OFF_PATH", "GOAL_PASSED",
                                     "NOT_SETTLED", "GOAL_FAR", "NO_TRACK_PROGRESS", "TURN_NO_PROGRESS"};
static_assert(sizeof(WarnNames)/sizeof(WarnNames[0]) == WarnCount, "WarnNames must follow enum Warn");
uint32_t warned = 0;  // Warn bits already reported this run
#include "static_route/map_store.h"

struct Button {
    bool raw = false, armed = false;
    uint32_t changed = 0;
    bool pressed(bool down, uint32_t now) {
        if (down != raw) { raw = down; changed = now; }
        if (now-changed < 35) return false;
        if (!raw) { armed = true; return false; }
        if (!armed) return false;
        armed = false;
        return true;
    }
    void requireRelease(uint32_t now) { armed = false; changed = now; }
} button;

// Target adapter. The host tests substitute encoder/gyro data and a motor sink.
void cutDrive();
void writeMotors(int leftPwm, int rightPwm, uint32_t sampledAt);
// Cross-coupled wheel sync. lag[i] = counts the wheel should have made (nominal target,
// before the sync correction) minus counts it really made. If one motor is weaker (same PWM,
// fewer pulses) its lag grows relative to the other; the difference in mm is fed back to
// both targets (+ to the slow wheel, - to the fast one) BEFORE the car turns off its line.
struct WheelSync { float lag[2]{}, nominal[2]{}, maxMm = 0, peakMm = 0; uint32_t logAt = 0; } sync;
float syncErrorMm() { return sync.lag[0]/CountsPerMm[0] - sync.lag[1]/CountsPerMm[1]; }
void stopDrive(uint32_t now) {
    cutDrive();
    request = {};
    for (auto &wheel : wheels) wheel.stop(now);
    sync.lag[0] = sync.lag[1] = sync.nominal[0] = sync.nominal[1] = 0;
}
float speed(unsigned i) { return wheels[i].cps/CountsPerMm[i]; }

int rangeLog(unsigned i, uint32_t now) {
    const RangeSensors::Reading &r = RangeSensors::get(i);
    return RangeSensors::fresh(i, now) && r.mm != RangeSensors::NoTarget ? int(lroundf(rangeMm(i, r.mm))) : -1;
}
float rangeNow(unsigned i, uint32_t now) {  // corrected mm, -1 = no target / stale
    const RangeSensors::Reading &r = RangeSensors::get(i);
    return RangeSensors::fresh(i, now) && r.mm != RangeSensors::NoTarget ? rangeMm(i, r.mm) : -1.0f;
}
const char *phaseName() {
    if (legPhase == LegPhase::ALIGN) return "ALIGN";
    if (legPhase == LegPhase::SETTLE) return "SETTLE";
    return avoiding(station) ? "AVOID" : "TRACK";
}
#include "static_route/hits.h"
constexpr char CsvColumns[] =
    "TIME_MS,X_MM,Y_MM,YAW_DEG,WAYPOINT,LEFT_SPEED,RIGHT_SPEED,HEADING_ERROR,CROSS_TRACK_ERROR,"
    "TARGET_CPS_L,TARGET_CPS_R,PWM_L,PWM_R,PHASE,ACTUAL_CPS_L,ACTUAL_CPS_R,"
    "S_MM,OFFSET_MM,RANGE0,RANGE1,RANGE2,RANGE3\r\n";
// Hand calibration ($CAL,START / $CAL,STOP): encoder ticks (sign-corrected) and gyro angle.
struct Calibration { bool active = false, saturated = false; int32_t ticks[2]{}; float yaw = 0; uint32_t startedAt = 0, logAt = 0; } cal;
// Motor-driven straight calibration: tools/calibrate_stlink.py zeroes cal, sets cal.active and
// writes calDriveTicks over ST-LINK; the car drives forward at CalDriveCps holding the gyro
// heading until the wheels counted calDriveTicks on average, then the tool asks for the distance
// measured on the floor. Unlike a hand push, the wheels roll under their own torque (a geared
// motor turned by hand skids: 28/11 hand pushes gave 0.8 and 2.3 counts/mm).
// No cable while it drives: the tool sets calArmed over ST-LINK (LED solid), the ST-LINK is
// unplugged (car stays powered), SW1 starts the drive instead of the route, and the result stays
// in RAM (cal, frozen at the end) until the ST-LINK is plugged back in and the tool reads it.
uint16_t calDriveTicks = 0;
uint32_t calDriveAt = 0;
uint8_t calArmed = 0;  // 1: straight drive, 2: one circle (tools/test_circle_stlink.py)
bool calCircle = false;
constexpr float CalDriveCps = 300.0f;
// Circle test (encoders + gyro together): left turn on radius CalCircleR at CalCircleMmS until the
// gyro has integrated 360 deg; the tool compares the wheel travel with the gyro angle.
constexpr float CalCircleR = 200.0f, CalCircleMmS = 50.0f;
constexpr uint16_t CalDriveTicks = 900;   // ~410 mm at 2.2 counts/mm
uint32_t lastControlAt = 0;  // newest control time, used as "now" by commands
uint32_t millis32() { return lastControlAt; }
int32_t sensorTicks[2]{};
float sensorGyroZ = 0;
bool sensorSampled = false;

void logSensors(uint32_t now) {
    char line[120];
    int ranges[RangeSensors::Count];
    for (unsigned i = 0; i < RangeSensors::Count; ++i) {
        const auto &reading = RangeSensors::get(i);
        ranges[i] = !RangeSensors::fresh(i, now) ? -2 :
                    reading.mm == RangeSensors::NoTarget ? -1 : int(reading.mm);
    }
    const bool fresh = sensorSampled && state != RobotState::FAULT && now-lastGoodAt <= IMU_STALE_MS;
    const bool calibrated = fresh && state != RobotState::INITIALIZATION;
    char enc[2][12]{};
    if (fresh) {
        for (unsigned i = 0; i < 2; ++i) snprintf(enc[i], sizeof(enc[i]), "%ld", (long)sensorTicks[i]);
    }
    snprintf(line, sizeof(line), "#SENSORS,%s,%s,%s,%s,%d,%d,%d,%d\r\n",
             enc[0], enc[1],
             fresh ? Decimal(sensorGyroZ).text : "",
             calibrated ? Decimal(yawRate/Rad).text : "",
             ranges[0], ranges[1], ranges[2], ranges[3]);
    tx.push(line, true);
}
void logCal(const char *tag, uint32_t now) {
    char line[80];
    snprintf(line, sizeof(line), "#%s,%lu,%ld,%ld,%s\r\n", tag, (unsigned long)(now-cal.startedAt),
             (long)cal.ticks[0], (long)cal.ticks[1], Decimal(cal.yaw/Rad).text);
    tx.push(line);
}
void logPose(uint32_t now, bool periodic) {
    char line[260];
    snprintf(line, sizeof(line), "%lu,%s,%s,%s,%u,%s,%s,%s,%s,%s,%s,%d,%d,%s,%s,%s,%s,%s,%d,%d,%d,%d\r\n",
             (unsigned long)(now-runAt), Decimal(pose.x).text, Decimal(pose.y).text,
             Decimal(pose.h/Rad).text, target, Decimal(speed(0)).text,
             Decimal(speed(1)).text, Decimal(angleError/Rad).text, Decimal(cross).text,
             Decimal(wheels[0].targetCps).text, Decimal(wheels[1].targetCps).text,
             wheels[0].applied, wheels[1].applied, phaseName(),
             Decimal(wheels[0].cps).text, Decimal(wheels[1].cps).text,
             Decimal(station).text, Decimal(offsetNow).text,
             rangeLog(0, now), rangeLog(1, now), rangeLog(2, now), rangeLog(3, now));
    tx.push(line, periodic);
}
void logPath() {
    char line[96];
    for (unsigned i = 0; i < path.count; ++i) {
        const Seg &g = path.seg[i];
        snprintf(line, sizeof(line), "#PATH_SEG,%u,%s,%s,%s,%s,%s\r\n", i, Decimal(g.x0).text,
                 Decimal(g.y0).text, Decimal(g.h0/Rad).text, Decimal(g.len).text,
                 Decimal(g.k ? 1/g.k : 0).text);
        tx.push(line);
    }
}
void logObstacle(const Obstacle &o, float s, float lat) {
    char line[96];
    snprintf(line, sizeof(line), "#OBSTACLE,%u,%s,%s,%s,%s,%s\r\n", unsigned(o.id),
             o.kind == 'F' ? "FIXED" : o.kind == 'R' ? "RANDOM" : "UNKNOWN",
             Decimal(o.x).text, Decimal(o.y).text, Decimal(s).text, Decimal(lat).text);
    tx.push(line);
}
void logAvoid(const Avoidance &a) {
    char line[110];
    snprintf(line, sizeof(line), "#AVOID,%u,%s,%s,%s,%s,%s,%s\r\n", unsigned(a.id),
             a.offset > 0 ? "LEFT" : "RIGHT", Decimal(a.offset).text, Decimal(a.s0).text,
             Decimal(a.s1).text, Decimal(a.s2).text, Decimal(a.s3).text);
    tx.push(line);
}
void waypointEvent(const char *name, unsigned node, uint32_t now) {
    char line[120];
    snprintf(line, sizeof(line), "#WAYPOINT_%s,%u,%lu,%d,%d,%s,%s,%s,%s\r\n",
             name, node, (unsigned long)(now-runAt), int(ROUTE[node].x), int(ROUTE[node].y),
             Decimal(pose.x).text, Decimal(pose.y).text, Decimal(pose.h/Rad).text,
             Decimal(travelled).text);
    tx.push(line);
}
float goalError() { return hypotf(GOAL_X-pose.x, GOAL_Y-pose.y); }
void endReport(const char *event, const char *why, uint32_t now) {
    char line[420];
    logPose(now, false);
    logBeamFit();
    closeHit(now);  // a hit still being merged belongs to this run's map
    mapFinish(now, runAt, why, goalError(), warned, hit.bumpPeak);
    snprintf(line, sizeof(line),
             "#%s\r\n#TOTAL_TIME_MS,%lu\r\n#TOTAL_DISTANCE_MM,%s\r\n"
             "#FINAL_X_MM,%s\r\n#FINAL_Y_MM,%s\r\n#FINAL_YAW_DEG,%s\r\n"
             "#GOAL_ERROR_MM,%s\r\n#MAX_CROSS_TRACK_ERROR_MM,%s\r\n"
             "#DROPPED_SAMPLES,%lu\r\n#DROPPED_EVENTS,%lu\r\n#MAX_CONTROL_US,%lu\r\n#MAX_SYNC_MM,%s\r\n#STOP_REASON,%s\r\n",
             event, (unsigned long)(now-runAt), Decimal(travelled).text,
             Decimal(pose.x).text, Decimal(pose.y).text, Decimal(pose.h/Rad).text,
             Decimal(goalError()).text, Decimal(maxCross).text, (unsigned long)tx.droppedSamples,
             (unsigned long)tx.droppedEvents, (unsigned long)maxControlUs, Decimal(sync.maxMm).text, why);
    tx.push(line);
}
float placeMoveTicks = 0, placeMoveYaw = 0;  // leaky sums: a real move vs the bump of pressing SW1
void waitStart(uint32_t now) {
    startBeams.clear(); placeMoveTicks = placeMoveYaw = 0;  // the car may be anywhere now: average afresh
    state = RobotState::WAIT_START;
    stateAt = now;
    button.requireRelease(now);
    tx.push("#WAIT_START\r\n");
}
void dumpParams();
void logState();
void fault(const char *why, uint32_t now) {
    if (state == RobotState::FAULT) return;
    stopDrive(now);
    const bool wasRunning = state == RobotState::RUN_ROUTE;
    state = RobotState::FAULT;
    stateAt = now;
    stopReason = why;
    if (wasRunning) endReport("ROUTE_FAULT", why, now);
    else {
        char line[85];
        snprintf(line, sizeof(line), "#FAULT\r\n#STOP_REASON,%s\r\n", why);
        tx.push(line);
    }
}
// Goal first (-DSTATIC_ROUTE_GOAL_FIRST=1, "uu tien ve dich"): a run check that would stop the
// car only reports #WARN,<why> (once per run per check) and the car keeps driving to GOAL:
// avoidance that found no room, a beam close ahead, a stale range sensor, a full obstacle map,
// wheel slip, gyro/encoder disagreement, off path, GOAL missed or not settled, no progress
// (NO_TRACK_PROGRESS / TURN_NO_PROGRESS: a car pushing against something keeps driving, the
// motors and the TB6612 get hot). Still stops: SW1 / $STOP, CONTROL_TIMEOUT, MPU_*, ENCODER_JUMP.
// (Declarations above the map store: the map keeps the Warn bits of the run.)
// True: the run was stopped (strict mode), the caller returns. False: warned, keep driving.
bool softFault(const char *why, Warn bit, uint32_t now) {
    if (!goalFirst) { fault(why, now); return true; }
    if (!(warned & (1UL << bit))) {
        warned |= 1UL << bit;
        char line[48];
        snprintf(line, sizeof(line), "#WARN,%s\r\n", why);
        tx.push(line);
    }
    return false;
}

void setLegPhase(LegPhase next, uint32_t now) {
    legPhase = next;
    legPhaseAt = lastProgressAt = now;
    bestProgress = 1.0e6f;
    settlingStill = false;
}
// Errors against the (possibly shifted) smooth reference at the car's station.
void updateErrors() {
    float lateral = 0;
    station = path.track(pathSeg, pose.x, pose.y, lateral);
    for (auto &a : avoid) {
        // Commit once the car enters the ramp or the box is DecideMm away: no flip-flopping
        // near it. The committed (final) plan is logged again for the UART observer.
        Obstacle &o = obstacles.items[a.obstacle];
        if (a.active && !o.frozen && (station >= a.s0 || 0.5f*(a.s1+a.s2) - station <= DecideMm)) {
            o.frozen = true;
            logAvoid(a);
        }
        if (a.active && station > a.s3) a.active = false;
    }
    const PathPoint ref = path.at(station);
    const Shift sh = shiftAt(station);
    offsetNow = sh.d;
    cross = lateral - sh.d;  // positive: car is left of the reference
    refCurv = shiftedCurv(ref.k, sh);  // exact, also on arcs (see avoid.h)
    angleError = wrap(shiftedHeading(ref.h, ref.k, sh) - pose.h);
    remaining = path.length - station;
    targetDistance = hypotf(pose.x-GOAL_X, pose.y-GOAL_Y);
    maxCross = fmaxf(maxCross, fabsf(cross));
}
// Nodes are passed on the move: log END/START when the station crosses each arc midpoint.
void passNodes(uint32_t now) {
    while (target+1 < ROUTE_COUNT && station >= path.nodeS[target]) {
        waypointEvent("END", target, now);
        ++target;
        waypointEvent("START", target, now);
    }
}
void startRun(uint32_t now, uint16_t left, uint16_t right) {
    stopDrive(now);
    for (auto &wheel : wheels) wheel = Wheel{};
    previousCount[0] = left; previousCount[1] = right;
    const StartFix place = tune.startFix > 0.5f ? fitStart() : StartFix{StartPose, 0, 0, "OFF"};
    resetOdometry(place.status[0] == 'F' ? StartPose : place.pose, now);  // FAR: keep nominal
    learnFloor(pose);
    rangeFix = RangeFix{};
    sync = WheelSync{}; sync.logAt = now;
    path.build();
    pathSeg = 0; obstacles.clear(); fixedSeen = 0; maxControlUs = 0;
    for (auto &a : avoid) a = Avoidance{};
    for (unsigned i = 0; i < RangeSensors::Count; ++i) rangeSeenAt[i] = RangeSensors::get(i).at;
    stuck = StuckReadings{};
    warned = 0;
    target = 1; maxCross = encoderTurn = gyroTurn = 0;
    runAt = stateAt = lastGoodAt = compareAt = lastLogAt = now;
    tx.droppedSamples = tx.droppedEvents = 0;
    cal.active = false;
    mapBegin(now);
    hitsBegin();
    state = RobotState::RUN_ROUTE; stopReason = "RUNNING";
    char line[48];
    snprintf(line, sizeof(line), "#ROUTE_STARTED,%u\r\n", ++runNumber);
    tx.push(line);
    dumpParams();  // the log records the parameters this run used
    logStartFix("START_POSE", place);
    logFloor();
    logPath();
    tx.push(CsvColumns);
    waypointEvent("START", 0, now); waypointEvent("END", 0, now); waypointEvent("START", 1, now);
    updateErrors();
    setLegPhase(fabsf(angleError) > AlignStartDeg*Rad ? LegPhase::ALIGN : LegPhase::TRACK, now);
    logPose(now, false);
}
// ---- Commands from the web tool or a terminal (UART or HC-05 Bluetooth, same USART1) ----
// One ASCII line each, '\n' or '\r' terminated, '$' optional ("map" = "$MAP"). Replies start with '#'.
//   $PING                -> #PONG,<state>
//   $GET                 -> #PARAM,NAME,VALUE,MIN,MAX for every parameter, then #STATE
//   $SET,NAME,VALUE      -> #PARAM,... (refused while the route runs: #ERR,BUSY)
//   $DEFAULTS            -> restore build defaults, then the #PARAM list
//   $START / $STOP       -> same as pressing SW1 to start / stop (#ACK or #ERR,STATE)
//   $REBOOT              -> software reset (not while running)
//   $CAL,START / $CAL,STOP -> hand calibration while waiting: #CAL / #CAL_DONE,ms,ticksL,ticksR,yawDeg
//   $MAP                 -> last run's map from flash: #MAP_BEGIN ... #MAP_END (or #MAP_EMPTY)
//   $SENSORS             -> #SENSORS,ticksL,ticksR,rawZ,correctedZ,J8,J9,J10,J11
//   $RANGE               -> #RANGE,r0,r1,r2,r3 raw VL53 mm (-1 none), for offset measurement
//   $LINK,BLE / $LINK,UART -> #ACK,LINK_BLE / #ACK,LINK_UART: pace the output for the link (below)
// A BLE module forwards only ~1 KB/s and drops bytes when its buffer overflows, so on BLE the run
// log is sent every BleLogMs and the UART output is limited to BleBytesPerSec (sample lines are
// dropped first when the queue fills; events are kept). RAM only: a reboot is back to UART pace.
constexpr uint32_t BleLogMs = 250, BleBytesPerSec = 1000;
uint32_t logMs = LOG_MS;  // run log period
uint32_t txRate = 0;      // bytes/s sent to USART1, 0 = no limit
enum class Remote : uint8_t { None, Start, Stop };
Remote remote = Remote::None;
bool rebootRequested = false;
#ifndef STATIC_ROUTE_AUTO_START_MS
#define STATIC_ROUTE_AUTO_START_MS 0  // > 0: the first run after power-on starts by itself
#endif
uint32_t autoStartMs = STATIC_ROUTE_AUTO_START_MS;  // ... this long after WAIT_START (no SW1)
bool startQueued = false;  // SW1 pressed while the gyro calibrates or the map is being saved: go right after
const char *stateName() {
    switch (state) {
        case RobotState::INITIALIZATION: return "INIT";
        case RobotState::WAIT_START: return "WAIT_START";
        case RobotState::RUN_ROUTE: return "RUN_ROUTE";
        case RobotState::FINISH_BLINK: return "FINISH";
        default: return "FAULT";
    }
}
void logState() {
    char line[64];
    snprintf(line, sizeof(line), "#STATE,%s,%s\r\n", stateName(), stopReason);
    tx.push(line);
}
void logParam(const TuneParam &p) {
    char line[80];
    snprintf(line, sizeof(line), "#PARAM,%s,%s,%s,%s\r\n", p.name, Number(tune.*p.field).text,
             Number(p.lo).text, Number(p.hi).text);
    tx.push(line);
}
void dumpParams() { for (const auto &p : TuneTable) logParam(p); }
void reply(const char *tag, const char *what) {
    char line[64];
    snprintf(line, sizeof(line), "#%s,%s\r\n", tag, what);
    tx.push(line);
}
// Small decimal parser ("-12.5", "0.00028", "2.8e-4"). newlib's strtof costs ~16 KB of flash.
bool parseNumber(const char *s, float &out) {
    if (!s) return false;
    bool negative = *s == '-';
    if (*s == '-' || *s == '+') ++s;
    float v = 0, scale = 1;
    bool digits = false, fraction = false;
    for (; *s; ++s) {
        if (*s >= '0' && *s <= '9') {
            digits = true;
            if (fraction) { scale *= 0.1f; v += (*s-'0')*scale; } else v = v*10 + (*s-'0');
        } else if (*s == '.' && !fraction) fraction = true;
        else break;
    }
    if (digits && (*s == 'e' || *s == 'E')) {
        ++s;
        const bool down = *s == '-';
        if (*s == '-' || *s == '+') ++s;
        int e = 0;
        if (*s < '0' || *s > '9') return false;
        while (*s >= '0' && *s <= '9' && e < 40) e = e*10 + (*s++ - '0');
        while (e--) v = down ? v*0.1f : v*10;
    }
    while (*s == ' ') ++s;
    if (!digits || *s) return false;
    out = negative ? -v : v;
    return true;
}
bool commandUnknown = false;  // set by handleCommand for FORMAT / UNKNOWN_COMMAND (auto-baud below)
void handleCommand(char *line, uint32_t now = millis32()) {
    // "$MAP" or just "map" typed in a serial terminal: the '$' is optional, case is ignored,
    // stray leading bytes (spaces, keyboard-layout junk) are skipped.
    while (*line && *line != '$' && !((*line >= 'A' && *line <= 'Z') || (*line >= 'a' && *line <= 'z'))) ++line;
    if (*line == '$') ++line;
    if (!*line) { commandUnknown = true; reply("ERR", "FORMAT"); return; }
    char *cmd = line, *name = strchr(cmd, ','), *value = nullptr;
    if (name) { *name++ = 0; value = strchr(name, ','); if (value) *value++ = 0; }
    for (char *c = cmd; *c; ++c) if (*c >= 'a' && *c <= 'z') *c = char(*c-'a'+'A');
    if (name) for (char *c = name; *c; ++c) if (*c >= 'a' && *c <= 'z') *c = char(*c-'a'+'A');  // "cal,start" 
    const bool running = state == RobotState::RUN_ROUTE;
    if (!strcmp(cmd, "PING")) reply("PONG", stateName());
    else if (!strcmp(cmd, "SENSORS")) logSensors(now);
    else if (!strcmp(cmd, "GET")) { dumpParams(); logState(); }
    else if (!strcmp(cmd, "SET")) {
        if (running) { reply("ERR", "BUSY"); return; }
        const TuneParam *p = nullptr;
        for (const auto &t : TuneTable) if (name && !strcmp(name, t.name)) p = &t;
        if (!p) { reply("ERR", "UNKNOWN_PARAM"); return; }
        float v = 0;
        if (!parseNumber(value, v) || !isfinite(v) || v < p->lo || v > p->hi) { reply("ERR", "RANGE"); return; }
        tune.*(p->field) = v;
        updateClearances();
        logParam(*p);
    } else if (!strcmp(cmd, "DEFAULTS")) {
        if (running) { reply("ERR", "BUSY"); return; }
        tune = DefaultTuning; updateClearances(); dumpParams();
    } else if (!strcmp(cmd, "START")) {
        if (state != RobotState::WAIT_START) { reply("ERR", "STATE"); return; }
        if (mapSavePending) { reply("ERR", "SAVING"); return; }  // the map write is < 1 s away
        remote = Remote::Start; reply("ACK", "START");
    } else if (!strcmp(cmd, "STOP")) {
        if (!running) { reply("ERR", "STATE"); return; }
        remote = Remote::Stop; reply("ACK", "STOP");
    } else if (!strcmp(cmd, "CAL")) {
        // Wheel calibration with the motors off: push the car straight by hand over a
        // measured distance, or turn it in place by hand. Only while waiting for START.
        if (name && !strcmp(name, "START")) {
            if (state != RobotState::WAIT_START) { reply("ERR", "STATE"); return; }
            cal = Calibration{}; cal.active = true; cal.startedAt = cal.logAt = millis32();
            reply("ACK", "CAL_START");
        } else if (name && !strcmp(name, "STOP")) {
            if (!cal.active) { reply("ERR", "STATE"); return; }
            cal.active = false; logCal("CAL_DONE", millis32());
        } else { commandUnknown = true; reply("ERR", "FORMAT"); }
    } else if (!strcmp(cmd, "MAP")) {
        if (running) { reply("ERR", "BUSY"); return; }
        startMapDump();
    } else if (!strcmp(cmd, "RANGE")) {
        if (running) { reply("ERR", "BUSY"); return; }
        int r[RangeSensors::Count];
        for (unsigned i = 0; i < RangeSensors::Count; ++i) {
            const RangeSensors::Reading &x = RangeSensors::get(i);
            r[i] = RangeSensors::fresh(i, millis32()) && x.mm != RangeSensors::NoTarget ? int(x.mm) : -1;
        }
        char line[48];
        snprintf(line, sizeof(line), "#RANGE,%d,%d,%d,%d\r\n", r[0], r[1], r[2], r[3]);
        tx.push(line);
    } else if (!strcmp(cmd, "LINK")) {
        const bool ble = name && !strcmp(name, "BLE");
        if (!ble && !(name && !strcmp(name, "UART"))) { commandUnknown = true; reply("ERR", "FORMAT"); return; }
        logMs = ble ? BleLogMs : LOG_MS;
        txRate = ble ? BleBytesPerSec : 0;
        reply("ACK", ble ? "LINK_BLE" : "LINK_UART");
    } else if (!strcmp(cmd, "REBOOT")) {
        if (running) { reply("ERR", "BUSY"); return; }
        rebootRequested = true; reply("ACK", "REBOOT");
    } else { commandUnknown = true; reply("ERR", "UNKNOWN_COMMAND"); }
}
constexpr uint32_t FinishHoldMs = 3000;
uint32_t placeLogAt = 0;
void serviceUi(bool down, uint32_t now, uint16_t left, uint16_t right) {
    const bool press = button.pressed(down, now);
    const Remote r = remote;
    remote = Remote::None;
    if (state == RobotState::FINISH_BLINK && now-stateAt >= FinishHoldMs) {
        waitStart(now);
        return;
    }
    const bool autoGo = autoStartMs && runNumber == 0 && now-stateAt >= autoStartMs;  // first run only
    if (press && (state == RobotState::INITIALIZATION || (state == RobotState::WAIT_START && mapSavePending)))
        startQueued = true;  // the last run's map is written to flash first, then the new run starts
    const bool start = (press || r == Remote::Start || autoGo || startQueued) && state == RobotState::WAIT_START && !mapSavePending;
    if (start) startQueued = false;
    if (start && calArmed) {  // armed over ST-LINK: calibration drive / circle test, not the route
        calCircle = calArmed == 2;
        calArmed = 0;
        cal = Calibration{}; cal.active = true; cal.startedAt = cal.logAt = now;
        calDriveTicks = calCircle ? 0xFFFF : CalDriveTicks;
        return;
    }
    const bool stop = (press || r == Remote::Stop) && state == RobotState::RUN_ROUTE;
    if (start) startRun(now, left, right);
    else if (stop) {
        stopDrive(now);
        stopReason = press ? "MANUAL_SW1" : "REMOTE_STOP";
        endReport("ROUTE_STOPPED", stopReason, now);
        waitStart(now);
    }
}
// LED: blinks while waiting for SW1, solid while running, stays solid FinishHoldMs
// after the route ends, then the car resets to WAIT_START (blinking again).
bool ledOn(uint32_t now) {
    const uint32_t age = now-stateAt;
    switch (state) {
        case RobotState::WAIT_START: return calArmed || calDriveTicks || (age/250)%2 == 0;  // solid: calibration
        case RobotState::RUN_ROUTE: return true;
        case RobotState::FINISH_BLINK: return true;
        case RobotState::FAULT: return (age/100)%2 == 0;
        default: return false;
    }
}
float slew(float old, float next, float rise, float fall, float dt) {
    return old + bound(next-old, -fall*dt, rise*dt);
}
bool advancing(float metric, float step, uint32_t now) {
    if (metric < bestProgress-step) { bestProgress = metric; lastProgressAt = now; }
    return now-lastProgressAt < 4500;
}
// Fastest speed allowed at station s with curvature k (lateral accel + per-wheel CPS cap).
float curveSpeed(float k, float s) {
    const float a = fabsf(k);
    const float cps = avoiding(s) ? fminf(AvoidCps, CruiseCps) : CruiseCps;
    const float wheelCap = cps/MaxCountsPerMm/(1 + 0.5f*Track*a);
    return a < 1.0e-5f ? wheelCap : fminf(wheelCap, sqrtf(LatAccelMm/a));
}
// Look ahead along the path so the car slows BEFORE a corner or an avoidance bend.
float plannedSpeed() {
    float v = curveSpeed(refCurv, station);
    for (float ds = 25; ds <= 350 && station+ds < path.length; ds += 25) {
        const float s = station+ds;
        const float cap = curveSpeed(shiftedCurv(path.curvature(s), shiftAt(s)), s);
        v = fminf(v, sqrtf(cap*cap + 2*PlanDecel*ds));
    }
    // GOAL: same approach/brake profile as the original stop-and-go test.
    const float brake = sqrtf(2*RouteDecel*fmaxf(0, remaining - BRAKE_AT_MM*0.5f));
    const float approach = fminf(NEAR_SPEED_MM_S, ApproachCps/MaxCountsPerMm) + fmaxf(0, remaining-NEAR_DISTANCE_MM)*0.9f;
    v = fminf(v, fminf(approach, brake));
    return v*bound(1-fabsf(angleError)/(60*Rad), 0.25f, 1);
}
void follow(float dt, uint32_t now) {
    updateErrors();
    if (legPhase == LegPhase::SETTLE) {
        request = {};
        const bool still = fabsf(speed(0)) <= STILL_MM_S && fabsf(speed(1)) <= STILL_MM_S
                           && fabsf(yawRate) <= STILL_DEG_S*Rad;
        if (!still) settlingStill = false;
        else if (!settlingStill) { stillSince = now; settlingStill = true; }
        const bool timedOut = now-legPhaseAt > 1800;
        if (timedOut && softFault("NOT_SETTLED", WarnNotSettled, now)) return;
        if (!timedOut && (!settlingStill || now-stillSince < SETTLE_MS)) return;
        if (targetDistance > POSITION_TOL_MM && softFault("MISSED_WAYPOINT", WarnGoalFar, now)) return;
        waypointEvent("END", target, now);
        stopDrive(now); stopReason = targetDistance > POSITION_TOL_MM ? "GOAL_NEAR" : "GOAL_REACHED";
        state = RobotState::FINISH_BLINK; stateAt = now;
        endReport("ROUTE_FINISHED", stopReason, now);
        return;
    }
    if (legPhase == LegPhase::ALIGN) {  // only used when the start heading is far off
        const float turnCap = fminf(TURN_RAD_S, 2.0f*TurnCps/(Track*MaxCountsPerMm));
        const float turn = bound(3.4f*angleError - 0.15f*yawRate, -turnCap, turnCap);
        if ((!advancing(fabsf(angleError), Rad, now) || now-legPhaseAt > 10000) &&
            softFault("TURN_NO_PROGRESS", WarnTurn, now)) return;
        request.v = 0;
        const bool aligned = fabsf(angleError) <= ANGLE_TOL_DEG*Rad;
        request.w = slew(request.w, aligned ? 0 : turn, ANG_ACCEL_RAD_S2, ANG_ACCEL_RAD_S2, dt);
        if (aligned && fabsf(yawRate) <= STILL_DEG_S*Rad && fabsf(request.w) < 0.001f
            && fabsf(speed(0)) <= STILL_MM_S && fabsf(speed(1)) <= STILL_MM_S)
            setLegPhase(LegPhase::TRACK, now);
        return;
    }
    passNodes(now);
    // Aim inside the GOAL acceptance disk to leave room for wheel coast.
    if (remaining <= BRAKE_AT_MM && targetDistance <= POSITION_TOL_MM) {
        stopDrive(now);
        setLegPhase(LegPhase::SETTLE, now);
        return;
    }
    if (remaining <= 0) {  // past the GOAL plane outside the disk: goal first stops here anyway
        if (softFault("MISSED_WAYPOINT", WarnGoalPassed, now)) return;
        stopDrive(now);
        setLegPhase(LegPhase::SETTLE, now);
        return;
    }
    if ((fabsf(cross) > OffPathMm || fabsf(angleError) > 75*Rad) && softFault("OFF_PATH", WarnOffPath, now)) return;
    // Goal first: knocked far off the path heading (a bump, a hand): stop, pivot back (ALIGN), go on.
    if (goalFirst && fabsf(angleError) > 60*Rad) { stopDrive(now); setLegPhase(LegPhase::ALIGN, now); return; }
    if (!advancing(remaining, 3.0f, now)) {
        noteHit(HitStuck, 0, now);
        if (softFault("NO_TRACK_PROGRESS", WarnNoProgress, now)) return;
        // Goal first: blocked within GoalNearMm of GOAL (the end wall, a box) = arrived there.
        if (target == 4 && targetDistance <= GoalNearMm) { stopDrive(now); setLegPhase(LegPhase::SETTLE, now); return; }
        // Blocked elsewhere for StuckEndMs: pushing longer only drains the battery and heats the
        // motors (28/11 16:50: 230 s against the end wall, then MPU_READ). Stop, keep the map.
        if (now-lastProgressAt > StuckEndMs) { fault("STUCK", now); return; }
    }
    request.v = slew(request.v, plannedSpeed(), RouteAccel, RouteDecel, dt);
    // Curvature command: path + avoidance feedforward, lateral and heading feedback.
    const float curv = bound(refCurv - LateralGain*bound(cross, -LateralSatMm, LateralSatMm)
                             + HeadingGain*sinf(angleError), -MaxCurv, MaxCurv);
    // Limit curvature during translation: neither wheel receives a reverse setpoint.
    const float wLimit = 1.85f*request.v/Track;  // inner wheel >= 7 % forward (MaxCurv)
    request.w = bound(slew(request.w, request.v*curv, ANG_ACCEL_RAD_S2, ANG_ACCEL_RAD_S2, dt),
                      -wLimit, wLimit);
}
void actuate(uint32_t now, float dt) {
    if (state != RobotState::RUN_ROUTE || (!request.v && !request.w)) { stopDrive(now); return; }
    const float cap = legPhase == LegPhase::ALIGN ? TurnCps :
        ((remaining <= NEAR_DISTANCE_MM || targetDistance <= NEAR_DISTANCE_MM) ? ApproachCps :
         avoiding(station) ? fminf(AvoidCps, CruiseCps) : CruiseCps);
    // Scale both targets together: preserve curvature and avoid exceeding per-wheel CPS limit.
    const float halfDiff = 0.5f*Track*request.w;
    const float peak = fmaxf(fabsf((request.v-halfDiff)*CountsPerMm[0]),
                             fabsf((request.v+halfDiff)*CountsPerMm[1]));
    if (peak > cap) { request.v *= cap/peak; request.w *= cap/peak; }
    const float diff = 0.5f*Track*request.w;
    sync.nominal[0] = (request.v-diff)*CountsPerMm[0];
    sync.nominal[1] = (request.v+diff)*CountsPerMm[1];
    // Correction only while both wheels drive the same way (not while pivoting in ALIGN).
    // Limited to 30 % of the slower wheel's speed: a stalled wheel must not drag the other
    // one to a halt (the stall guard has to blame the right wheel).
    const float lim = fminf(60.0f, 0.3f*fminf(fabsf(request.v-diff), fabsf(request.v+diff)));
    const float corr = legPhase == LegPhase::TRACK ? bound(tune.syncGain*syncErrorMm(), -lim, lim) : 0;
    const int left = wheels[0].output(sync.nominal[0] + corr*CountsPerMm[0], 0, dt, now);
    const int right = wheels[1].output(sync.nominal[1] - corr*CountsPerMm[1], 1, dt, now);
    writeMotors(left, right, now);
}
int delta16(uint16_t current, uint16_t old) {
    const unsigned d = uint16_t(current-old);
    return d < 32768 ? int(d) : int(d)-65536;
}

// A newly confirmed obstacle: report where it is relative to the path.
void announce(const Obstacle &o) {
    float s = -1, lat = 0;
    const bool near = path.nearest(o.x, o.y, station, station+LookAheadMm, s, lat);
    logObstacle(o, near ? s : -1, near ? lat : 0);
}
// Every confirmed box that blocks the reference ahead gets a smooth sidestep. An early,
// noisy estimate may not fit yet: retry as it firms up, give up only at DecideMm.
// Until the car enters a planned detour, the plan follows the refined estimate (the
// reference is unchanged at the car, so replacing it is seamless).
// Fixed boxes never block: the filleted path and every detour are checked against them.
// At most one plan is computed per call (every 50 ms) to bound the control step.
uint32_t reviewAt = 0;
// -DSTATIC_ROUTE_AVOID=0: no detours around unknown obstacles. The static route already clears every
// MAP box and the 4 random-box spots (~36 mm), like the firmware that finished the course; floor
// echoes of down-tilted VL53s made phantom "unknown" boxes and detours into real ones (28/11 17:40).
// Obstacles are still detected, logged (#OBSTACLE, map) and the fixed boxes still correct the pose.
#ifndef STATIC_ROUTE_AVOID
#define STATIC_ROUTE_AVOID 1
#endif
void reviewObstacles(uint32_t now) {
    if (!STATIC_ROUTE_AVOID || now-reviewAt < 50) return;
    reviewAt = now;
    for (unsigned i = 0; i < obstacles.count && state == RobotState::RUN_ROUTE; ++i) {
        Obstacle &o = obstacles.items[i];
        if (!o.confirmed || o.frozen || (o.kind != 'U' && o.kind != 'R')) continue;
        Avoidance *own = nullptr;
        for (auto &a : avoid) if (a.active && a.obstacle == i) own = &a;
        if (own && station >= own->s0) { o.frozen = true; continue; }  // already inside it
        float s = -1, lat = 0;
        if (!path.nearest(o.x, o.y, station, station+LookAheadMm, s, lat) || s <= station+1.0f)
            continue;                                     // behind the car / outside look-ahead
        // Zones never overlap, so without its own plan the reference at s is unshifted.
        if (fabsf(lat - (own ? 0 : shiftAt(s).d)) >= BlockMm) {
            if (own) { own->active = false; o.planned = false; }  // refined: it no longer blocks
            continue;
        }
        Avoidance *slot = own ? own : !avoid[0].active ? &avoid[0] : !avoid[1].active ? &avoid[1] : nullptr;
        // A re-plan keeps its ramp start (still ahead of the car), so replacing it is seamless.
        float from = own ? own->s0 : station + 10.0f;
        for (const auto &a : avoid) if (a.active && &a != own) from = fmaxf(from, a.s3);
        Avoidance plan;
        const PlanResult result = slot ? planAvoid(path, obstacles, o.id, from, s, lat, plan)
                                       : PlanResult::NoRoom;
        if (result == PlanResult::Ok) {
            plan.obstacle = uint8_t(i);
            *slot = plan; o.planned = true;
            if (!own) logAvoid(plan);  // first plan; the committed one is logged on freeze
            return;
        }
        // A refined estimate that would need a longer ramp: keep the earlier plan only if
        // its remaining part still clears the box where it is now believed to be.
        float worst = 0;
        if (own && result == PlanResult::TooClose &&
            checkDetour(path, obstacles, *own, fmaxf(station, own->s0), own->s3, worst)) return;
        if (own) { own->active = false; o.planned = false; }
        if (result == PlanResult::NoRoom && s-station > DecideMm) return;  // not yet: re-estimate
        const bool late = result == PlanResult::TooClose;
        char line[48];
        snprintf(line, sizeof(line), "#AVOID_FAIL,%u,%s\r\n", unsigned(o.id), late ? "TOO_CLOSE" : "NO_ROOM");
        tx.push(line);
        if (softFault(late ? "OBSTACLE_TOO_CLOSE" : "NO_AVOID_PATH", WarnAvoid, now)) return;
        o.frozen = true;  // goal first: no detour for it, drive on along the route
        return;
    }
}
// Turn each new VL53L0X sample into a world point using the pose at the sample time.
void scanRanges(uint32_t now) {
#ifndef STATIC_ROUTE_NO_RANGE
    for (unsigned i = 0; i < RangeSensors::Count && state == RobotState::RUN_ROUTE; ++i) {
        if (!RangeSensors::fresh(i, now)) {
            if (softFault("RANGE_STALE", WarnRangeStale, now)) return;
            continue;  // goal first: drive on without this sensor
        }
        const RangeSensors::Reading &r = RangeSensors::get(i);
        if (r.at == rangeSeenAt[i]) continue;
        rangeSeenAt[i] = r.at;
        if (r.mm == RangeSensors::NoTarget || stuckReading(i, r.mm)) continue;  // stuck: not a distance
        const float mm = rangeMm(i, r.mm);  // offset-corrected (RANGE_OFS_i)
        if (mm > DetectMm || floorEcho(i, mm)) continue;  // floor: not an object
        const Pose p = sampleOrigin(r.at);
        const Mount &m = Mounts[i];
        const float c = cosf(p.h), sn = sinf(p.h), dx = cosf(p.h+m.yaw), dy = sinf(p.h+m.yaw);
        const float hx = p.x + m.forward*c - m.left*sn + mm*dx;
        const float hy = p.y + m.forward*sn + m.left*c + mm*dy;
        const bool inside = hx >= -30 && hy >= -30 && hx <= StaticMap::MAP_WIDTH+30 && hy <= StaticMap::MAP_HEIGHT+30;
        const Obstacle seen = obstacles.classify(hx, hy, dx, dy, now);
        // Last-resort stop for the straight beams. For anything not on the MAP the distance
        // grows with speed, since the car coasts after the cut (CoastDecelMm: measure it).
        // MAP boxes keep the fixed 90 mm: the path is verified clear of them, and the beams
        // sweep past them at short range while rounding a corner.
        const float v = fmaxf(0, 0.5f*(speed(0)+speed(1)));
        const bool known = inside && (seen.kind == 'F' || seen.kind == 'R');
        const float stopMm = known ? HardStopMm : HardStopMm + v*v/(2*CoastDecelMm) + v*0.06f;
        if ((i == 1 || i == 2) && mm < stopMm) {
            noteHit(HitNear, uint8_t(1u << i), now);
            if (softFault("OBSTACLE_STOP", WarnObstacleStop, now)) return;
        }
        if (!inside) continue;  // something outside the taped map
        if (seen.kind == 'F') {  // fixed MAP box: reported once per run, never stored
            float residual;
            fixFromBeam(p, i, mm, seen.id, tune.rangeFix > 0.5f, &residual);
            if (isfinite(residual)) noteBeamFit(i, residual);  // -> #BEAM_FIT / map
            const uint32_t bit = 1UL << (seen.id & 31);
            if (!(fixedSeen & bit)) { fixedSeen |= bit; announce(seen); }
            continue;
        }
        if (Obstacle *o = obstacles.note(seen, hx, hy, now)) announce(*o);
        if (obstacles.overflow && !(warned & (1UL << WarnMapFull))) {
            tx.push("#AVOID_FAIL,0,MAP_FULL\r\n");
            if (softFault("OBSTACLE_MAP_FULL", WarnMapFull, now)) return;  // goal first: no new boxes
        }
    }
    reviewObstacles(now);
#else
    (void)now;
#endif
}
void control(uint32_t now, uint16_t left, uint16_t right, ImuRead imu, float rawDps, bool tickSeen) {
    if (state == RobotState::FAULT) return;
    const uint32_t elapsed = now-lastGoodAt;
    if (state == RobotState::RUN_ROUTE && elapsed > CONTROL_TIMEOUT_MS) {
        fault("CONTROL_TIMEOUT", now); return;
    }
    // One failed I2C read (motor current noise) only skips that sample; IMU_STALE_MS without a
    // good one ends the run (MPU_READ if the bus kept failing, else MPU_STALE).
    if (elapsed > IMU_STALE_MS) { fault(imu == ImuRead::BusError ? "MPU_READ" : "MPU_STALE", now); return; }
    if (imu != ImuRead::NewSample || !elapsed) return;
    if (!isfinite(rawDps)) { fault("MPU_INVALID", now); return; }
    if (fabsf(rawDps) >= 245.0f) {  // the +-250 deg/s range is full
        if (state == RobotState::RUN_ROUTE) { fault("MPU_INVALID", now); return; }
        // Turned by hand while waiting: clip instead of faulting. A hand calibration is spoiled.
        if (cal.active && !cal.saturated) { cal.saturated = true; tx.push("#ERR,GYRO_TOO_FAST\r\n"); }
        rawDps = bound(rawDps, -245.0f, 245.0f);
    }
    lastGoodAt = lastControlAt = now;
    const float dt = elapsed*0.001f;
    const int ticks[] = {EncoderSign[0]*delta16(left, previousCount[0]),
                         EncoderSign[1]*delta16(right, previousCount[1])};
    previousCount[0] = left; previousCount[1] = right;
    sensorTicks[0] += ticks[0];
    sensorTicks[1] += ticks[1];
    sensorGyroZ = rawDps;
    sensorSampled = true;
    yawRate = (rawDps-gyroBias)*Rad*GyroSign*GyroScale*tune.gyroScale;
    if (state == RobotState::INITIALIZATION) {
        startBeams.sample(now);
        if (bias.sample(rawDps, ticks[0] || ticks[1])) {
            if (!tickSeen) fault("SYSTICK_GUARD", now);
            else {
                char line[40];
                snprintf(line, sizeof(line), "#GYRO_BIAS,%s\r\n", Decimal(gyroBias).text);
                tx.push(line);
                waitStart(now);
            }
        } else if (now-stateAt >= 12000) fault("GYRO_NOT_STILL", now);
        return;
    }
    if (state == RobotState::WAIT_START) {
        // Car must be still while the START beams are averaged. Start over only when the car is
        // really moved (> ~30 counts or 1.5 deg, leaky over ~1 s): pressing SW1 jolts it a little
        // and must not wipe the averages just before START (#START_POSE / #FLOOR need them).
        placeMoveTicks = 0.99f*placeMoveTicks + float(abs(ticks[0]) + abs(ticks[1]));
        placeMoveYaw = 0.99f*placeMoveYaw + yawRate*dt;
        if (placeMoveTicks > 30 || fabsf(placeMoveYaw) > 1.5f*Rad || cal.active) {
            startBeams.clear(); placeMoveTicks = placeMoveYaw = 0;
        } else if (!ticks[0] && !ticks[1] && fabsf(yawRate) <= 2*Rad) startBeams.sample(now);
        if (!cal.active && tune.startFix > 0.5f && now-placeLogAt >= 1000) {
            placeLogAt = now;
            logStartFix("PLACE", fitStart());  // live placement error while waiting for SW1
        }
    }
    if (state == RobotState::WAIT_START && cal.active) {  // hand-push / hand-turn calibration
        cal.ticks[0] += ticks[0]; cal.ticks[1] += ticks[1];
        cal.yaw += yawRate*dt;
        if (now-cal.logAt >= 100) { cal.logAt = now; logCal("CAL", now); }
    }
    if (state == RobotState::WAIT_START && calDriveTicks) {
        for (unsigned i=0; i<2; ++i) wheels[i].observe(ticks[i], dt, now);
        if (!calDriveAt) calDriveAt = now;
        const float done = 0.5f*float(abs(cal.ticks[0]) + abs(cal.ticks[1]));
        const bool finished = calCircle ? fabsf(cal.yaw) >= 2*Pi : done >= calDriveTicks;
        if (!cal.active || finished || now-calDriveAt > (calCircle ? 45000u : 20000u)) {
            // Keep the result in the flash map too (reason CAL_CIRCLE / CAL_DRIVE; ticks in finalX/Y,
            // gyro deg in finalYaw): power can go off before the ST-LINK reads it.
            mapBegin(now);
            mapFinish(now, calDriveAt, calCircle ? "CAL_CIRCLE" : "CAL_DRIVE", 0, 0, 0);
            mapRec.finalX = float(cal.ticks[0]); mapRec.finalY = float(cal.ticks[1]); mapRec.finalYaw = cal.yaw/Rad;
            mapRec.check = mapCheck(mapRec);
            stopDrive(now); calDriveTicks = 0; calDriveAt = 0;
            cal.active = false;  // freeze the result: picking the car up must not change it
        } else if (calCircle) {
            const float w = CalCircleMmS/CalCircleR, half = 0.5f*Track*w;  // left turn
            writeMotors(wheels[0].output((CalCircleMmS-half)*CountsPerMm[0], 0, dt, now),
                        wheels[1].output((CalCircleMmS+half)*CountsPerMm[1], 1, dt, now), now);
        } else {
            const float hold = bound(cal.yaw*150.0f, -40.0f, 40.0f);  // turned left (yaw > 0): left faster
            writeMotors(wheels[0].output(CalDriveCps+hold, 0, dt, now), wheels[1].output(CalDriveCps-hold, 1, dt, now), now);
        }
    }
    if (state != RobotState::RUN_ROUTE) return;
    for (unsigned i=0; i<2; ++i) {
        if (fabsf(float(ticks[i])) > 8.0f + 8000.0f*dt) { fault("ENCODER_JUMP", now); return; }
        if (!wheels[i].observe(ticks[i], dt, now) && tune.stallStop > 0.5f) {
            fault(i ? "WHEEL_R_STALL_DIR" : "WHEEL_L_STALL_DIR", now); return;
        }
    }
    for (unsigned i=0; i<2; ++i)
        sync.lag[i] = legPhase != LegPhase::TRACK ? 0 : bound(sync.lag[i] + sync.nominal[i]*dt - ticks[i], -400.0f, 400.0f);
    sync.peakMm = fmaxf(sync.peakMm, fabsf(syncErrorMm()));
    sync.maxMm = fmaxf(sync.maxMm, sync.peakMm);
    if (now-sync.logAt >= 1000) {  // worst wheel lag difference of the last second
        char line[40];
        snprintf(line, sizeof(line), "#SYNC,%s\r\n", Decimal(sync.peakMm).text);
        tx.push(line);
        sync.logAt = now; sync.peakMm = 0;
    }
    encoderTurn += (ticks[1]/CountsPerMm[1]-ticks[0]/CountsPerMm[0])/Track;
    gyroTurn += (yawRate+lastRate)*0.5f*dt;
    predict(ticks[0], ticks[1], dt, now);
    if (slipTime > 0.22f) {
        noteHit(HitSlip, 0, now);
        if (softFault("WHEEL_SLIP", WarnSlip, now)) return;
        slipTime = 0;
    }
    if (now-compareAt >= 450) {
        if (fabsf(encoderTurn-gyroTurn) > 8*Rad + 0.20f*fabsf(encoderTurn)) {
            noteHit(HitTwist, 0, now);
            if (softFault("GYRO_ENCODER_DISAGREE", WarnGyroEncoder, now)) return;
        }
        compareAt = now; encoderTurn = gyroTurn = 0;
    }
    updateErrors();  // station from this cycle's pose before obstacles are reviewed
    scanRanges(now);
    if (state != RobotState::RUN_ROUTE) return;
    follow(dt, now);
    actuate(now, dt);
    logRangeFix(now);
    if (state == RobotState::RUN_ROUTE) {
        float r[RangeSensors::Count];
        for (unsigned i = 0; i < RangeSensors::Count; ++i) r[i] = rangeNow(i, now);
        serviceHits(dt, now);
        mapSample(now, r);
    }
    if (state == RobotState::RUN_ROUTE && now-lastLogAt >= logMs) {
        logPose(now, true); lastLogAt = now;
    }
}
// One received byte of a command line. A serial terminal sends Backspace/DEL as bytes (the
// screen shows the character erased): honour them; drop other control / non-ASCII bytes.
char rxLine[64];
unsigned rxLen = 0;
// Auto-baud bookkeeping (see serviceCommands): a link at another baud rate delivers mostly
// non-printable bytes. Typed text never does, so a mistyped command is not counted as junk.
unsigned rxJunk = 0;        // non-printable bytes since the last understood command
uint32_t rxJunkAt = 0;      // when the first of them arrived
bool rxUnderstood = false;  // a command was understood at the current baud rate
void rxByte(int c, uint32_t now) {
    if (c != '\n' && c != '\r' && c != 8 && c != 127 && (c < 32 || c > 126) && !rxJunk++) rxJunkAt = now;
    if (c == '\n' || c == '\r') {
        if (rxLen) {
            rxLine[rxLen] = 0; commandUnknown = false;
            handleCommand(rxLine, now);
            if (!commandUnknown) { rxJunk = 0; rxUnderstood = true; }
        }
        rxLen = 0;
    } else if (c == 8 || c == 127) { if (rxLen) --rxLen; }
    else if (c < 32 || c > 126) {}
    else if (rxLen < sizeof(rxLine)-1) rxLine[rxLen++] = char(c);
    else rxLen = 0;  // overlong line: drop it
}

// Flash map: stream a "$MAP" dump, then write the finished run once the car has stopped.
// True when flash was written: the CPU stalled ~0.1 s, so the caller restarts its timers.
bool serviceStore(uint32_t now) {
    serviceMapDump();
    return state != RobotState::RUN_ROUTE && !mapDump.active && serviceMapSave(now, true);
}

#ifndef STATIC_ROUTE_HOST_TEST
#include "navigation/board_pins.h"
uint8_t mpu = 0;
#include "navigation/encoder_imu.h"
volatile bool armed = false, tripped = false, tickSeen = false;
volatile uint32_t guardAt = 0;
bool pwmWritten = false;
int lastMotorSign[2]{};
uint32_t lastPollAt = 0;
extern "C" void HAL_SYSTICK_Callback(void) {
    tickSeen = true;
    if (armed && HAL_GetTick()-guardAt > CONTROL_TIMEOUT_MS) {
        GPIOB->BRR = 1U; // TB6612 STBY on PB0; works even if loop is stuck in I2C.
        armed = false;
        tripped = true;
    }
}
void cutDrive() {
    GPIOB->BRR = 1U;
    armed = false;
    if (pwmWritten) {
        analogWrite(Pwm[0], 0); analogWrite(Pwm[1], 0);
        pwmWritten = false;
    }
    lastMotorSign[0] = lastMotorSign[1] = 0;
}
void writeMotors(int leftPwm, int rightPwm, uint32_t sampledAt) {
    const int duty[] = {leftPwm, rightPwm};
    if (tripped || (!leftPwm && !rightPwm)) { cutDrive(); return; }
    for (int i=0; i<2; ++i) {
        const int sign = (duty[i] > 0) - (duty[i] < 0);
        if (sign != lastMotorSign[i]) analogWrite(Pwm[i], 0);
        lastMotorSign[i] = sign;
        const bool high1 = duty[i] && ((duty[i] > 0) == (i == 1));
        digitalWrite(In1[i], high1 ? HIGH : LOW);
        digitalWrite(In2[i], duty[i] && !high1 ? HIGH : LOW);
        analogWrite(Pwm[i], abs(duty[i]));
    }
    pwmWritten = true;
    const uint32_t flags = __get_PRIMASK();
    __disable_irq();
    if (HAL_GetTick()-sampledAt > CONTROL_TIMEOUT_MS) tripped = true;
    guardAt = sampledAt; armed = !tripped;
    digitalWrite(PB0, armed ? HIGH : LOW);
    __set_PRIMASK(flags);
}
ImuRead readGyro(float &rawDps) {
    // INT_STATUS then the 14-byte accel/temperature/gyro burst. One trailing
    // byte keeps GYRO_ZOUT_L out of the last-byte position on the STM32F1.
    uint8_t data[16]{};
    if (!readRegs(Wire, mpu, 0x3a, data, sizeof(data))) return ImuRead::BusError;
    if (!(data[0] & 1U)) return ImuRead::NotReady;
    const uint16_t word = (uint16_t(data[13]) << 8) | data[14];
    rawDps = int16_t(word)/131.0f;
    // Accelerometer X/Y of the same burst (+-2 g: ACCEL_CONFIG is left at 0): bump detector.
    accelX = int16_t((uint16_t(data[1]) << 8) | data[2])/16384.0f;
    accelY = int16_t((uint16_t(data[3]) << 8) | data[4])/16384.0f;
    return ImuRead::NewSample;
}
void lowOutput(uint32_t pin) { digitalWrite(pin, LOW); pinMode(pin, OUTPUT); }
void beginHardware() {
    lowOutput(PB0);
    digitalWrite(PC13, HIGH); pinMode(PC13, OUTPUT);
    pinMode(SwitchPin, INPUT_PULLUP);
    delay(5);
    if (digitalRead(SwitchPin) == LOW) calArmed = 2;  // SW1 held at power-on: next SW1 = circle test
    analogWriteResolution(8);
    for (unsigned i=0; i<2; ++i) {
        lowOutput(In1[i]); lowOutput(In2[i]); lowOutput(Pwm[i]); analogWrite(Pwm[i], 0);
    }
    for (uint32_t pin : Shut) lowOutput(pin);
    // USART1 PA9/PA10: USB-UART adapter (115200) or a Bluetooth module (HC-05, BLE HM-10/BT05...).
    // Starts at STATIC_ROUTE_BAUD; serviceCommands switches rate if the module runs at another one.
    Serial.setRx(PA10); Serial.setTx(PA9); Serial.begin(STATIC_ROUTE_BAUD, SERIAL_8N1);
    tx.push("#HELLO,STATIC_ROUTE,2\r\n");
    Wire.setSDA(PB7); Wire.setSCL(PB6); Wire.begin(); Wire.setClock(100000);
    if (!initEncoders()) { fault("ENCODER_INIT", millis()); return; }
    if (!(TIM4->CR1 & TIM_CR1_CEN) ||
        (TIM4->CCER & (TIM_CCER_CC3E|TIM_CCER_CC4E)) != (TIM_CCER_CC3E|TIM_CCER_CC4E)) {
        fault("PWM_TIMER_INIT", millis()); return;
    }
    // Enable the data-ready status bit; no external interrupt or extra PCB pin.
    if (!initImu() || !writeReg(Wire, mpu, 0x38, 1)) { fault("MPU_INIT", millis()); return; }
#ifndef STATIC_ROUTE_NO_RANGE
    if (!RangeSensors::begin()) {
        char line[40];
        snprintf(line, sizeof(line), "#RANGE_READY_MASK,%u\r\n", unsigned(RangeSensors::readyMask()));
        tx.push(line);
        fault("RANGE_INIT", millis()); return;
    }
#endif
    previousCount[0] = uint16_t(TIM3->CNT); previousCount[1] = uint16_t(TIM2->CNT);
    stateAt = lastGoodAt = lastPollAt = millis();
    tx.push("#CALIBRATING_GYRO\r\n");
}
uint32_t rebootAt = 0;
// Auto-baud: a Bluetooth module set to another rate (BLE HC-05/BT05/HM-10 ship at 9600) gives
// only junk. Junk keeps arriving because the web tool polls $SENSORS every 0.5 s, so once
// AutoBaudJunk non-printable bytes came in over AutoBaudMs without one understood command, try
// the next common rate. Time based: at a slow rate a fast sender yields only ~1 junk byte per
// line. The first understood command locks the rate; never switched while the car is running.
constexpr uint32_t BaudRates[] = {STATIC_ROUTE_BAUD, 115200, 9600, 38400, 57600, 19200};
constexpr unsigned AutoBaudJunk = 3;
constexpr uint32_t AutoBaudMs = 1000;
unsigned baudIndex = 0;
void nextBaud() {
    do baudIndex = (baudIndex+1) % (sizeof(BaudRates)/sizeof(BaudRates[0]));
    while (baudIndex && BaudRates[baudIndex] == STATIC_ROUTE_BAUD);
    Serial.end();
    Serial.begin(BaudRates[baudIndex], SERIAL_8N1);
    rxJunk = rxLen = 0;
    char line[24];
    snprintf(line, sizeof(line), "#BAUD,%lu\r\n", (unsigned long)BaudRates[baudIndex]);
    tx.push(line);
}
// Bounded per loop: at most 24 received bytes, so a flood cannot stall the control loop.
void serviceCommands(uint32_t now) {
    for (int n = 0; n < 24 && Serial.available() > 0; ++n) rxByte(Serial.read(), now);
    if (!rxUnderstood && rxJunk >= AutoBaudJunk && now-rxJunkAt >= AutoBaudMs &&
        state != RobotState::RUN_ROUTE) nextBaud();
    if (rebootRequested && state != RobotState::RUN_ROUTE) {
        if (!rebootAt) { rebootAt = now; cutDrive(); }
        if (now-rebootAt > 150) NVIC_SystemReset();  // let the #ACK leave first
    }
}
void service() {
    uint32_t now = millis();
    if (tripped) fault("CONTROL_TIMEOUT", now);
    serviceCommands(now);
#ifndef STATIC_ROUTE_NO_RANGE
    RangeSensors::poll(now);  // one bounded I2C step on the sensor bus
#endif
    serviceUi(digitalRead(SwitchPin)==LOW, now, uint16_t(TIM3->CNT), uint16_t(TIM2->CNT));
    if (serviceStore(now)) {  // no IMU samples were read during the flash stall
        now = millis();
        lastGoodAt = lastControlAt = lastPollAt = now;
    }
    if (state != RobotState::FAULT && now-lastPollAt >= POLL_MS) {
        lastPollAt = now;
        float rate = 0;
        const ImuRead result = readGyro(rate);
        now = millis();
        if (tripped) fault("CONTROL_TIMEOUT", now);
        const uint32_t startedUs = micros();
        control(now, uint16_t(TIM3->CNT), uint16_t(TIM2->CNT), result, rate, tickSeen);
        const uint32_t tookUs = micros()-startedUs;
        if (state == RobotState::RUN_ROUTE && tookUs > maxControlUs) maxControlUs = tookUs;
    }
    digitalWrite(PC13, ledOn(millis()) ? LOW : HIGH);
    // Byte budget for a slow link ($LINK,BLE): refilled 1 byte per ms at 1000 B/s, small bursts only.
    static uint32_t txBudget = 0, txBudgetAt = 0;
    if (txRate) {
        const uint32_t t = millis(), ms = t-txBudgetAt;
        if (ms) { txBudget += ms*txRate/1000; txBudgetAt = t; }
        if (txBudget > 64) txBudget = 64;
    }
    const int room = Serial.availableForWrite();
    if (room > 0 && tx.count && (!txRate || txBudget)) {
        unsigned n = tx.contiguous();
        if (n > unsigned(room)) n = unsigned(room);
        if (n > 32) n = 32;
        if (txRate && n > txBudget) n = txBudget;
        const unsigned sent = Serial.write((const uint8_t*)tx.data + tx.head, n);
        tx.consume(sent);
        if (txRate) txBudget -= sent;
    }
}
#endif
} // namespace StaticRoute

#ifndef STATIC_ROUTE_HOST_TEST
void setup() { StaticRoute::beginHardware(); }
void loop() { StaticRoute::service(); }
#endif
