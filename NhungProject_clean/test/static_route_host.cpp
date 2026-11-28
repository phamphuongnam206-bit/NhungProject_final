// g++ -std=c++17 -Iinclude -Isrc -O2 test/static_route_host.cpp -o route-test
// Ideal host simulation: wheels follow the setpoint, VL53L0X readings are ray-cast
// from the estimated pose against the MAP boxes. No PWM/friction/real-position claim.
#define STATIC_ROUTE_HOST_TEST
#include "../src/test_static_route.cpp"
#include <algorithm>
#include <cassert>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>
using namespace StaticRoute;
namespace StaticRoute {
int driven[2]{};
void cutDrive() { driven[0] = driven[1] = 0; }
void writeMotors(int l, int r, uint32_t) { driven[0] = l; driven[1] = r; }
}

struct Box { float x, y; };
float rayBox(float ox, float oy, float dx, float dy, const Box &b) {
    const float o[2] = {ox, oy}, d[2] = {dx, dy};
    const float lo[2] = {b.x-BoxHalf, b.y-BoxHalf}, hi[2] = {b.x+BoxHalf, b.y+BoxHalf};
    float t0 = 0, t1 = 1.0e9f;
    for (int a = 0; a < 2; ++a) {
        if (fabsf(d[a]) < 1.0e-9f) { if (o[a] < lo[a] || o[a] > hi[a]) return -1; continue; }
        float ta = (lo[a]-o[a])/d[a], tb = (hi[a]-o[a])/d[a];
        if (ta > tb) std::swap(ta, tb);
        t0 = fmaxf(t0, ta); t1 = fminf(t1, tb);
        if (t0 > t1) return -1;
    }
    return t0;
}

// Motor model (motor scenarios): steady CPS for a PWM = inverse of the firmware's
// feedforward table, times a per-motor gain (0.85 = that motor is 15 % weaker).
float cpsFromPwm(unsigned i, int pwm) {
    const float cps[] = {0, 200, 400, 700, 2000};
    const float pwmL[] = {0, 12.5f, 16.5f, 25.5f, 63.5f}, pwmR[] = {0, 15.5f, 20.5f, 29.5f, 67.5f};
    const float *p = i ? pwmR : pwmL, m = fabsf(float(pwm));
    float c = cps[4];
    for (unsigned k=1; k<5; ++k) if (m <= p[k]) { c = cps[k-1] + (cps[k]-cps[k-1])*(m-p[k-1])/(p[k]-p[k-1]); break; }
    return pwm < 0 ? -c : c;
}
struct Rig {
    uint32_t now = 0;
    uint16_t count[2] = {8, 65520};
    float residual[2]{}, actual[2]{};
    std::string log;
    std::vector<Box> world;          // boxes the simulated sensors can see
    bool rangesOn = true;
    float minClear = 1.0e9f;         // robot centre to nearest box edge while running
    float minExtra = 1.0e9f;         // ... to boxes added by the scenario (not the fixed MAP)
    float minFoot = 1.0e9f;          // 130 x 100 mm body to any box (0 = collision)
    float minFootExtra = 1.0e9f;     // body to the scenario's boxes
    // Separate truth (place/drift scenarios): the beams are cast from the TRUE pose, the
    // encoders count with the firmware's CountsPerMm but the wheels really move ds/trueScale,
    // and the gyro reads trueGyro x the true rate. Otherwise truth follows the estimate.
    bool separateTruth = false;
    Pose truth = StartPose;
    float trueScale[2] = {1, 1}, trueGyro = 1;
    float rangeBias[4]{};            // true VL53 offset: the sensor reads this much long (mm)
    int kickTicks = 0;               // > 0: the car is jolted (gyro 8 deg/s, 1 count) for that many ticks
    float floorAt[4]{};
    int stuckMm[4]{};                // > 0: after the START this sensor reports exactly this (log 28/11: 257)
    bool stuckOn = false;              // sensor tilted down: sees the floor this far (0 = never), +-8 mm wobble
    bool jolt = false;               // press() bumps the car like a real hand on SW1
    bool motorModel = false;         // wheels follow the PWM through cpsFromPwm, not the request
    float motorGain[2] = {1, 1};
    int stiction[2] = {0, 0};        // a standing wheel needs at least this |PWM| to start
    int loadPwm[2] = {0, 0};         // floor load: this much PWM only overcomes friction (bench table is unloaded)
    float peakCps[2] = {0, 0};       // fastest measured wheel speed of the run (wheels[i].cps)
    Rig() {
        for (const auto &o : StaticMap::FIXED_OBSTACLES) world.push_back({float(o.x), float(o.y)});
        RangeSensors::begin();
    }
    void flush() {
        while (tx.count) {
            const unsigned n = tx.contiguous();
            log.append(tx.data+tx.head, n); tx.consume(n);
        }
    }
    void injectRanges() {
        for (unsigned i = 0; i < RangeSensors::Count; ++i) {
            if (((now/10) + i) % 3) continue;  // ~33 Hz per sensor, staggered
            float ox, oy, dx, dy;
            beamFrom(truth, i, ox, oy, dx, dy);
            float best = 1.0e9f;
            for (const Box &b : world) {
                const float t = rayBox(ox, oy, dx, dy, b);
                if (t >= 0) best = fminf(best, t);
            }
            if (floorAt[i] > 0)  // the cone reaches the floor: the nearer of floor and box
                best = fminf(best, floorAt[i] + 8.0f*::sinf(0.0013f*float(now) + 1.7f*float(i)));
            if (best < 1.0e9f) best += rangeBias[i];
            if (stuckOn && stuckMm[i] && best > stuckMm[i]) best = float(stuckMm[i]);
            const uint16_t mm = best <= RangeSensors::MaxUsefulMm ? uint16_t(lroundf(fmaxf(best, 1)))
                                                                   : RangeSensors::NoTarget;
            RangeSensors::inject(i, mm, now);
        }
    }
    void tick(bool down=false, bool freezeYaw=false, int lockedWheel=-1, bool reversed=false) {
        constexpr float dt = 0.010f;
        now += 10;
        for (int i=0; i<2; ++i) {
            float demand = request.v+(i ? 0.5f : -0.5f)*Track*request.w;
            const int loaded = driven[i] > 0 ? std::max(0, driven[i]-loadPwm[i]) : std::min(0, driven[i]+loadPwm[i]);
            if (motorModel) demand = motorGain[i]*cpsFromPwm(i, loaded)/CountsPerMm[i];
            if (motorModel && fabsf(actual[i]) < 5 && abs(driven[i]) < stiction[i]) demand = 0;  // stuck
            if (!driven[i] || lockedWheel==i) demand = 0;
            actual[i] += (demand-actual[i])*0.25f;
            residual[i] += actual[i]*dt*CountsPerMm[i];
            const int ticks = lroundf(residual[i]); residual[i] -= ticks;
            count[i] += (reversed && i==0 ? -1 : 1)*EncoderSign[i]*ticks;
            peakCps[i] = fmaxf(peakCps[i], fabsf(wheels[i].cps));
        }
        const float vl = actual[0]/trueScale[0], vr = actual[1]/trueScale[1];
        const float tw = (vr-vl)/Track, tv = 0.5f*(vl+vr);
        truth.x += tv*dt*::cosf(truth.h+tw*dt*0.5f); truth.y += tv*dt*::sinf(truth.h+tw*dt*0.5f);
        truth.h = wrap(truth.h+tw*dt);
        const float raw = 0.65f + (freezeYaw ? 0 : trueGyro*tw/Rad) + (kickTicks ? 8.0f : 0.0f);
        if (kickTicks) { --kickTicks; count[0] += EncoderSign[0]; }  // hand bump: SW1 press
        if (rangesOn) injectRanges();
        serviceUi(down, now, count[0], count[1]);
        control(now, count[0], count[1], ImuRead::NewSample, raw, true);
        serviceStore(now);
        if (!separateTruth) truth = pose;  // ideal rig: the estimate IS the truth
        assert(abs(driven[0]) <= RoutePwmMax && abs(driven[1]) <= RoutePwmMax);
        if (state != RobotState::RUN_ROUTE) assert(!driven[0] && !driven[1]);
        if (state == RobotState::RUN_ROUTE)
            for (size_t i = 0; i < world.size(); ++i) {
                const float c = boxDistance(truth.x, truth.y, world[i].x, world[i].y, BoxHalf);
                const float f = footprintGap(truth.x, truth.y, ::cosf(truth.h), ::sinf(truth.h),
                                             world[i].x, world[i].y, BoxHalf, BoxHalf);
                minClear = fminf(minClear, c); minFoot = fminf(minFoot, f);
                if (i >= size_t(StaticMap::FIXED_COUNT)) { minExtra = fminf(minExtra, c); minFootExtra = fminf(minFootExtra, f); }
            }
        flush();
    }
    void ready() {
        previousCount[0]=count[0]; previousCount[1]=count[1];
        for (int i=0; i<220; ++i) tick(true);  // held through boot
        assert(state==RobotState::WAIT_START && runNumber==0 && fabsf(gyroBias-0.65f)<0.001f);
    }
    void press() {
        if (jolt) kickTicks = 5;     // pressing SW1 by hand bumps the car (~0.4 deg, 5 counts)
        for (int i=0; i<6; ++i) tick(false);
        tick(true); tick(false); tick(true);    // contact bounce
        for (int i=0; i<4; ++i) tick(true);
    }
    void start() {
        press();
        assert(state==RobotState::RUN_ROUTE && target==1);
        if (!separateTruth) {  // beams cast from the nominal START: the fit must not move it
            if (fabsf(pose.x-START_X)>1 || fabsf(pose.y-START_Y)>1 || fabsf(pose.h-StartPose.h)>0.3f*Rad)
                std::cerr << "start fit " << pose.x << "," << pose.y << "," << pose.h/Rad << std::endl;
            assert(fabsf(pose.x-START_X)<=1 && fabsf(pose.y-START_Y)<=1 && fabsf(pose.h-StartPose.h)<=0.3f*Rad);
        }
        assert(!encoderTotal[0] && !encoderTotal[1]);
        assert(travelled==0 && !wheels[0].integral && !wheels[1].integral);
        assert(legPhase==LegPhase::TRACK);  // 21.6 deg start error: no pivot, it curves in
    }
    void finish(float minTravel=2800, float maxTravel=3020) {
        float peak = 0;
        for (unsigned i=0; i<9000 && state==RobotState::RUN_ROUTE; ++i) {
            tick(true); // holding the start press may never stop or restart a run
            assert(request.v>=0);
            if (legPhase==LegPhase::TRACK && request.v>0)
                assert(request.v-0.5f*Track*fabsf(request.w)>=-0.001f);  // inner wheel never reverses
            peak = fmaxf(peak, request.v);
        }
        if (state != RobotState::FINISH_BLINK) {
            std::cerr << "node " << target << " " << stopReason << " at s=" << station << '\n';
            for (size_t p = 0; (p = log.find('#', p)) != std::string::npos; ++p)
                if (log.compare(p, 9, "#OBSTACLE")==0 || log.compare(p, 6, "#AVOID")==0)
                    std::cerr << log.substr(p, log.find('\n', p)-p) << '\n';
            for (unsigned i = 0; i < obstacles.count; ++i) {
                const Obstacle &o = obstacles.items[i];
                if (o.kind == 'F') continue;
                float s = -1, lat = 0; path.nearest(o.x, o.y, 0, path.length, s, lat);
                std::cerr << "  obstacle[" << i << "] " << o.kind << int(o.id) << " (" << o.x << "," << o.y
                          << ") s=" << s << " lat=" << lat << " conf=" << o.confirmed << " plan=" << o.planned
                          << " frozen=" << o.frozen << " samples=" << int(o.samples) << '\n';
            }
            for (const auto &a : avoid)
                std::cerr << "  avoid active=" << a.active << " obstacle=" << int(a.obstacle) << " offset="
                          << a.offset << " s=" << a.s0 << ".." << a.s3 << '\n';
        }
        assert(state==RobotState::FINISH_BLINK && peak>=0.95f*CruiseCps/MaxCountsPerMm && goalError()<=POSITION_TOL_MM);
        if (travelled<minTravel || travelled>maxTravel) std::cerr << "travelled " << travelled << '\n';
        assert(travelled>minTravel && travelled<maxTravel && target==4);
        assert(!driven[0] && !driven[1] && std::string(stopReason)=="GOAL_REACHED");
        if (has("#HIT,")) std::cerr << log.substr(log.find("#HIT,"), 120) << '\n';
        assert(!has("#HIT,") && mapRec.hitCount==0);  // a clean run reports no collision
        // LED stays solid for FinishHoldMs after the goal, then WAIT_START blinks again.
        for (unsigned t=0; t<FinishHoldMs; t+=10) assert(ledOn(now+t));
    }
    void checkFault(const char *reason) {
        if (state!=RobotState::FAULT || std::string(stopReason)!=reason)
            std::cerr << "expected " << reason << " got " << stopReason << '\n';
        assert(state==RobotState::FAULT && std::string(stopReason)==reason);
        assert(!request.v && !request.w && !driven[0] && !driven[1]);
        press(); assert(state==RobotState::FAULT);
        assert(log.find(std::string("#STOP_REASON,")+reason)!=std::string::npos);
    }
    bool has(const std::string &text) const { return log.find(text)!=std::string::npos; }
    // Last "#BEAM_FIT,i,n,mean,rms" in the log: n and mean.
    bool beamFit(unsigned i, unsigned &n, float &mean) const {
        const size_t p = log.rfind("#BEAM_FIT," + std::to_string(i) + ",");
        if (p == std::string::npos) return false;
        unsigned idx = 0; float rms = 0;
        return sscanf(log.c_str()+p, "#BEAM_FIT,%u,%u,%f,%f", &idx, &n, &mean, &rms) == 4;
    }
};

// The filleted reference itself must clear every fixed box, the forbidden zone and the
// random candidate spots (exactly one of them appears, so the route must clear all 4).
void checkPathClearance() {
    Path p; p.build();
    ObstacleMap none;
    float worst = 1.0e9f, worstS = 0;
    for (float s = 0; s <= p.length; s += 2) {
        const PathPoint q = p.at(s);
        const float c = none.clearance(q.x, q.y, q.h);  // full footprint along the path
        if (c < worst) { worst = c; worstS = s; }
    }
    std::cout << "path " << p.length << " mm, " << p.count << " segments, min body gap "
              << worst << " mm at s=" << worstS << '\n';
    assert(p.count==7 && worst>=FootMarginMm);
    // Footprint gap sanity: side-on 20 mm, overlapping 0, corner-on diagonal.
    assert(fabsf(footprintGap(0, 0, 1, 0, 0, BodyHalfWidth+BoxHalf+20, BoxHalf, BoxHalf)-20)<0.01f);
    assert(footprintGap(0, 0, 1, 0, BodyHalfLength+BoxHalf-1, 0, BoxHalf, BoxHalf)==0);
    const float r = sqrtf(2.0f)/2;  // car at 45 deg: its front corner reaches 81.3 mm along x
    assert(fabsf(footprintGap(0, 0, r, r, 81.317f+BoxHalf+10, 0, BoxHalf, BoxHalf)-10)<0.05f);
    // Exact shifted geometry: an offset d toward the centre of a radius-R arc has radius R-d.
    assert(fabsf(shiftedCurv(-1/150.0f, {-75, 0, 0}) - (-1/75.0f)) < 1e-6f);
    assert(fabsf(shiftedCurv(0, {0, 1, 0})) < 1e-9f && fabsf(shiftedCurv(0, {10, 0, 0.01f})-0.01f) < 1e-7f);
    for (int i=1; i<ROUTE_COUNT; ++i) assert(p.nodeS[i]>p.nodeS[i-1]);
    // Segments join without gaps or heading jumps.
    for (unsigned i=1; i<p.count; ++i) {
        const PathPoint e = Path::eval(p.seg[i-1], p.seg[i-1].len);
        assert(hypotf(e.x-p.seg[i].x0, e.y-p.seg[i].y0)<0.5f && fabsf(wrap(e.h-p.seg[i].h0))<0.002f);
    }
    const PathPoint end = p.at(p.length);
    assert(hypotf(end.x-GOAL_X, end.y-GOAL_Y)<0.5f);
}

int main(int argc, char **argv) {
    const std::string scenario = argc>1 ? argv[1] : "route";
    Rig rig;
    if (scenario=="clearance") { checkPathClearance(); std::cout << "PASS " << scenario << '\n'; return 0; }
    if (scenario=="wrap") rig.now=stateAt=lastGoodAt=UINT32_MAX-2400;
    if (scenario=="init-bias" || scenario=="init-systick") {
        for (uint32_t i=10; i<=12010 && state!=RobotState::FAULT; i+=10) {
            control(i,0,0,ImuRead::NewSample,scenario=="init-bias"?12:0,false);
        }
        rig.checkFault(scenario=="init-bias" ? "GYRO_NOT_STILL" : "SYSTICK_GUARD");
    } else if (scenario=="commands") {
        // Web tool / Bluetooth protocol: parameters, refusals, remote start and stop.
        auto cmd = [&](const char *s) { char b[64]; snprintf(b, sizeof(b), "%s", s); handleCommand(b); rig.flush(); };
        auto num = [](float v) { return std::string(Number(v).text); };
        assert(num(400)=="400" && num(0.027f)=="0.027" && num(2.8e-4f)=="0.00028" && num(-12.5f)=="-12.5"
               && num(0)=="0" && num(1200)=="1200" && num(0.5e-4f)=="0.00005");
        float pv = 0;
        assert(parseNumber("-12.5", pv) && pv==-12.5f && parseNumber("2.8e-4", pv) && fabsf(pv-2.8e-4f)<1e-9f);
        assert(parseNumber("400", pv) && pv==400 && parseNumber("0.027", pv) && fabsf(pv-0.027f)<1e-7f);
        assert(!parseNumber("abc", pv) && !parseNumber("1.2.3", pv) && !parseNumber("", pv) && !parseNumber("5e", pv));
        rig.ready();
        cmd("$GET");
        size_t params = 0;
        for (size_t p = 0; (p = rig.log.find("#PARAM,", p)) != std::string::npos; ++p) ++params;
        assert(params==TuneCount && rig.has("#PARAM,LATERAL_GAIN,0.00028,0.00005,0.001") && rig.has("#STATE,WAIT_START"));
        cmd("$set,CRUISE_CPS,500"); assert(CruiseCps==500 && rig.has("#PARAM,CRUISE_CPS,500,200,700"));
        cmd("$SET,CRUISE_CPS,900"); assert(CruiseCps==500 && rig.has("#ERR,RANGE"));
        cmd("$SET,CRUISE_CPS,abc"); assert(CruiseCps==500);
        cmd("$SET,NOPE,1"); assert(rig.has("#ERR,UNKNOWN_PARAM"));
        cmd("$SET,SAFE_MARGIN,30"); assert(ClearMm==80 && PassMm==140);
        cmd("$DEFAULTS"); assert(ClearMm==BodyHalfWidth+StaticMap::SAFE_MARGIN && CruiseCps==DefaultTuning.cruiseCps);
        cmd("$STOP"); assert(rig.has("#ERR,STATE"));
        cmd("$MAP"); assert(rig.has("#MAP_EMPTY"));   // nothing stored yet
        cmd("$RANGE"); assert(rig.has("#RANGE,"));
        cmd("$SET,RANGE_OFS_2,23"); assert(tune.rangeOfs2==23 && rig.has("#PARAM,RANGE_OFS_2,23,-60,60"));
        cmd("$SET,RANGE_OFS_2,61"); assert(tune.rangeOfs2==23 && fabsf(rangeMm(2, 100)-77)<1e-4f);
        cmd("$DEFAULTS"); assert(tune.rangeOfs2==0);
        cmd("FOO"); assert(rig.has("#ERR,UNKNOWN_COMMAND"));
        { const size_t at = rig.log.size(); cmd("map"); assert(rig.log.find("#MAP_EMPTY", at)!=std::string::npos); }
        { const size_t at = rig.log.size(); cmd(" ping"); assert(rig.log.find("#PONG,", at)!=std::string::npos); }
        { const size_t at = rig.log.size(); cmd("set,cruise_cps,450"); assert(CruiseCps==450 && rig.log.find("#PARAM,CRUISE_CPS,450", at)!=std::string::npos); }
        { cmd("cal,start"); assert(cal.active); cmd("cal,stop"); assert(!cal.active && rig.has("#CAL_DONE,")); cmd("$DEFAULTS"); }
        {   // typed in a terminal with corrections: "cal,st\" <BS> "art", "ca"<DEL>"al,stop"
            const char *typed = "cal,stx\b" "art\r";  // -> "cal,start"
            for (const char *p = typed; *p; ++p) rxByte(*p, rig.now);
            rig.flush(); assert(cal.active);
            for (const char *p = "cax\x7fl,s\x01top\n"; *p; ++p) rxByte(*p, rig.now);
            rig.flush(); assert(!cal.active);
        }
        {   // BLE pacing: slower run log and a byte budget, back to UART pace on request
            cmd("link,ble"); assert(logMs == BleLogMs && txRate == BleBytesPerSec && rig.has("#ACK,LINK_BLE"));
            cmd("$LINK,UART"); assert(logMs == LOG_MS && txRate == 0 && rig.has("#ACK,LINK_UART"));
            const size_t at = rig.log.size(); cmd("$LINK,X"); assert(rig.log.find("#ERR,FORMAT", at) != std::string::npos);
        }
        {   // auto-baud bookkeeping: a mistyped command is not junk, wrong-baud bytes are,
            // an understood command clears them and locks the rate
            rxJunk = 0; rxUnderstood = false;
            for (const char *p = "pign\n"; *p; ++p) rxByte(*p, rig.now);
            rig.flush(); assert(rxJunk == 0 && !rxUnderstood && rig.has("#ERR,UNKNOWN_COMMAND"));
            const int junk[] = {0x00, 0xf8, 0x80, 0xe0};
            for (int c : junk) rxByte(c, rig.now + 5);
            assert(rxJunk == 4 && rxJunkAt == rig.now + 5);
            rxByte('\n', rig.now);  // junk line cleared from the buffer, nothing understood
            for (const char *p = "$PING\n"; *p; ++p) rxByte(*p, rig.now);
            rig.flush(); assert(rxJunk == 0 && rxUnderstood);
        }
        {   // hand turn too fast while waiting: warning, no fault
            cmd("cal,start");
            for (int i=0; i<3; ++i) { rig.now += 10; control(rig.now, rig.count[0], rig.count[1], ImuRead::NewSample, 300, true); rig.flush(); }
            assert(state==RobotState::WAIT_START && rig.has("#ERR,GYRO_TOO_FAST"));
            cmd("cal,stop"); rig.tick(false); assert(state==RobotState::WAIT_START);
        }
        { const size_t at = rig.log.size(); cmd("#"); assert(rig.log.find("#ERR,FORMAT", at)!=std::string::npos); }
        cmd("$XYZ"); assert(rig.has("#ERR,UNKNOWN_COMMAND"));
        cmd("$START"); assert(rig.has("#ACK,START"));
        rig.tick(false); assert(state==RobotState::RUN_ROUTE);
        assert(rig.log.find("#PARAM,CRUISE_CPS,", rig.log.find("#ROUTE_STARTED"))!=std::string::npos);
        cmd("$SET,CRUISE_CPS,300"); assert(rig.has("#ERR,BUSY") && CruiseCps==DefaultTuning.cruiseCps);
        cmd("$CAL,START"); assert(!cal.active);  // refused while the route runs
        cmd("$REBOOT"); assert(!rebootRequested);
        { const size_t before = rig.log.size(); cmd("$RANGE"); cmd("$MAP");
          assert(rig.log.find("#ERR,BUSY", before)!=std::string::npos && rig.log.find("#RANGE,", before)==std::string::npos); }
        for (int i=0; i<30; ++i) rig.tick(false);
        cmd("$STOP"); assert(rig.has("#ACK,STOP"));
        rig.tick(false);
        assert(state==RobotState::WAIT_START && rig.has("#STOP_REASON,REMOTE_STOP") && !driven[0] && !driven[1]);
        cmd("$START"); assert(rig.has("#ERR,SAVING"));  // the stopped run is written to flash first
        for (int i=0; i<70; ++i) rig.tick(false);
        assert(rig.has("#MAP_SAVED,") && !mapSavePending && storedMapValid() && state==RobotState::WAIT_START);
        cmd("$PING"); assert(rig.has("#PONG,WAIT_START"));
        // Hand calibration: push 1000 mm, the encoders count, motors stay off.
        cmd("$CAL,STOP"); assert(rig.has("#ERR,STATE"));
        for (int i=0; i<60; ++i) rig.tick(false);  // let the stopped car finish coasting
        cmd("$CAL,START"); assert(rig.has("#ACK,CAL_START") && cal.active);
        rig.count[0] += EncoderSign[0]*4500; rig.count[1] += EncoderSign[1]*4510;
        for (int i=0; i<15; ++i) rig.tick(false);
        assert(rig.has("#CAL,") && !driven[0] && !driven[1] && state==RobotState::WAIT_START);
        cmd("$CAL,STOP");
        assert(!cal.active && rig.log.find(",4500,4510,", rig.log.find("#CAL_DONE,"))!=std::string::npos);
        cmd("$CAL,XYZ"); assert(rig.has("#ERR,FORMAT"));
        cmd("$REBOOT"); assert(rebootRequested && rig.has("#ACK,REBOOT"));
        RangeSensors::inject(0, 100, 0);  // a sample taken exactly at millis()==0 is valid
        assert(RangeSensors::fresh(0, 50) && !RangeSensors::fresh(0, 101));
    } else if (scenario=="obstacle-map") {
        ObstacleMap m;
        auto box = [&](float x, float y, uint32_t t) {
            Obstacle *c = nullptr;
            for (int k = 0; k < 3; ++k) {  // three hits confirm it
                const Obstacle seen = m.classify(x, y-BoxHalf, 0, 1, t);
                if (Obstacle *o = m.note(seen, x, y-BoxHalf, t)) c = o;
            }
            return c;
        };
        // Far outside the MAP so no hit snaps to a fixed or candidate box.
        for (unsigned i = 0; i < MaxObstacles; ++i) assert(box(3000.0f+200*(i%8), 3000.0f+250*(i/8), 1000));
        assert(!m.overflow && m.count==MaxObstacles);
        assert(!box(5000, 5000, 1500) && m.overflow);   // all recent and confirmed: must report full
        m.overflow = false;
        assert(box(5000, 5000, 1000+ForgetMs+1) && !m.overflow);  // stale entries are recycled
        assert(m.classify(50, 150-BoxHalf, 0, 1, 0).kind=='F' && !m.note(m.classify(50, 100, 0, 1, 0), 50, 100, 0));
    } else if (scenario=="map") {
        // Full run -> record saved to (emulated) flash after the stop -> "$MAP" dump.
        rig.ready(); rig.start(); rig.finish();
        assert(mapSavePending && !rig.has("#MAP_SAVED"));
        for (int i=0; i<70; ++i) rig.tick(true);
        assert(rig.has("#MAP_SAVED,") && rig.has(",OK") && storedMapValid());
        const MapRecord &m = *storedMap();
        assert(m.runNumber==1 && m.points>=40 && m.points<=MaxMapPoints && std::string(m.reason)=="GOAL_REACHED");
        assert(m.paramCount==TuneCount && fabsf(m.goalError-goalError())<0.01f && m.beams[1].n>=10);
        assert(m.hitCount==0 && m.warned==0 && m.interval*(m.points-1) <= m.totalMs && m.totalMs < m.interval*(m.points+1));
        const MapPoint &last = m.pts[m.points-1];
        assert(abs(last.x-int(GOAL_X))<30 && abs(last.y-int(GOAL_Y))<40);
        // Wheel data per point: mid-run both wheels driven forward near their targets, on a leg.
        const MapPoint &mid = m.pts[m.points/2];
        assert(mid.pwm[0]>0 && mid.pwm[1]>0 && mid.tgt[0]>0 && mid.tgt[1]>0 && (mid.where>>4)>=1 && (mid.where>>4)<=4);
        assert(fabsf(float(mid.cps[0]-mid.tgt[0]))<0.25f*float(mid.tgt[0]) && abs(int(mid.cross))<20);
        const size_t from = rig.log.size();
        char b[16]; snprintf(b, sizeof(b), "$MAP"); handleCommand(b);
        for (int i=0; i<400 && mapDump.active; ++i) rig.tick(false);
        const std::string dump = rig.log.substr(from);
        size_t pts = 0;
        for (size_t p = 0; (p = dump.find("#MAP_PT,", p)) != std::string::npos; ++p) ++pts;
        assert(!mapDump.active && dump.find("#MAP_BEGIN,1,")!=std::string::npos && pts==m.points);
        assert(dump.find("#MAP_PARAM,RANGE_OFS_3,0")!=std::string::npos && dump.find("#MAP_RESULT,GOAL_REACHED,")!=std::string::npos);
        assert(dump.find("#BEAM_FIT,3,")!=std::string::npos && dump.find("#MAP_END,1")!=std::string::npos && !tx.droppedEvents);
        assert(dump.find("#MAP_ACCEL,0")!=std::string::npos && dump.find("#MAP_HIT")==std::string::npos && dump.find("#MAP_WARN")==std::string::npos);
        {   // v2 point line: 17 fields after the tag (t,x,y,yaw,4 ranges,6 wheel values,cross,phase,node)
            const size_t a = dump.find("#MAP_PT,"), e = dump.find('\n', a);
            const std::string ptLine = dump.substr(a, e-a);
            assert(std::count(ptLine.begin(), ptLine.end(), ',')==17);
        }
        std::cout << m.points << " points every " << m.interval << " ms, " << sizeof(MapRecord) << " B record, "
                  << dump.size() << " B dump\n";
        if (argc>2) { std::ofstream out(argv[2], std::ios::binary); out << dump; assert(out.good()); }
        if (argc>3) {  // raw flash image: checks tools/read_map_stlink.py against this dump
            std::ofstream out(argv[3], std::ios::binary);
            out.write(reinterpret_cast<const char*>(hostFlash), sizeof(hostFlash)); assert(out.good());
        }
        // Corrupt one byte: the check value rejects it.
        hostFlash[100] ^= 1; assert(!storedMapValid()); hostFlash[100] ^= 1; assert(storedMapValid());
    } else if (scenario=="range-ofs" || scenario=="range-ofs-raw") {
        // Sensor 2 (J10) reads 23 mm long. Uncompensated (position fixes off so they cannot hide
        // it) #BEAM_FIT shows ~23 mm on that sensor only; with RANGE_OFS_2 = 23 it is ~0.
        rig.rangeBias[2] = 23;
        if (scenario=="range-ofs") tune.rangeOfs2 = 23;
        else { tune.rangeFix = 0; tune.startFix = 0; }
        rig.ready(); rig.start(); rig.finish();
        for (unsigned i = 0; i < 4; ++i) {
            unsigned n = 0; float mean = 0;
            assert(rig.beamFit(i, n, mean));
            std::cout << "sensor " << i << ": " << n << " beams, mean " << mean << " mm\n";
            if (n < 10) continue;
            if (i==2 && scenario=="range-ofs-raw") assert(mean>18 && mean<28);
            else assert(fabsf(mean)<3);
        }
        unsigned n2 = 0; float m2 = 0; assert(rig.beamFit(2, n2, m2) && n2>=10);
    } else if (scenario=="stuck-257") {
        // Map 28/11: J10 gave -1 at START (no floor learned), then exactly 257 mm on the move ->
        // a phantom box, NO_AVOID_PATH on leg N2->N3. Identical repeats must be dropped.
        rig.stuckMm[2] = 257;
        rig.ready(); rig.start(); rig.stuckOn = true;
        rig.finish(2800, 3020);
        assert(!rig.has("#OBSTACLE,0,UNKNOWN") && !rig.has("#AVOID"));
        std::cout << "stuck 257 mm on J10 ignored, goal " << goalError() << " mm\n";
    } else if (scenario=="floor-off") {
        // Same floor, filter off (FLOOR_MAX_MM = 0): the floor turns into phantom obstacles.
        const float f[4] = {150, 152, 195, 268};
        for (int i = 0; i < 4; ++i) rig.floorAt[i] = f[i];
        tune.floorMaxMm = 0;
        rig.ready(); rig.start();
        for (int i=0; i<9000 && state==RobotState::RUN_ROUTE; ++i) rig.tick(true);
        std::cout << "filter off: " << stopReason << (rig.has("#OBSTACLE,0,UNKNOWN") ? ", phantom obstacles" : "") << '\n';
        assert(rig.has("#OBSTACLE,0,UNKNOWN") && std::string(stopReason)!="GOAL_REACHED");
    } else if (scenario=="floor" || scenario=="floor-late") {
        // The real car (2026-11-28): all four VL53 see the floor at ~150/150/190/270 mm.
        // Floor echoes must not become obstacles; a real box nearer than the floor still stops it.
        const float f[4] = {150, 152, 195, 268};
        for (int i = 0; i < 4; ++i) rig.floorAt[i] = f[i];
        rig.jolt = true;  // real log 28/11: the SW1 bump used to wipe the START averages (#FLOOR,0,0,0,0)
        rig.ready(); rig.start();
        for (int i = 0; i < 4; ++i)
            if (fabsf(floorMm[i]-f[i])>12) { std::cerr << "floor " << i << " learned " << floorMm[i] << '\n'; assert(false); }
        assert(rig.has("#FLOOR,"));
        if (scenario=="floor") {
            rig.finish(2800, 3020);
            assert(!rig.has("#OBSTACLE,0,UNKNOWN") && !rig.has("#AVOID"));
            std::cout << "floor echoes ignored, goal error " << goalError() << " mm, body gap " << rig.minFoot << " mm\n";
        } else {
            for (int i=0; i<9000 && station<1500; ++i) rig.tick(false);
            assert(state==RobotState::RUN_ROUTE);
            rig.world.push_back({pose.x+230*::cosf(pose.h), pose.y+230*::sinf(pose.h)});
            for (int i=0; i<300 && state==RobotState::RUN_ROUTE; ++i) rig.tick(false);
            for (int i=0; i<60; ++i) rig.tick(false);
            std::cout << "stop " << stopReason << ", clearance to box " << rig.minExtra << " mm\n";
            const std::string why = stopReason;
            assert(why=="OBSTACLE_TOO_CLOSE" || why=="OBSTACLE_STOP" || why=="NO_AVOID_PATH");
            assert(rig.minExtra>BodyHalfLength);
            rig.checkFault(stopReason);
        }
    } else if (scenario=="stall-ignored") {
        // STALL_STOP = 0: a locked left wheel no longer stops the car with WHEEL_L_STALL_DIR.
        tune.stallStop = 0;
        rig.ready(); rig.start();
        for (int i=0; i<140 && state==RobotState::RUN_ROUTE; ++i) rig.tick(false,false,0);
        assert(std::string(stopReason).find("STALL")==std::string::npos);
        std::cout << "locked left wheel, 1.4 s: " << stopReason << '\n';
    } else if (scenario=="early-press") {
        // SW1 pressed (and released) while the gyro still calibrates: the run starts the moment
        // calibration ends, no second press.
        previousCount[0]=rig.count[0]; previousCount[1]=rig.count[1];
        for (int i=0; i<20; ++i) rig.tick(false);
        assert(state==RobotState::INITIALIZATION);
        for (int i=0; i<5; ++i) rig.tick(true);
        for (int i=0; i<5; ++i) rig.tick(false);
        assert(state==RobotState::INITIALIZATION && startQueued);
        for (int i=0; i<400 && state!=RobotState::RUN_ROUTE; ++i) rig.tick(false);
        assert(state==RobotState::RUN_ROUTE && runNumber==1 && !startQueued && rig.has("#WAIT_START"));
        for (int i=0; i<9000 && state==RobotState::RUN_ROUTE; ++i) rig.tick(false);
        assert(state==RobotState::FINISH_BLINK && std::string(stopReason)=="GOAL_REACHED");
        for (int i=0; i<500; ++i) rig.tick(false);
        assert(state==RobotState::WAIT_START && runNumber==1);  // no extra run without a new press
        // Stop the 2nd run with SW1, press again at once: it waits for the map save, then runs.
        rig.press(); for (int i=0; i<5; ++i) rig.tick(false);
        assert(state==RobotState::RUN_ROUTE && runNumber==2);
        for (int i=0; i<80; ++i) rig.tick(false);
        rig.press(); for (int i=0; i<3; ++i) rig.tick(false);
        assert(state==RobotState::WAIT_START && mapSavePending && rig.has("#STOP_REASON,MANUAL_SW1"));
        rig.press(); for (int i=0; i<3; ++i) rig.tick(false);
        assert(state==RobotState::WAIT_START && startQueued);   // not lost, not overwriting the save
        for (int i=0; i<80 && state!=RobotState::RUN_ROUTE; ++i) rig.tick(false);
        assert(state==RobotState::RUN_ROUTE && runNumber==3 && storedMap()->runNumber==2);
    } else if (scenario=="auto-start") {
        // Power on, no SW1: the first run starts by itself autoStartMs after WAIT_START, once.
        autoStartMs = 1500;
        rig.ready();
        const uint32_t waitAt = stateAt;
        for (int i=0; i<200 && state==RobotState::WAIT_START; ++i) rig.tick(false);
        assert(state==RobotState::RUN_ROUTE && runNumber==1 && rig.now-waitAt>=1500 && rig.now-waitAt<1600);
        for (int i=0; i<9000 && state==RobotState::RUN_ROUTE; ++i) rig.tick(false);  // nobody touches SW1
        assert(state==RobotState::FINISH_BLINK && std::string(stopReason)=="GOAL_REACHED" && goalError()<=POSITION_TOL_MM);
        for (int i=0; i<500; ++i) rig.tick(false);  // FINISH hold, back to WAIT_START: no second run
        assert(state==RobotState::WAIT_START && runNumber==1);
    } else if (scenario=="uart") {
        const std::string line(100,'s');
        for (int i=0; i<30; ++i) tx.push(line.c_str(),true);
        assert(tx.droppedSamples && tx.count<=TxQueue::Capacity-TxQueue::EventReserve);
        const std::string report(500,'e'); tx.push(report.c_str());
        assert(!tx.droppedEvents); rig.flush();
        assert(rig.log.substr(rig.log.size()-report.size())==report);
    } else {
        int randomId = 0;
        if (scenario.rfind("random",0)==0) {
            randomId = std::stoi(scenario.substr(6));
            for (const auto &o : StaticMap::POSSIBLE_OBSTACLES)
                if (o.id==randomId) rig.world.push_back({float(o.x), float(o.y)});
            assert(rig.world.size()==size_t(StaticMap::FIXED_COUNT)+1);
        }
        // Placement / calibration errors (truth separate from the estimate).
        const bool place = scenario=="place", drift = scenario.rfind("drift",0)==0;
        const bool motor = scenario.rfind("motor",0)==0;
        if (motor) { rig.motorModel = true; rig.motorGain[1] = 0.85f; }
        const bool stuck = scenario.rfind("stiction",0)==0;
        if (stuck) { rig.motorModel = true; rig.stiction[0] = 24; }  // left wheel: PWM 18 still stood (log 28/11)
        // Real floor (log 28/11 13:44): right wheel at PWM 58 still only ~8 CPS of 415 asked.
        // Load eats 30 / 45 PWM, right motor also 15 % weaker: the old caps (PWM 85, I 30) crawl.
        const bool load = scenario=="floor-load";
        if (load) { rig.motorModel = true; rig.loadPwm[0] = 30; rig.loadPwm[1] = 45; rig.motorGain[1] = 0.85f; }
        if (scenario=="motor-nosync") tune.syncGain = 0;
        if (place || drift) rig.separateTruth = true;
        if (place) rig.truth = {StartPose.x+20, StartPose.y-15, StartPose.h+4*Rad};
        if (drift) { rig.trueScale[0] = rig.trueScale[1] = 1.02f; rig.trueGyro = 1.02f; }
        if (scenario=="drift-nofix") tune.rangeFix = 0;
        // Unknown boxes: one partly intruding on the last leg (room to sidestep), one
        // dead centre in the N1->N2 corridor (no 100 mm gap either side: must stop safely).
        if (scenario=="block") rig.world.push_back({1510, 307});
        if (scenario=="block-center" || scenario=="goal-first-phantom") rig.world.push_back({362, 652});
        if (scenario.rfind("goal-first",0)==0) goalFirst = true;
        rig.ready();
        assert(ledOn(stateAt) && !ledOn(stateAt+250) && ledOn(stateAt+500));
        rig.start();
        assert(rig.has("#PATH_SEG,6,"));
        if (scenario=="route" || scenario=="wrap" || randomId) {
            rig.finish();
            std::string firstLog=rig.log;
            size_t pos=0;
            for (unsigned n=0; n<5; ++n) {
                for (const char *e: {"START","END"}) {
                    pos=firstLog.find(std::string("#WAYPOINT_")+e+","+std::to_string(n)+",",pos);
                    assert(pos!=std::string::npos); ++pos;
                }
            }
            assert(firstLog.find("#ROUTE_FINISHED")!=std::string::npos);
            assert(firstLog.find("#DROPPED_SAMPLES,0")!=std::string::npos);
            assert(firstLog.find("#AVOID")==std::string::npos);  // nothing on the route: no detour
            assert(firstLog.find(",STRAIGHT,")==std::string::npos && firstLog.find(",ALIGN,")==std::string::npos);
            std::cout << "min clearance " << rig.minClear << " mm, body gap " << rig.minFoot << " mm";
            assert(rig.minFoot>=FootMarginMm*0.5f);  // tracking error eats at most half the margin
            if (randomId) std::cout << ", random " << randomId << (firstLog.find("#OBSTACLE,"+std::to_string(randomId)
                                     +",RANDOM")!=std::string::npos ? " seen" : " not seen");
            std::cout << '\n';
            assert(rig.minClear>=ClearMm);
            if (argc>2) {
                std::ofstream out(argv[2],std::ios::binary);
                out << "#SOURCE,HOST_SIMULATION\r\n" << firstLog; assert(out.good());
            }
            if (scenario!="wrap" && !randomId) {
                const float error1=goalError(), dist1=travelled;
                const uint32_t time1=rig.now-runAt;
                for (int i=0; i<230; ++i) rig.tick(true);
                assert(state==RobotState::FINISH_BLINK && ledOn(rig.now));  // still solid at 2.3 s
                for (int i=0; i<100; ++i) rig.tick(true);
                assert(state==RobotState::WAIT_START && runNumber==1);
                rig.count[0]+=3100; rig.count[1]-=1300;  // lift and replace between runs
                rig.start(); assert(runNumber==2 && maxCross==0);
                rig.finish(); std::cout << "repeat " << goalError() << " mm goal error, distance " << travelled << " mm\n";
                assert(fabsf(goalError()-error1)<POSITION_TOL_MM && fabsf(travelled-dist1)<POSITION_TOL_MM);
                std::cout << "simulation " << time1 << " ms, " << dist1 << " mm, goal error " << error1 << " mm, max cross " << maxCross << " mm\n";
            }
        } else if (stuck) {
            // Left wheel needs 24 PWM to start: the kick must not upset tracking or the sync.
            rig.finish(2700, 3150);
            std::cout << "left wheel stiction 24 PWM, kick " << tune.kickPwmL << ": goal " << goalError()
                      << " mm, max cross " << maxCross << " mm, max sync " << sync.maxMm << " mm\n";
            assert(sync.maxMm < 8);
        } else if (load) {
            const uint32_t t0 = rig.now;
            rig.finish(2650, 3150);
            std::cout << "floor load 30/45 PWM: " << (rig.now-t0)/1000.0f << " s, peak wheel CPS "
                      << rig.peakCps[0] << "/" << rig.peakCps[1] << " of " << CruiseCps << ", goal " << goalError()
                      << " mm, max cross " << maxCross << " mm, max sync " << sync.maxMm << " mm\n";
            assert(rig.peakCps[0] > 0.85f*CruiseCps && rig.peakCps[1] > 0.85f*CruiseCps);
        } else if (motor) {
            float worstHead = 0;
            rig.finish(2700, 3150);
            (void)worstHead;
            std::cout << "right motor 15% weak: max sync " << sync.maxMm << " mm, max cross " << maxCross
                      << " mm, goal " << goalError() << " mm, body gap " << rig.minFoot << " mm" << std::endl;
            assert(rig.has("#MAX_SYNC_MM,") && rig.minFoot>0);
            if (scenario=="motor") assert(sync.maxMm<8);
        } else if (place || drift) {
            const Pose &t = rig.truth;
            std::cout << "start estimate error " << hypotf(pose.x-t.x, pose.y-t.y) << " mm, "
                      << fabsf(wrap(pose.h-t.h))/Rad << " deg; ";
            assert(rig.has(place ? "#START_POSE,OK," : "#START_POSE,OK,"));
            std::cout << "(est " << pose.x << "," << pose.y << "," << pose.h/Rad << " true " << t.x << "," << t.y << "," << t.h/Rad << ") ";
            if (place) assert(hypotf(pose.x-t.x, pose.y-t.y)<8 && fabsf(wrap(pose.h-t.h))<2*Rad);
            rig.finish(2650, 3150);
            const float trueGoal = hypotf(t.x-GOAL_X, t.y-GOAL_Y);
            std::cout << "true GOAL error " << trueGoal << " mm, body gap " << rig.minFoot << " mm" << std::endl;
            // No fixed box is in view on the last leg: only GYRO_SCALE / $CAL remove the rest.
            if (scenario!="drift-nofix") assert(trueGoal<(place ? 12 : 40) && rig.minFoot>(place ? FootMarginMm*0.5f : 10));
        } else if (scenario=="block") {
            rig.finish(2800, 3100);
            assert(rig.has("#OBSTACLE,0,UNKNOWN") && rig.has("#AVOID,0,"));
            const size_t a = rig.log.find("#AVOID,0,");
            std::cout << rig.log.substr(a, rig.log.find('\n', a)-a) << "\nclearance to box " << rig.minExtra
                      << " mm (body " << rig.minFootExtra << "), to MAP body " << rig.minFoot << " mm, max cross " << maxCross << " mm\n";
            assert(rig.minFootExtra>=FootMarginMm*0.5f && rig.minFoot>=FootMarginMm*0.5f);  // no contact
            if (argc>2) {
                std::ofstream out(argv[2],std::ios::binary);
                out << "#SOURCE,HOST_SIMULATION\r\n" << rig.log; assert(out.good());
            }
        } else if (scenario=="block-center") {
            for (int i=0; i<9000 && state==RobotState::RUN_ROUTE; ++i) rig.tick(false);
            for (int i=0; i<60; ++i) rig.tick(false);  // coast after the cut
            std::cout << "stop " << stopReason << " at s=" << station << ", clearance to box " << rig.minExtra << " mm\n";
            assert(rig.has("#AVOID_FAIL,0,NO_ROOM"));
            assert(rig.minExtra>150);  // decided well before the box
            rig.checkFault("NO_AVOID_PATH");
        } else if (scenario.rfind("goal-first",0)==0) {
          // Drive on without touching SW1 (finish() holds it: a new press after release = stop).
          auto toGoal = [&]() {
              for (int i=0; i<9000 && state==RobotState::RUN_ROUTE; ++i) rig.tick(false);
              std::cout << "stop " << stopReason << ", goal " << goalError() << " mm, travelled " << travelled << " mm\n";
              assert(state==RobotState::FINISH_BLINK && std::string(stopReason)=="GOAL_REACHED" && target==4);
              assert(goalError()<=POSITION_TOL_MM && travelled>2650 && travelled<3150);
          };
          if (scenario=="goal-first-phantom") {
            // Goal first: the same unavoidable box, but it is a phantom (floor / stuck echo) that
            // vanishes after the failed plan. Warn, no detour, drive on and finish at GOAL.
            for (int i=0; i<9000 && state==RobotState::RUN_ROUTE && !rig.has("#AVOID_FAIL,0,"); ++i) rig.tick(false);
            assert(state==RobotState::RUN_ROUTE && rig.has("#WARN,NO_AVOID_PATH"));
            rig.world.pop_back();
            toGoal();
          } else if (scenario=="goal-first-stale") {
            // Goal first: the range sensors stop answering mid-run: warn once, finish on odometry.
            for (int i=0; i<50; ++i) rig.tick(false);
            rig.rangesOn = false;
            toGoal();
            assert(rig.has("#WARN,RANGE_STALE") && rig.log.find("#WARN,RANGE_STALE") == rig.log.rfind("#WARN,RANGE_STALE"));
          } else if (scenario=="goal-first-hit-bump" || scenario=="goal-first-hit-push" || scenario=="goal-first-hit-near") {
            // Collision detectors: an accelerometer bump, a wheel held 0.4 s, a box suddenly 70 mm
            // ahead. Goal first: one #HIT each, the run goes on to GOAL, the map keeps the hit.
            tune.stallStop = 0;
            const bool push = scenario=="goal-first-hit-push", near = scenario=="goal-first-hit-near";
            for (int i=0; i<9000 && station<(near ? 1500 : 1200); ++i) rig.tick(false);
            assert(state==RobotState::RUN_ROUTE);
            if (push) for (int i=0; i<40; ++i) rig.tick(false, false, 0);
            else if (near) {
                const float d = BodyHalfLength+70;
                rig.world.push_back({pose.x+d*::cosf(pose.h), pose.y+d*::sinf(pose.h)});
                for (int i=0; i<25; ++i) rig.tick(false);
                rig.world.pop_back();  // pushed aside (the rig has no contact physics)
            } else {
                accelX = 0.9f; rig.tick(false); rig.tick(false); accelX = 0;
            }
            toGoal();
            for (int i=0; i<70; ++i) rig.tick(false);  // map written to (emulated) flash
            const MapRecord &m = *storedMap();
            assert(storedMapValid() && m.hitCount==1 && rig.has("#HIT,1,") && !rig.has("#HIT,2,"));
            const MapHit &h = m.hits[0];
            const uint8_t want = push ? HitPush : near ? HitNear : HitBump;
            std::cout << "hit kinds " << int(h.kinds) << " at (" << h.x << "," << h.y << ") speed " << 4*h.speed4
                      << " mm/s, box " << int(h.box) << " gap " << int(h.gap) << " mm, which " << int(h.which)
                      << ", bump " << 0.02f*h.bump << " g\n";
            assert((h.kinds & want) && h.speed4*4 > 20 && h.t10 > 0 && h.box >= 1 && h.box <= 17);
            if (push) assert(h.which & 16);
            if (near) assert(h.which & 6);
            if (want==HitBump) assert(h.bump*0.02f > 0.8f && m.bumpPeak >= 80);
            const size_t from = rig.log.size();
            char b[16]; snprintf(b, sizeof(b), "$MAP"); handleCommand(b);
            for (int i=0; i<400 && mapDump.active; ++i) rig.tick(false);
            const std::string dump = rig.log.substr(from);
            assert(dump.find("#MAP_HIT,1,")!=std::string::npos);
            if (argc>2) { std::ofstream out(argv[2], std::ios::binary); out << dump; assert(out.good()); }
            if (argc>3) {
                std::ofstream out(argv[3], std::ios::binary);
                out.write(reinterpret_cast<const char*>(hostFlash), sizeof(hostFlash)); assert(out.good());
            }
          } else {  // goal-first-miss: knocked 120 mm sideways is a warning, the tracker steers back
            for (int i=0; i<400 && legPhase!=LegPhase::TRACK; ++i) rig.tick(false);
            for (int i=0; i<30; ++i) rig.tick(false);
            pose.x += 120; follow(.01f, rig.now); rig.flush();
            assert(state==RobotState::RUN_ROUTE && rig.has("#WARN,OFF_PATH"));
          }
        } else if (scenario=="late") {
            // A box appears 230 mm ahead on leg N2->N3: too close for a smooth detour, must stop.
            for (int i=0; i<9000 && station<1500; ++i) rig.tick(false);
            assert(state==RobotState::RUN_ROUTE);
            rig.world.push_back({pose.x+230*::cosf(pose.h), pose.y+230*::sinf(pose.h)});
            for (int i=0; i<300 && state==RobotState::RUN_ROUTE; ++i) rig.tick(false);
            for (int i=0; i<60; ++i) rig.tick(false);  // coast after the cut
            std::cout << "stop " << stopReason << ", clearance to box " << rig.minExtra << " mm\n";
            const std::string why = stopReason;  // centre of the corridor: no room either way
            assert(why=="OBSTACLE_TOO_CLOSE" || why=="OBSTACLE_STOP" || why=="NO_AVOID_PATH");
            assert(rig.minExtra>BodyHalfLength);  // the nose never reaches the box
            rig.checkFault(stopReason);
        } else if (scenario=="range-stale") {
            for (int i=0; i<50; ++i) rig.tick(false);
            rig.rangesOn = false;
            for (int i=0; i<20 && state==RobotState::RUN_ROUTE; ++i) rig.tick(false);
            rig.checkFault("RANGE_STALE");
        } else if (scenario=="manual") {
            for (int i=0; i<80; ++i) rig.tick(false);
            rig.press(); assert(state==RobotState::WAIT_START && runNumber==1 && !driven[0] && !driven[1]);
            for (int i=0;i<100;++i) rig.tick(true);
            assert(runNumber==1 && rig.log.find("#ROUTE_FINISHED")==std::string::npos);
            assert(rig.log.find("#STOP_REASON,MANUAL_SW1")!=std::string::npos);
            rig.start();
        } else if (scenario=="stall-left" || scenario=="stall-right" || scenario=="wrong-dir") {
            // Hold both encoder and gyro stationary for stall, or inject reversed left feedback.
            for (int i=0; i<140 && state==RobotState::RUN_ROUTE; ++i) {
                if (scenario=="wrong-dir") rig.tick(false,false,-1,true);
                else {
                    const int locked = scenario=="stall-left"?0:1;
                    // Match the gyro to the unlocked wheel motion to isolate the wheel guard.
                    rig.tick(false,false,locked);
                }
            }
            rig.checkFault(scenario=="stall-right"?"WHEEL_R_STALL_DIR":"WHEEL_L_STALL_DIR");
        } else if (scenario=="mpu-read" || scenario=="mpu-stale" || scenario=="mpu-invalid" || scenario=="timeout") {
            const char *why = "MPU_READ";
            auto status=ImuRead::BusError;
            uint32_t gap=10; float raw=0;
            if (scenario=="mpu-read") {  // one bad I2C read is skipped, a bus that keeps failing ends the run
                control(rig.now+10,rig.count[0],rig.count[1],ImuRead::BusError,0,true);
                assert(state==RobotState::RUN_ROUTE);
                gap=40;
            }
            if (scenario=="mpu-stale") { status=ImuRead::NotReady; gap=40; why="MPU_STALE"; }
            if (scenario=="mpu-invalid") { status=ImuRead::NewSample; raw=249; why="MPU_INVALID"; }
            if (scenario=="timeout") { status=ImuRead::NewSample; gap=70; why="CONTROL_TIMEOUT"; }
            control(rig.now+gap,rig.count[0],rig.count[1],status,raw,true);
            rig.checkFault(why);
        } else if (scenario=="mpu-frozen") {
            for (int i=0; i<250 && state==RobotState::RUN_ROUTE; ++i) rig.tick(false,true);
            rig.checkFault("GYRO_ENCODER_DISAGREE");
        } else if (scenario=="encoder-jump") {
            control(rig.now+10,rig.count[0]+3000,rig.count[1],ImuRead::NewSample,0,true);
            rig.checkFault("ENCODER_JUMP");
        } else if (scenario=="miss") {
            // Knocked 120 mm sideways: far outside the tracking corridor.
            pose.x += 120; follow(.01f, rig.now);
            rig.checkFault("OFF_PATH");
        } else if (scenario=="goal" || scenario=="coast") {
            // On the last straight: cross the GOAL plane off the disk, or coast out after entry.
            pathSeg = path.count-1; legPhase = LegPhase::TRACK; pose.h = -90*Rad;
            const float offset = scenario=="coast" ? 0.0f : 18.0f;
            pose.x = GOAL_X + offset; pose.y = GOAL_Y + (scenario=="coast" ? 1.0f : -1.0f);
            follow(.01f, rig.now);
            if (scenario=="coast") {
                assert(legPhase==LegPhase::SETTLE);
                pose.x += 2*POSITION_TOL_MM;
                follow(.01f,rig.now+10); follow(.01f,rig.now+200);
            }
            rig.checkFault("MISSED_WAYPOINT");
            assert(rig.log.find("#ROUTE_FINISHED")==std::string::npos);
        } else { std::cerr << "Unknown test\n"; return 2; }
    }
    std::cout << "PASS " << scenario << '\n';
}
