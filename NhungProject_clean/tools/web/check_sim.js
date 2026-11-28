// Compare the JavaScript simulator (sim.js) with the C++ host simulation
// (test/static_route_host.cpp). Run: node tools/web/check_sim.js
// The C++ rig ray-casts from the estimated pose, so these checks do the same.
'use strict';
const S = require('./sim.js');
const U = require('./uart.js');
let failed = 0;
function check(name, cond, detail) {
    console.log(`${cond ? 'PASS' : 'FAIL'} ${name}${detail ? '  ' + detail : ''}`);
    if (!cond) failed++;
}
const near = (a, b, tol) => Math.abs(a-b) <= tol;
const run = (o) => S.simulate(Object.assign({raycastFrom: 'estimate'}, o));

// Expected values printed by the C++ simulation (VERIFICATION.md).
for (const [cps, ms, mm, goal] of [[400, 36370, 2858.72, 4.576], [700, 23220, 2876.86, 4.652]]) {
    const r = run({tune: {cruiseCps: cps}});
    const x = r.result;
    check(`route ${cps} CPS`, x.ok && near(x.timeMs, ms, ms*0.01) && near(x.distance, mm, 5) && near(x.goalErrorEst, goal, 1.5),
          `${x.reason} ${x.timeMs} ms (C++ ${ms}), ${x.distance.toFixed(1)} mm (C++ ${mm}), goal ${x.goalErrorEst.toFixed(2)} mm (C++ ${goal})`);
    check(`route ${cps} no detour`, !r.events.some(e => e.type === 'AVOID'));
    check(`route ${cps} body gap`, x.minBodyGap >= 7.5 && !x.collision, `${x.minBodyGap.toFixed(1)} mm`);
}
for (const id of [14, 15, 16, 17]) {
    const r = run({random: id});
    check(`random ${id}`, r.result.ok && !r.events.some(e => e.type === 'AVOID') &&
          r.events.some(e => e.type === 'OBSTACLE' && e.id === id), `${r.result.reason}, gap ${r.result.minBodyGap.toFixed(1)} mm`);
}
{
    const r = run({unknown: [{x: 1510, y: 307}]});
    const av = r.events.filter(e => e.type === 'AVOID');
    check('block (1510,307) detours and finishes', r.result.ok && av.length >= 2 && av[0].side === 'LEFT' && !r.result.collision,
          `${r.result.reason}, first ${av[0] && av[0].offset.toFixed(1)} (C++ 17.6), final ${av.length && av[av.length-1].offset.toFixed(1)}`);
}
{
    const r = run({unknown: [{x: 362, y: 652}]});
    const end = r.trace[r.trace.length-1];
    check('block-center stops safely', r.result.reason === 'NO_AVOID_PATH' && !r.result.collision,
          `${r.result.reason} at s=${end[8].toFixed(0)} (C++ ~518)`);
}
{
    const r = run({events: [{atStation: 1500, ahead: 230}]});
    check('late box: stops without contact', ['NO_AVOID_PATH', 'OBSTACLE_TOO_CLOSE', 'OBSTACLE_STOP'].includes(r.result.reason) && !r.result.collision,
          r.result.reason);
}
{   // Ray-cast from the true pose with a calibration error: the web tool's default mode.
    const r = S.simulate({trueCpmErr: [2, 2]});
    check('2% wheel calibration error still reaches GOAL (estimate)', r.result.reason === 'GOAL_REACHED',
          `true GOAL error ${r.result.goalErrorTrue.toFixed(1)} mm`);
}
{   // Hand placement 20 mm / -15 mm / 4 deg off (C++ "place": 7.1 mm estimate error, GOAL 4.8 mm)
    const r = S.simulate({place: {dx: 20, dy: -15, dhDeg: 4}});
    const sp = r.result.startPose;
    check('place: START_POSE fit + reaches GOAL', sp.status === 'OK' && r.result.ok && r.result.goalErrorTrue < 12 && !r.result.collision,
          `fit ${sp.pose.x.toFixed(1)},${sp.pose.y.toFixed(1)},${(sp.pose.h/S.Rad).toFixed(2)} (C++ 313.0,-80.7,92.69), true GOAL ${r.result.goalErrorTrue.toFixed(1)} mm`);
}
{   // 2% wheel + 2% gyro error: range fixes vs none (C++ "drift": 30.7 vs 54.9 mm)
    const a = S.simulate({trueCpmErr: [2, 2], trueGyroErr: 2});
    const b = S.simulate({trueCpmErr: [2, 2], trueGyroErr: 2, tune: {rangeFix: 0}});
    check('drift: range fixes reduce the true GOAL error', a.result.ok && a.result.goalErrorTrue < b.result.goalErrorTrue && !a.result.collision,
          `${a.result.goalErrorTrue.toFixed(1)} mm with, ${b.result.goalErrorTrue.toFixed(1)} mm without, ${a.result.rangeFixes} fixes`);
}
{
    const trueRangeOfs = [0, 0, 23, 0], tune = {rangeFix: 0, startFix: 0};
    const fit = S.simulate({trueRangeOfs, tune}).result.beamFit;
    check('sensor 2: beam fit sees +23 mm bias', fit[2].n >= 10 && near(fit[2].mean, 23, 5),
          `${fit[2].n} beams, mean ${fit[2].mean.toFixed(2)} mm`);
    check('other sensors: beam fit stays near zero', fit.every((f, i) => i === 2 || f.n < 10 || Math.abs(f.mean) < 3));
    tune.rangeOfs2 = 23;
    const corrected = S.simulate({trueRangeOfs, tune}).result.beamFit[2];
    check('sensor 2: correction removes the bias', corrected.n >= 10 && Math.abs(corrected.mean) < 3,
          `${corrected.n} beams, mean ${corrected.mean.toFixed(2)} mm`);
}
{
    const floorAt = [150, 152, 195, 268];
    const isUnknown = e => e.type === 'OBSTACLE' && e.kind === 'UNKNOWN';
    const r = S.simulate({floorAt});
    check('floor echoes filtered', r.result.ok && !r.events.some(isUnknown) &&
          !r.events.some(e => e.type === 'AVOID') && floorAt.every((mm, i) => near(r.result.floor[i], mm, 12)),
          `${r.result.reason}, learned ${r.result.floor.map(Math.round).join(', ')} mm`);
    const off = S.simulate({floorAt, tune: {floorMaxMm: 0}});
    check('floor filter off: unknown obstacle stops the run', !off.result.ok && off.events.some(isUnknown),
          off.result.reason);
}
{
    const {runs: [v1, v2]} = U.parseText([
        '#MAP_BEGIN,1',
        '#MAP_PT,0,10,20,90,-1,80,90,100',
        '#MAP_RESULT,OK,0,0,0,0,90',
        '#MAP_END',
        '#MAP_BEGIN,2',
        '#MAP_PT,0,10,20,90,-1,80,90,100,254,-250,120,-130,300,-320,-35,AVOID,4',
        '#MAP_PT,100,20,20,90,-1,70,257,100,200,-150,200,-200,300,-320,4,TRACK,4',
        '#MAP_HIT,1,100,NBP,20,20,90,100,-35,AVOID,4,3,12,J9,L,62,-1,70,257,100',
        '#MAP_WARN,NO_AVOID_PATH',
        '#MAP_WARN,OFF_PATH',
        '#MAP_ACCEL,83',
        '#MAP_RESULT,OK,100,10,0,35,90',
        '#MAP_END',
    ].join('\n'));
    check('map v1 retains pose, ranges and missing telemetry', v1.samples.length === 1 &&
          near(v1.samples[0].h, Math.PI/2, 1e-9) && v1.samples[0].r.join() === '-1,80,90,100' &&
          Number.isNaN(v1.samples[0].pwmL) && Number.isNaN(v1.samples[0].v) && !v1.hits.length);
    const s = v2.samples[0], hit = v2.hits[0];
    check('map v2 parses wheel telemetry and keeps four ranges', v2.samples.length === 2 &&
          s.r.join() === '-1,80,90,100' && s.pwmL === 254 && s.pwmR === -250 && s.al === 120 &&
          s.ar === -130 && s.tl === 300 && s.tr === -320 && s.cross === -35 && s.phase === 'AVOID' && s.node === 4);
    check('map v2 parses hit, event, warnings and acceleration', hit.n === 1 && hit.t === 100 &&
          hit.kinds === 'NBP' && hit.box === 3 && hit.gap === 12 && hit.sensors === 'J9' && hit.wheels === 'L' &&
          hit.v === 100 && near(hit.h, Math.PI/2, 1e-9) && hit.bump === .62 && hit.r.join() === '-1,70,257,100' &&
          v2.events.some(e => e.type === 'HIT' && e.n === hit.n && e.t === hit.t) &&
          v2.meta.WARN.join() === 'NO_AVOID_PATH,OFF_PATH' && v2.meta.ACCEL_PEAK_G === .83);
    let liveEvent;
    const live = new U.LineParser((kind, event) => { if (kind === 'event') liveEvent = event; });
    live.push('#ROUTE_STARTED,3');
    live.push('#HIT,2,200,K,20,30,0,0,0,TRACK,1,0,100,-,-,0,-1,-1,-1,-1');
    check('live hit updates current run and emits its event', live.run.number === 3 &&
          live.run.hits[0]?.n === 2 && liveEvent?.type === 'HIT' && liveEvent.t === 200);
}
console.log(failed ? `${failed} check(s) failed` : 'all checks passed');
process.exit(failed ? 1 : 0);
