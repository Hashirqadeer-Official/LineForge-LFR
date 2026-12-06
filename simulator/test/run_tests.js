// LineForge LFR simulator tests. Run from the repository root:
//   node simulator/test/run_tests.js
// 1. The ported constants still match the firmware (.ino) file.
// 2. Driving scenarios on the built-in tracks behave as expected.
'use strict';
const fs = require('fs');
const path = require('path');

const root = path.join(__dirname, '..');
for (const f of ['firmware', 'tracks', 'world', 'settings']) require(path.join(root, 'js', f + '.js'));
const F = globalThis.LFRFirmware, T = globalThis.LFRTracks, W = globalThis.LFRWorld, S = globalThis.LFRSettings;

// Repeatable sensor noise.
let seed = 12345;
Math.random = () => { seed = (seed * 1103515245 + 12345) & 0x7fffffff; return (seed + 1) / 0x80000001; };

let pass = 0, fail = 0;
function check(name, cond, detail) {
  if (cond) { pass++; console.log('PASS ' + name); }
  else { fail++; console.log('FAIL ' + name + (detail ? '  -> ' + detail : '')); }
}

// ------------------------------------------------------------ 1. firmware drift
const ino = fs.readFileSync(path.join(root, '..', 'ESP32S3_LFR_BT_NVS_LineForge_v2',
  'ESP32S3_LFR_BT_NVS_LineForge_v2.ino'), 'utf8');
{
  const block = ino.slice(ino.indexOf('PARAM_DEFS[PARAM_COUNT + 1] = {'), ino.indexOf('};', ino.indexOf('PARAM_DEFS[PARAM_COUNT + 1] = {')));
  const defs = [...block.matchAll(/\{\s*(\d+),\s*(\d+),\s*(\d+)\s*\}/g)].map(m => [+m[1], +m[2], +m[3]]);
  check('PARAM_DEFS match the firmware (' + defs.length + ' entries)',
    JSON.stringify(defs) === JSON.stringify(F.PARAM_DEFS));
  const pc = +(/const uint8_t PARAM_COUNT = (\d+);/.exec(ino) || [])[1];
  check('PARAM_COUNT matches the firmware', pc === F.PARAM_COUNT, pc + ' vs ' + F.PARAM_COUNT);
  const consts = {
    START_PULSE_MS: 0, CONTROL_PERIOD_US: 5000, JUNCTION_TIMEOUT_MS: 1500, REVERSE_MS: 250,
    TURN_LEAVE_MIN_MS: 80, UTURN_LEAVE_MIN_MS: 300, JUNCTION_IR_EARLY_MS: 150, IR_TURN_FAILSAFE_MS: 5000,
  };
  for (const [k, v] of Object.entries(consts)) {
    const m = new RegExp('const uint32_t ' + k + ' = (\\d+)').exec(ino);
    check('constant ' + k + ' = ' + v, m && +m[1] === v, m ? m[1] : 'not found');
  }
  const floats = { CENTERED_ERROR: 1.5, CURVE_DEAD_BAND: 0.5, CURVE_FULL_ERROR: 2.5, CURVE_SLOW_RATE: 8.0,
    CURVE_RECOVER_RATE: 1.6, CURVE_MAX_DT: 0.05, RAMP_START: 0.5, SOFT_START_S: 0.5 };
  for (const [k, v] of Object.entries(floats)) {
    const m = new RegExp('const float ' + k + ' = ([\\d.]+)f').exec(ino);
    check('constant ' + k + ' = ' + v, m && +m[1] === v, m ? m[1] : 'not found');
  }
  check('D filter time constants 0 / 8 / 20 ms', /D_FILTER_TAU\[3\] = \{0\.0f, 0\.008f, 0\.020f\}/.test(ino));
  check('linePosition uses the 250 noise floor', /if \(v\[s\] > 250\)/.test(ino));
  check('start uses the saved line colour', /lineInverted = params\[P_INVERT_MODE\] == 2;/.test(ino));
  check('junction rule in the firmware (setting 28, route OFF)',
    /bool junctionRuleOn\(\)/.test(ino) && /else junctionRuleTurn\(jDoneType, jDoneStraight\);/.test(ino) &&
    /if \(\(ruleFlags & RULE_ROUTE\) \|\| junctionRuleOn\(\)\) \{/.test(ino));
  check('junction rule: corners handed to PID / sharp turn in the firmware',
    /if \(!\(ruleFlags & RULE_ROUTE\)\) \{[\s\S]{0,400}lastSeenSide = \(float\)dir;[\s\S]{0,200}lastEdge = dir;[\s\S]{0,300}routeBackToFollow\(\);\s*return false;/.test(ino));
  check('route wait steps and extra LEDs removed from the firmware',
    !/ACT_WAIT_BLUE|ACT_WAIT_GREEN|RS_WAIT|waterLed|rescueLed/.test(ino));
  check('side IR flipped for a white line (updateIR)',
    /seesLineL = \(digitalRead\(IR_LEFT\) == IR_BLACK\) != lineInverted;/.test(ino) &&
    /seesLineR = \(digitalRead\(IR_RIGHT\) == IR_BLACK\) != lineInverted;/.test(ino));
}

// ------------------------------------------------------------ 2. scenarios
function run(trackId, mod, secs, start) {
  const track = T.builtIn.find(t => t.id === trackId).make();
  const w = new W.World(track, {}, F.Firmware);
  if (start) w.reset(start);
  const st = S.defaults();
  if (mod) mod(st);
  S.apply(w.fw, st);
  w.events = [];
  w.onLog = line => w.events.push(line.replace(/^[\d.]+ s {2}/, ''));
  w.start();
  for (let i = 0; i < secs * 1000 && w.fw.robotOn; i++) w.step();
  return w;
}
const P = F.P;

{
  const w = run('oval', null, 60);
  check('oval: keeps following for 60 s', w.fw.robotOn);
  check('oval: at least one lap', w.laps.length >= 1, 'laps ' + w.laps.length);
  check('oval: never off track', w.offTrack === 0, 'off ' + w.offTrack);
}
{
  // Default "line gone for" 50 ms: the 60 mm gap of the sample map is seen as a dead end.
  const w = run('sample', null, 6);
  check('sample map, line gone 50 ms: U-turn at the 60 mm gap (known risk)',
    w.events.some(e => e === 'Line ended: U-turn'), w.events.join(' | '));
}
{
  // Competition set-up: route ON (cross = Straight, T = Left), line gone 500 ms, side IR off for sharp turns.
  const w = run('sample', st => {
    st.route = true;
    st.params[P.DEAD_END_CONFIRM] = 50;
    st.params[P.SHARP_USE_IR] = 0;
  }, 90);
  const steps = w.events.filter(e => e.startsWith('Route step'));
  check('sample map, route: first lap completed', w.laps.length >= 1, 'laps ' + w.laps.length);
  check('sample map, route: no off-track', w.offTrack === 0, 'off ' + w.offTrack);
  check('sample map, route: cross -> Straight, then T -> Left',
    steps.length >= 2 && / action 3$/.test(steps[0]) && / action 1$/.test(steps[1]), steps.join(' | '));
  check('sample map, route: gap crossed (no U-turn)', !w.events.includes('Line ended: U-turn'));
}
{
  // Same, with both side-IR options ON (white line: the IR follows the line colour).
  const w = run('sample', st => {
    st.route = true;
    st.params[P.DEAD_END_CONFIRM] = 50;
    st.params[P.SHARP_USE_IR] = 1;
    st.params[P.JUNCTION_USE_IR] = 1;
  }, 90);
  const steps = w.events.filter(e => e.startsWith('Route step'));
  check('sample map, route + side IR on: lap completed, no off-track',
    w.laps.length >= 1 && w.offTrack === 0, 'laps ' + w.laps.length + ' off ' + w.offTrack);
  check('sample map, route + side IR on: cross -> Straight, T -> Left',
    steps.length >= 2 && / action 3$/.test(steps[0]) && / action 1$/.test(steps[1]), steps.join(' | '));
}
{
  // Route OFF, side IR ON, two laps: no wrong-way spin at the gap (the old white-line IR problem).
  const w = run('sample', st => { st.params[P.DEAD_END_CONFIRM] = 50; st.params[P.SHARP_USE_IR] = 1; }, 135);
  const gapSpins = w.events.filter(e => /Sharp turn: pivoting/.test(e)).length;
  check('sample map, side IR on, 2 laps: still following, no off-track', w.fw.robotOn && w.offTrack === 0 && w.laps.length >= 2,
    'laps ' + w.laps.length + ' off ' + w.offTrack + ' running ' + w.fw.robotOn);
  check('side IR on white line: IR counts only real line crossings (not every floor change)',
    w.fw.counters.irLeft > 0 && w.fw.counters.irLeft < 60 && w.fw.counters.irRight < 60,
    'IR-L ' + w.fw.counters.irLeft + ' IR-R ' + w.fw.counters.irRight + ', spins ' + gapSpins);
}
{
  // IR reading itself: over the white line = active, over the black floor = not active.
  const track = T.builtIn.find(t => t.id === 'oval').make();
  const w = new W.World(track, {}, F.Firmware);
  const st = S.defaults(); S.apply(w.fw, st);
  w.start();
  for (let i = 0; i < 300; i++) w.step();
  const floorL = w.fw.irLeftActive, floorR = w.fw.irRightActive;
  check('white line: side IR over the black floor reads "no line"', !floorL && !floorR, floorL + ' ' + floorR);
}
{
  // Junction rule. Test piece, start after the gap: 90 degree corner (turned by
  // itself), then a T at the top (left arm 900 mm, right arm 400 mm).
  const startAfterGap = { x: 1300, y: 1300, h: 0 };
  const rule = (pref, route) => run('test', st => {
    st.params[P.DEAD_END_CONFIRM] = 50;
    st.params[P.JUNCTION_PREFER] = pref;
    if (route) { st.route = true; st.steps = [{ a: F.ACT_LEFT, s: 0 }]; }
  }, 16, startAfterGap);
  const right = rule(2), left = rule(1), routeWins = rule(2, true);
  check('junction rule "always right": turns right at the T',
    right.events.includes('Junction rule: right') && right.x > 2500 && right.y < 450,
    'x ' + Math.round(right.x) + ' y ' + Math.round(right.y) + ' | ' + right.events.filter(e => /Junction|rule/.test(e)).join(' | '));
  check('junction rule "always left": turns left at the T',
    left.events.includes('Junction rule: left') && left.x < 2300 && left.y < 450,
    'x ' + Math.round(left.x) + ' y ' + Math.round(left.y));
  check('junction rule: the corner before the T uses no rule (turned by itself)',
    !right.events.slice(0, right.events.indexOf('Junction rule: right')).some(e => /Junction rule/.test(e)));
  check('route ON wins over the junction rule (step Left although rule = right)',
    routeWins.events.some(e => /^Route step 1\/1: action 1$/.test(e)) && !routeWins.events.some(e => /Junction rule/.test(e)) && routeWins.x < 2300,
    'x ' + Math.round(routeWins.x) + ' | ' + routeWins.events.filter(e => /Route|rule/.test(e)).join(' | '));
  const off = rule(0);
  check('junction rule Off: no rule used (unchanged behaviour)', !off.events.some(e => /Junction rule/.test(e)));
  check('junction rule: the 90 degree corner is taken by sharp-turn recovery (no forward drive + spin)',
    right.events.includes('Junction: left corner') && right.events.includes('Sharp turn: pivoting left'),
    right.events.filter(e => /corner|Sharp/.test(e)).join(' | '));
  check('route ON: the corner is still turned by the route engine (unchanged)',
    routeWins.events.includes('Junction: left corner') &&
    !routeWins.events.slice(0, routeWins.events.indexOf('Junction: left corner') + 2).some(e => /Sharp turn: pivoting/.test(e)));
}
{
  // IR count rule. Test piece from the start: IR detection 1 = the cross, 2 = the T at the top.
  const irc = (side, count, action) => run('test', st => {
    st.params[P.DEAD_END_CONFIRM] = 50;
    st.params[P.IRC_SIDE] = side; st.params[P.IRC_COUNT] = count; st.params[P.IRC_ACTION] = action;
  }, 20);
  const r = irc(2, 2, 2), l = irc(1, 2, 1), u = irc(2, 2, 3), off = irc(0, 2, 1);
  check('IR count rule: IR-R detection 2 -> turns right at the T (not at the cross)',
    r.events.includes('IR count rule: IR-R detection 2 -> turn right') && r.x > 2500 && r.y < 450 &&
    r.events.filter(e => /IR count rule/.test(e)).length === 1, 'x ' + Math.round(r.x) + ' y ' + Math.round(r.y));
  check('IR count rule: IR-L detection 2 -> turns left at the T',
    l.events.includes('IR count rule: IR-L detection 2 -> turn left') && l.x < 2300 && l.y < 450,
    'x ' + Math.round(l.x) + ' y ' + Math.round(l.y));
  check('IR count rule: U-turn at the T goes back down', u.events.some(e => /-> U-turn$/.test(e)) && u.y > 500,
    'y ' + Math.round(u.y));
  check('IR count rule Off: never used', !off.events.some(e => /IR count rule/.test(e)));
  const routeOn = run('test', st => {
    st.params[P.DEAD_END_CONFIRM] = 50; st.route = true;
    st.params[P.IRC_SIDE] = 2; st.params[P.IRC_COUNT] = 1; st.params[P.IRC_ACTION] = 2;
  }, 8);
  check('IR count rule is not used while Competition route is ON', !routeOn.events.some(e => /IR count rule/.test(e)));
}
{
  // University track (completed from a partial picture): black line, one run START -> back to the box.
  const uni = (base, max, kp, mod) => {
    const w = run('uni', st => {
      st.base = base; st.max = max; st.kp = { v: kp, d: 0 };
      st.params[P.INVERT_MODE] = 0; st.params[P.DEAD_END_ACTION] = 1; st.params[P.DEAD_END_CONFIRM] = 30;
      if (mod) mod(st);
    }, 80);
    return w;
  };
  const fast = uni(40, 48, 60);
  check('uni track, 40/48 Kp 60: full run back to the START box (right side), no off-track',
    fast.laps.length === 1 && fast.x > 1250 && fast.offTrack === 0,
    'laps ' + fast.laps.length + ' x ' + Math.round(fast.x) + ' off ' + fast.offTrack);
  const slow = uni(20, 25, 35);
  check('uni track, 20/25, no rule: stops at the sharp V (known)', !slow.laps.length && slow.y > 1000,
    'laps ' + slow.laps.length + ' y ' + Math.round(slow.y));
  const slowIrc = uni(20, 25, 35, st => {
    st.params[P.IRC_SIDE] = 1; st.params[P.IRC_COUNT] = 2; st.params[P.IRC_ACTION] = 1; st.turnDelay = 300;
  });
  check('uni track, 20/25 + IR count rule (IR left 2 -> left, turn delay 300 ms): full run',
    slowIrc.laps.length === 1 && slowIrc.x > 1250, 'laps ' + slowIrc.laps.length + ' x ' + Math.round(slowIrc.x));
}
{
  // RoboCust 2026 Robo Race track (rule book): left START -> FINISH bar in the middle.
  const t = T.builtIn.find(b => b.id === 'robocust').make();
  check('RoboCust track: 24 x 16 ft, start pose on the line',
    t.width === 7315 && t.height === 4877 && t.lineDist(t.start.x, t.start.y) === 0);
  const w = run('robocust', st => {
    st.base = 60; st.max = 70; st.kp = { v: 60, d: 0 };
    st.params[P.INVERT_MODE] = 0; st.params[P.DEAD_END_ACTION] = 1; st.params[P.DEAD_END_CONFIRM] = 30;
  }, 51);
  check('RoboCust track, 60/70 Kp 60: reaches the FINISH (about 50 s), no off-track',
    w.laps.length === 1 && w.offTrack === 0, 'laps ' + w.laps.length + ' off ' + w.offTrack);
}
{
  // Floor track (traced from an angled photo): black line, open run START (S) -> FINISH (F).
  const floor = (base, max, kp, secs) => run('floor', st => {
    st.base = base; st.max = max; st.kp = { v: kp, d: 0 };
    st.params[P.INVERT_MODE] = 0; st.params[P.DEAD_END_ACTION] = 1; st.params[P.DEAD_END_CONFIRM] = 30;
  }, secs);
  const t = T.builtIn.find(b => b.id === 'floor').make();
  check('floor track: start pose is on the line', t.lineDist(t.start.x, t.start.y) === 0);
  const fast = floor(40, 48, 60, 45);
  check('floor track, 40/48 Kp 60: reaches the far loops in 45 s, no off-track',
    fast.offTrack === 0 && fast.y < 1000 && fast.x > 1300, 'at ' + Math.round(fast.x) + ',' + Math.round(fast.y) + ' off ' + fast.offTrack);
  const slow = floor(30, 35, 45, 80);
  check('floor track, 30/35 Kp 45: full run START -> FINISH, no off-track',
    slow.laps.length === 1 && slow.offTrack === 0, 'laps ' + slow.laps.length + ' off ' + slow.offTrack);
}
{
  // Bottom-right 90 degree corner, 40/48: overshoot with the junction rule on stays close to rule Off.
  const corner = pref => {
    const w = run('test', st => { st.base = 40; st.max = 48; st.params[P.JUNCTION_PREFER] = pref; },
      0.01, { x: 1700, y: 1300, h: 0 });
    let maxX = 0;
    for (let i = 0; i < 4000 && w.fw.robotOn && w.y > 1000; i++) { w.step(); maxX = Math.max(maxX, w.x + 70 * Math.cos(w.h)); }
    return { over: Math.round(maxX - 2415), done: w.y <= 1000 };
  };
  const off = corner(0), on = corner(2);
  check('corner at 40/48: rule Right overshoots at most 45 mm (was 80 mm) and completes the turn',
    on.done && off.done && on.over <= 45, 'rule Off ' + off.over + ' mm, rule Right ' + on.over + ' mm');
}
{
  // Soft start: no kick; speed rises 0 -> base in 0.5 s; PID steers from the
  // start, so even with the right motor 10 % weaker the robot stays on the line.
  const track = T.builtIn.find(t => t.id === 'oval').make();
  const w = new W.World(track, { rightStrength: 90 }, F.Firmware);
  const st = S.defaults(); st.base = 30; st.max = 35; S.apply(w.fw, st);
  const base = Math.trunc(30 * 255 / 100);
  w.start();
  const firstPwm = Math.max(w.fw.lastMotorLeft, w.fw.lastMotorRight);
  let pwmAt100 = 0, maxSide = 0;
  for (let i = 1; i <= 1500; i++) {
    w.step();
    if (i === 100) pwmAt100 = (w.fw.lastMotorLeft + w.fw.lastMotorRight) / 2;
    maxSide = Math.max(maxSide, Math.abs(w.y - track.start.y));
  }
  const pwmAfter = (w.fw.lastMotorLeft + w.fw.lastMotorRight) / 2;
  check('soft start: no kick at START (motors start at 0)', firstPwm === 0, 'first PWM ' + firstPwm);
  check('soft start: below base after 0.1 s, at base after 0.5 s',
    pwmAt100 < base * 0.4 && Math.abs(pwmAfter - base) <= 6, 'at 0.1 s ' + pwmAt100 + ', at 1.5 s ' + pwmAfter + ', base ' + base);
  check('soft start with a 10 % weaker motor: stays within 10 mm of the line', maxSide < 10, 'max sideways ' + maxSide.toFixed(1) + ' mm');
}
{
  const w = run('test', st => { st.params[P.DEAD_END_CONFIRM] = 50; }, 12);
  check('test piece: cross recognised', w.events.includes('Junction: cross (+)'), w.events.join(' | '));
  check('test piece: goes straight over the cross and the gap', w.x > 1300 || w.y < 1200,
    'x ' + Math.round(w.x) + ' y ' + Math.round(w.y));
}
{
  // LFR Main Track (practice): defaults U-turn at the dashed line; the
  // recommended set-up drives a full lap in both directions.
  const rec = st => { st.params[P.DEAD_END_CONFIRM] = 50; st.params[P.RELATIVE] = 0; st.params[P.SHARP_USE_IR] = 0; };
  const def = run('main', null, 8);
  check('main track, defaults (line gone 50 ms): U-turn at the dashed line (known)',
    def.events.includes('Line ended: U-turn'));
  for (const [name, start] of [['west', { x: 2800, y: 105, h: Math.PI }], ['east', { x: 2400, y: 105, h: 0 }]]) {
    const w = run('main', rec, 105, start);
    check('main track, recommended set-up, ' + name + ': full lap, no off-track, no U-turn',
      w.laps.length >= 1 && w.offTrack === 0 && !w.events.includes('Line ended: U-turn'),
      'laps ' + w.laps.length + ' off ' + w.offTrack);
  }
}
{
  // Sensor model: the robot sees a white line as dark only after inversion.
  const w = run('oval', null, 1);
  const cal = w.fw.lastProcessed;
  check('white line: centre sensors read high after inversion', Math.max(cal[3], cal[4]) > 500, cal.join(','));
}

console.log('\n' + pass + ' passed, ' + fail + ' failed');
process.exit(fail ? 1 : 0);
