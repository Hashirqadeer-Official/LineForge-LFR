// LineForge LFR simulator: robot settings, named and scaled like the app.
// Values are stored in FIRMWARE units (what the app sends with [23,id][24,value]);
// the page shows them multiplied by the app's scale.
(function (g) {
  'use strict';
  const F = g.LFRFirmware;
  const P = F.P;

  // The app's display scale per id (MainActivity.PARAM_SCALE).
  const PARAM_SCALE = [1, 10, 100, 1, 1, 1, 100, 1, 1, 1, 1, 10, 10, 10, 10, 100, 1, 100, 100, 1, 1, 1,
    1, 1, 1, 1, 1, 10, 1, 1, 1, 1, 1, 10, 10, 1, 1, 1, 1, 1, 1, 100, 1, 1, 1];

  // Settings shown in the simulator, grouped like the app.
  // kind: 'num' (stepper) or a list of choice labels. adv = Advanced in the app.
  const PARAM_UI = [
    { group: 'Speed', id: P.CURVE_SLOW, label: 'Speed on curves', kind: ['Off', 'On'], adv: true },
    { group: 'Speed', id: P.CURVE_SPEED, label: 'Curve speed', unit: '% of base', adv: true },
    { group: 'Speed', id: P.ACCEL, label: 'Acceleration (half to full speed)', unit: 'ms, 0 = off', adv: true },
    { group: 'Speed', id: P.LEFT_TRIM, label: 'Left motor trim', unit: '%' },
    { group: 'Speed', id: P.RIGHT_TRIM, label: 'Right motor trim', unit: '%' },
    { group: 'PID', id: P.D_FILTER, label: 'D filter', kind: ['Off', 'Light', 'Medium'], adv: true },
    { group: 'Line sensors', id: P.INVERT_MODE, label: 'Line colour', kind: ['Black line', 'Auto', 'White line'] },
    { group: 'Line sensors', id: P.LINE_THRESHOLD, label: 'Black threshold', unit: '/1000', adv: true },
    { group: 'Line sensors', id: P.RELATIVE, label: 'Relative black', kind: ['Off', 'On'], adv: true },
    { group: 'Line sensors', id: P.REL_CONTRAST, label: 'Minimum contrast', unit: '%', adv: true },
    { group: 'Line sensors', id: P.SMOOTH, label: 'Smoothing', kind: ['Off', 'Light', 'Medium', 'Strong'], adv: true },
    { group: 'Line sensors', id: P.INVERT_DARK, label: 'Auto: dark sensors to switch', unit: '', adv: true },
    { group: 'Line sensors', id: P.INVERT_CONFIRM, label: 'Auto: confirm time', unit: 'ms', adv: true },
    { group: 'Line sensors', id: P.SENSOR_OFF, label: 'Sensors switched off (bit 0 = S1)', unit: 'mask', adv: true },
    { group: 'Sharp turn', id: P.SHARP_USE_IR, label: 'Use side IR', kind: ['Off (QTR only)', 'On (IR + QTR)'], adv: true },
    { group: 'Sharp turn', id: P.IR_STABLE, label: 'IR stable time', unit: 'ms', adv: true },
    { group: 'Sharp turn', id: P.IR_MEMORY, label: 'IR memory', unit: 'ms', adv: true },
    { group: 'Sharp turn', id: P.EDGE_ZONE, label: 'Edge zone', unit: 'position', adv: true },
    { group: 'Sharp turn', id: P.SHARP_STOP, label: 'Stop within ± of centre', unit: 'position', adv: true },
    { group: 'Sharp turn', id: P.SHARP_TIMEOUT, label: 'Give up after', unit: 'ms', adv: true },
    { group: 'When the line ends', id: P.DEAD_END_ACTION, label: 'Then', kind: ['U-turn', 'Stop', 'Route step', 'Off'] },
    { group: 'When the line ends', id: P.DEAD_END_CONFIRM, label: 'Line gone for', unit: 'ms' },
    { group: 'IR count rule', id: P.IRC_SIDE, label: 'Count with (route OFF)', kind: ['Off', 'IR left', 'IR right'] },
    { group: 'IR count rule', id: P.IRC_COUNT, label: 'At detection number', unit: '(since START)' },
    { group: 'IR count rule', id: P.IRC_ACTION, label: 'Then', kind: ['Turn left', 'Turn right', 'U-turn'], base: 1 },
    { group: 'At junctions', id: P.JUNCTION_PREFER, label: 'Junction rule (route OFF)', kind: ['Off', 'Always left', 'Always right'] },
    { group: 'Route', id: P.BOX_DETECT, label: 'Box detection', unit: 'ms', adv: true },
    { group: 'Route', id: P.ARM, label: 'Settle time', unit: 'ms', adv: true },
    { group: 'Route', id: P.TURN_TIMEOUT, label: 'Turn gives up after', unit: 'ms', adv: true },
    { group: 'Route', id: P.JUNCTION_USE_IR, label: 'Side IR must see side path', kind: ['Off (QTR only)', 'On (QTR + IR)'], adv: true },
    { group: 'Route', id: P.LOOKAHEAD, label: 'Look-ahead', unit: 'ms', adv: true },
    { group: 'Route', id: P.JUNCTION_CONFIRM, label: 'Confirm readings', unit: '', adv: true },
  ];

  const ROUTE_ACTIONS = [
    { a: F.ACT_LEFT, label: 'Left' },
    { a: F.ACT_RIGHT, label: 'Right' },
    { a: F.ACT_STRAIGHT, label: 'Straight' },
    { a: F.ACT_UTURN, label: 'U-turn' },
    { a: F.ACT_FINISH, label: 'Finish' },
  ];

  // Defaults = the firmware defaults, except the values this robot is using
  // now (PID 35 / 0 / 1, speed 20 / 25, sharp turn ON) and a white line.
  function defaults() {
    const params = F.PARAM_DEFS.map(d => d[2]);
    params[P.INVERT_MODE] = 2;
    return {
      kp: { v: 35, d: 0 }, ki: { v: 0, d: 0 }, kd: { v: 1, d: 0 },
      base: 20, max: 25,
      sharpTurn: true, route: false,
      pivotSpeed: 35, turnDelay: 100,
      params,
      steps: [{ a: F.ACT_STRAIGHT, s: 0 }, { a: F.ACT_LEFT, s: 0 }],
      robot: {},
    };
  }

  // Same as the app sending PID, speed, rules, all settings and the route.
  function apply(fw, st) {
    fw.kpVal = st.kp.v; fw.kpDiv = st.kp.d;
    fw.kiVal = st.ki.v; fw.kiDiv = st.ki.d;
    fw.kdVal = st.kd.v; fw.kdDiv = st.kd.d;
    fw.updatePID();
    fw.baseSpeed = st.base; fw.maxSpeed = st.max;
    fw.ruleFlags = F.RULE_KEEP_OLD_CAL | (st.sharpTurn ? F.RULE_SHARP_TURN : 0) | (st.route ? F.RULE_ROUTE : 0);
    if (!st.sharpTurn) { fw.pivotDir = 0; fw.lastEdge = 0; }
    fw.pivotSpeed = st.pivotSpeed;
    fw.turnDelayMs = st.turnDelay;
    for (let id = 1; id <= F.PARAM_COUNT; id++) {
      const [lo, hi] = F.PARAM_DEFS[id];
      const v = st.params[id];
      fw.params[id] = (Number.isInteger(v) && v >= lo && v <= hi) ? v : F.PARAM_DEFS[id][2];
    }
    fw.route = st.steps.map(s => ((s.a & 15) << 4) | ((s.s || 0) & 15));
    fw.routeLen = fw.route.length;
  }

  g.LFRSettings = { PARAM_SCALE, PARAM_UI, ROUTE_ACTIONS, defaults, apply };
})(typeof window !== 'undefined' ? window : globalThis);
