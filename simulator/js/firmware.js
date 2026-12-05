// LineForge LFR simulator: JavaScript port of the robot's line-following logic.
//
// Source: ESP32S3_LFR_BT_NVS_LineForge_v2/ESP32S3_LFR_BT_NVS_LineForge_v2.ino
// Function and variable names are kept the same as in the firmware so the two
// can be compared side by side. Integer maths uses idiv() (C++ truncation).
//
// Ported: control loop (5 ms), sensor processing (calibration, inversion,
// smoothing, relative black, line position), PID with D filter and kick
// protection, speed on curves, acceleration ramp, start pulse, wheel trim,
// side IR filter, inverted line, junction detection, sharp-turn recovery,
// dead end, competition route, counters and the activity code.
// NOT ported (not needed in a simulator): BLE, NVS, calibration routine, BOOT
// button, heartbeat, LEDs (reported through io.led), sensor flip / motor swap
// (the simulator gives sensors and motors in the robot's own left-to-right order).
//
// If the firmware logic changes, this file has to be updated by hand.
(function (g) {
  'use strict';

  const P = {
    LINE_THRESHOLD: 1, SHARP_TIMEOUT: 2, SHARP_END: 3, IR_TRIGGER: 4, IR_SPEED: 5,
    IR_TIMEOUT: 6, IR_END: 7, IR_DEBOUNCE: 8, INVERT_MODE: 9, INVERT_DARK: 10,
    INVERT_CONFIRM: 11, GAP_MIN: 12, BOX_DETECT: 13, ARM: 14, TURN_TIMEOUT: 15,
    JUNCTION_CONFIRM: 16, EDGE_ZONE: 17, SHARP_STOP: 18, IR_END_SENSOR: 19,
    LEFT_TRIM: 20, RIGHT_TRIM: 21, SENSOR_FLIP: 22, MOTOR_SWAP: 23, JUNCTION_IR: 24,
    LINE_WIDTH: 25, IR_STABLE: 26, LOOKAHEAD: 27, JUNCTION_PREFER: 28,
    JUNCTION_USE_IR: 29, SENSOR_OFF: 30, SHARP_USE_IR: 31, DEAD_END_ACTION: 32,
    DEAD_END_CONFIRM: 33, IR_MEMORY: 34, RELATIVE: 35, REL_CONTRAST: 36, SMOOTH: 37,
    CURVE_SLOW: 38, CURVE_SPEED: 39, D_FILTER: 40, ACCEL: 41,
    IRC_SIDE: 42, IRC_COUNT: 43, IRC_ACTION: 44,
  };
  const PARAM_COUNT = 44;
  // [min, max, default] exactly as PARAM_DEFS in the firmware.
  const PARAM_DEFS = [
    [0, 0, 0],
    [10, 100, 50], [1, 50, 15], [0, 1, 0], [0, 1, 0], [10, 100, 35], [1, 50, 15],
    [0, 1, 1], [0, 255, 0], [0, 2, 0], [5, 8, 6], [2, 50, 10], [1, 100, 5],
    [5, 100, 25], [5, 100, 15], [5, 100, 30], [1, 10, 2], [1, 30, 5], [0, 35, 10],
    [0, 1, 0], [50, 150, 100], [50, 150, 100], [0, 1, 1], [0, 1, 1], [0, 1, 0],
    [1, 5, 3], [0, 50, 4], [0, 30, 3], [0, 3, 0], [0, 1, 1], [0, 255, 0], [0, 1, 1],
    [0, 3, 0], [1, 50, 5], [5, 100, 20], [0, 1, 1], [5, 80, 40], [0, 3, 1],
    [0, 1, 0], [20, 100, 60], [0, 2, 0], [0, 20, 0],
    [0, 2, 0], [1, 255, 1], [1, 3, 1],
  ];

  const START_PULSE_MS = 0;     // start kick off (was 180)
  const SOFT_START_S = 0.5;
  const CONTROL_PERIOD_US = 5000;
  const CENTERED_ERROR = 1.5;
  const DEFAULT_PIVOT_SPEED = 35;
  const DEFAULT_BASE_SPEED = 25, DEFAULT_MAX_SPEED = 30;
  const RULE_SHARP_TURN = 0x01, RULE_KEEP_OLD_CAL = 0x02, RULE_ROUTE = 0x04;
  const SRC_SHARP = 0, SRC_IR = 1;
  const IR_TURN_FAILSAFE_MS = 5000;
  const EV_GAP = 1, EV_JUNCTION = 2, EV_LEFT_TURN = 3, EV_RIGHT_TURN = 4,
    EV_IR_LEFT = 5, EV_IR_RIGHT = 6, EV_INVERTED_ON = 7, EV_INVERTED_OFF = 8;
  const JT_NONE = 0, JT_LEFT_CORNER = 1, JT_RIGHT_CORNER = 2, JT_LEFT_BRANCH = 3,
    JT_RIGHT_BRANCH = 4, JT_T = 5, JT_CROSS = 6, JT_BOX = 7;
  const JUNCTION_IR_EARLY_MS = 150;
  // 5 and 6 were the removed wait steps (an old route with one finishes there).
  const ACT_LEFT = 1, ACT_RIGHT = 2, ACT_STRAIGHT = 3, ACT_UTURN = 4, ACT_FINISH = 7;
  const JUNCTION_TIMEOUT_MS = 1500;
  const REVERSE_MS = 250;
  const TURN_LEAVE_MIN_MS = 80;
  const UTURN_LEAVE_MIN_MS = 300;
  const RS_FOLLOW = 0, RS_JUNCTION = 1, RS_TURN_FWD = 2, RS_TURN_LEAVE = 3,
    RS_TURN_FIND = 4, RS_REVERSE = 5;
  const D_FILTER_TAU = [0.0, 0.008, 0.020];
  const CURVE_DEAD_BAND = 0.5, CURVE_FULL_ERROR = 2.5, CURVE_SLOW_RATE = 8.0,
    CURVE_RECOVER_RATE = 1.6, CURVE_MAX_DT = 0.05;
  const RAMP_START = 0.5;
  const TEN_POW = [1, 10, 100, 1000, 10000];

  // Same text as the app's activity list (activityCode()).
  const ACTIVITY = [
    'Stopped',
    'Sharp turn: spinning LEFT until the QTR sees the line near the center',
    'Sharp turn: spinning RIGHT until the QTR sees the line near the center',
    'IR turn: turning LEFT until the IR sees the line again',
    'IR turn: turning RIGHT until the IR sees the line again',
    'Turning LEFT (junction step or corner)',
    'Turning RIGHT (junction step, corner or U-turn)',
    'Crossing a junction (driving straight to see what it is)',
    'Route: waiting in a box',
    'Following the line (PID)',
    'Line disappeared: driving straight to check if it ended',
  ];

  const idiv = (a, b) => Math.trunc(a / b);
  const constrain = (v, lo, hi) => (v < lo ? lo : v > hi ? hi : v);

  class Firmware {
    // io: {
    //   readQtr(s)  -> raw 12-bit reading of logical sensor s (0 = robot's left)
    //   readIr(left) -> true when that side IR module outputs "black" (HIGH)
    //   motors(left, right) -> PWM -255..255 after trim
    //   log(text), led(r, g, b) (optional)
    // }
    constructor(io) {
      this.io = io;
      this.timeUs = 10000000;          // start at 10 s like a robot that has been on a while
      this.params = PARAM_DEFS.map(d => d[2]);
      this.kpVal = 40; this.kpDiv = 0;
      this.kiVal = 0; this.kiDiv = 0;
      this.kdVal = 1; this.kdDiv = 0;
      this.Kp = 0; this.Ki = 0; this.Kd = 0;
      this.baseSpeed = DEFAULT_BASE_SPEED;
      this.maxSpeed = DEFAULT_MAX_SPEED;
      this.ruleFlags = RULE_KEEP_OLD_CAL;
      this.pivotSpeed = DEFAULT_PIVOT_SPEED;
      this.turnDelayMs = 100;
      this.route = [];
      this.routeLen = 0;
      // Calibration (per logical sensor): set by the simulator.
      this.white = new Array(8).fill(300);
      this.black = new Array(8).fill(3000);
      this.calOk = true;
      this.resetState();
      this.updatePID();
    }

    resetState() {
      this.lastEdge = 0; this.pivotDir = 0; this.pivotStartMs = 0;
      this.pivotSource = SRC_SHARP; this.pivotLeftLine = false;
      this.irLeftActive = false; this.irRightActive = false;
      this.irLeftRose = false; this.irRightRose = false;
      this.cycleIrLeftRose = false; this.cycleIrRightRose = false;
      this.irFiltL = { state: false, raw: false, sinceUs: 0 };
      this.irFiltR = { state: false, raw: false, sinceUs: 0 };
      this.irLeftRiseMs = 0; this.irRightRiseMs = 0;
      if (this.irInvertedPrev === undefined) this.irInvertedPrev = false;   // static in the firmware: survives STOP/START
      this.irEdge = 0; this.sharpIrEdge = 0; this.sharpIrWhiteMs = 0;
      this.lineInverted = false; this.invertPatternSinceMs = 0;
      this.counters = this.newCounters();
      this.ircPending = false;
      this.flagGap = this.flagJunction = this.flagLeftTurn = this.flagRightTurn = false;
      this.flagIrLeft = this.flagIrRight = false;
      this.lineWasLost = false;
      this.jActive = false; this.jLeft = false; this.jRight = false; this.jBoxReported = false;
      this.jLooking = false; this.jIrL = false; this.jIrR = false; this.jLookStartMs = 0;
      this.jWideCount = 0; this.jClearCount = 0; this.jStartMs = 0; this.jAllDarkSinceMs = 0;
      this.jDoneType = JT_NONE; this.jDoneStraight = false;
      this.lastJunctionType = JT_NONE; this.junctionSeq = 0;
      this.deadEndArmed = false; this.deadEndChecking = false;
      this.deadEndArmMs = 0; this.deadEndLostMs = 0; this.lastLinePos = 3500;
      this.routeIdx = 0; this.routeState = RS_FOLLOW;
      this.routeStateMs = 0; this.armedSinceMs = 0;
      this.routeArmed = false; this.turnIsUTurn = false; this.turnDir = 0;
      this.robotOn = false; this.standaloneMode = false;
      this.smoothReady = false; this.pidLast = false;
      this.startPulseActive = false; this.startPulseAtMs = 0;
      this.lastError = 0; this.pidLineSeen = false; this.dTerm = 0;
      this.controlCycle = 0; this.pidCycle = 0;
      this.lastSeenSide = 1.0; this.iTerm = 0; this.lastUs = 0;
      this.lastMotorLeft = 0; this.lastMotorRight = 0;
      this.curveFactor = 1.0; this.rampFactor = 1.0; this.startFactor = 1.0;
      this.smoothCal = new Array(8).fill(0);
      this.lastProcessed = new Array(8).fill(0);
      this.lastProcessedPos = -1;
      this.lastErrorShown = 0;
    }

    newCounters() {
      return { irLeft: 0, irRight: 0, junctions: 0, leftTurns: 0, rightTurns: 0, gaps: 0,
        inversions: 0, tJunctions: 0, leftTs: 0, rightTs: 0, crosses: 0 };
    }

    millis() { return Math.floor(this.timeUs / 1000); }
    micros() { return this.timeUs; }
    log(text) { if (this.io.log) this.io.log(text); }
    showLED(r, gr, b) { if (this.io.led) this.io.led(r, gr, b); }

    updatePID() {
      this.Kp = this.kpVal / TEN_POW[this.kpDiv];
      this.Ki = this.kiVal / TEN_POW[this.kiDiv];
      this.Kd = this.kdVal / TEN_POW[this.kdDiv];
      if (this.Ki === 0) this.iTerm = 0;
    }

    maxPwm() { return idiv(this.maxSpeed * 255, 100); }
    basePwm() { return idiv(Math.min(this.baseSpeed, this.maxSpeed) * 255, 100); }

    updateCurveFactor(error, lineSeen, dt) {
      const minFactor = this.params[P.CURVE_SPEED] / 100;
      let target = this.curveFactor;
      if (lineSeen) {
        let t = (Math.abs(error) - CURVE_DEAD_BAND) / (CURVE_FULL_ERROR - CURVE_DEAD_BAND);
        t = constrain(t, 0, 1);
        target = 1 - t * (1 - minFactor);
      }
      dt = constrain(dt, 0, CURVE_MAX_DT);
      if (target < this.curveFactor) this.curveFactor = Math.max(target, this.curveFactor - CURVE_SLOW_RATE * dt);
      else this.curveFactor = Math.min(target, this.curveFactor + CURVE_RECOVER_RATE * dt);
      this.curveFactor = constrain(this.curveFactor, minFactor, 1);
    }

    restartRamp() { this.rampFactor = this.params[P.ACCEL] ? RAMP_START : 1.0; }

    updateRamp(lineSeen, dt) {
      if (!lineSeen) return;
      dt = constrain(dt, 0, CURVE_MAX_DT);
      const rampS = this.params[P.ACCEL] * 0.1;
      this.rampFactor = Math.min(1, this.rampFactor + (1 - RAMP_START) / rampS * dt);
    }

    sensorOn(s) { return (this.params[P.SENSOR_OFF] & (1 << s)) === 0; }
    workingSensor(from, step) {
      for (let s = from; s >= 0 && s < 8; s += step) if (this.sensorOn(s)) return s;
      return constrain(from, 0, 7);
    }
    workingCount() { let n = 0; for (let s = 0; s < 8; ++s) if (this.sensorOn(s)) n++; return n; }

    setMotors(left, right) {
      left = constrain(idiv(left * this.params[P.LEFT_TRIM], 100), -255, 255);
      right = constrain(idiv(right * this.params[P.RIGHT_TRIM], 100), -255, 255);
      this.lastMotorLeft = left; this.lastMotorRight = right;
      this.io.motors(left, right);
    }

    stopRobot() {
      this.startPulseActive = false;
      this.deadEndArmed = false;
      this.deadEndChecking = false;
      this.pivotDir = 0;
      this.lastEdge = 0;
      this.routeState = RS_FOLLOW;
      this.robotOn = false;
      this.standaloneMode = false;
      this.pidLast = false;
      this.iTerm = 0;
      this.setMotors(0, 0);
    }

    startRobot(standalone) {
      if (!this.calOk) return false;
      this.robotOn = true;
      this.standaloneMode = !!standalone;
      this.pidLast = false;
      this.iTerm = 0;
      this.lastUs = this.micros();
      this.startPulseAtMs = this.millis();
      this.startPulseActive = START_PULSE_MS > 0;
      if (this.ruleFlags & RULE_ROUTE) this.routeReset();
      this.resetCounters();
      this.smoothReady = false;
      this.curveFactor = 1.0;
      this.startFactor = 0.0;
      this.restartRamp();
      this.lineInverted = this.params[P.INVERT_MODE] === 2;
      if (this.startPulseActive) this.setMotors(this.maxPwm(), this.maxPwm());
      return true;
    }

    // ---------------- Uneven floor: smoothing + relative black ----------------
    applySmoothing(v) {
      const k = this.params[P.SMOOTH];
      if (k === 0 || !this.smoothReady) {
        for (let s = 0; s < 8; ++s) {
          this.smoothCal[s] = this.sensorOn(s) ? v[s] : 0;
          if (!this.sensorOn(s)) v[s] = 0;
        }
        this.smoothReady = true;
        return;
      }
      for (let s = 0; s < 8; ++s) {
        if (!this.sensorOn(s)) { this.smoothCal[s] = 0; v[s] = 0; continue; }
        this.smoothCal[s] += idiv(v[s] - this.smoothCal[s], k + 1);
        v[s] = this.smoothCal[s];
      }
    }

    applyRelative(v) {
      if (!this.params[P.RELATIVE]) return;
      let lo = 1000, hi = 0;
      for (let s = 0; s < 8; ++s) {
        if (!this.sensorOn(s)) continue;
        lo = Math.min(lo, v[s]);
        hi = Math.max(hi, v[s]);
      }
      if (hi - lo < this.params[P.REL_CONTRAST] * 10) return;
      for (let s = 0; s < 8; ++s) if (this.sensorOn(s)) v[s] = idiv((v[s] - lo) * 1000, hi - lo);
    }

    linePosition(v) {
      let weighted = 0, total = 0;
      for (let s = 0; s < 8; ++s) {
        if (!this.sensorOn(s)) continue;
        if (v[s] > 250) { weighted += (v[s] - 250) * s; total += v[s] - 250; }
      }
      return [weighted, total];
    }

    // ---------------- Events, counters and flags ----------------
    robotEvent(ev) {
      const c = this.counters;
      switch (ev) {
        case EV_GAP: if (c.gaps < 255) c.gaps++; this.flagGap = true; break;
        case EV_JUNCTION: if (c.junctions < 255) c.junctions++; this.flagJunction = true; break;
        case EV_LEFT_TURN: if (c.leftTurns < 255) c.leftTurns++; this.flagLeftTurn = true; break;
        case EV_RIGHT_TURN: if (c.rightTurns < 255) c.rightTurns++; this.flagRightTurn = true; break;
        case EV_IR_LEFT: if (c.irLeft < 65535) c.irLeft++; this.flagIrLeft = true; break;
        case EV_IR_RIGHT: if (c.irRight < 65535) c.irRight++; this.flagIrRight = true; break;
        case EV_INVERTED_ON:
        case EV_INVERTED_OFF: if (c.inversions < 255) c.inversions++; break;
      }
      // IR count rule (route OFF): the chosen IR counter reached the set number.
      const side = this.params[P.IRC_SIDE];
      if (this.robotOn && side !== 0 && !(this.ruleFlags & RULE_ROUTE) &&
          ((ev === EV_IR_LEFT && side === 1 && c.irLeft === this.params[P.IRC_COUNT]) ||
           (ev === EV_IR_RIGHT && side === 2 && c.irRight === this.params[P.IRC_COUNT])))
        this.ircPending = true;
    }

    resetCounters() {
      this.counters = this.newCounters();
      this.flagGap = this.flagJunction = this.flagLeftTurn = this.flagRightTurn = false;
      this.flagIrLeft = this.flagIrRight = false;
      this.lineWasLost = false;
      this.resetJunction();
      this.lastJunctionType = JT_NONE;
      this.irEdge = 0;
      this.sharpIrEdge = 0;
      this.irLeftRose = this.irRightRose = false;
      this.cycleIrLeftRose = this.cycleIrRightRose = false;
      this.ircPending = false;
    }

    irCountRuleTurn() {
      const a = this.params[P.IRC_ACTION];
      this.log('IR count rule: ' + (this.params[P.IRC_SIDE] === 1 ? 'IR-L' : 'IR-R') + ' detection ' +
        this.params[P.IRC_COUNT] + ' -> ' + (a === 1 ? 'turn left' : a === 2 ? 'turn right' : 'U-turn'));
      this.resetJunction();
      if (a === 3) this.routeStartTurn(1, true);
      else this.routeStartTurn(a === 1 ? -1 : 1, false);
    }

    activityCode() {
      if (!this.robotOn) return 0;
      if (this.pivotDir !== 0) return this.pivotSource === SRC_IR ? (this.pivotDir < 0 ? 3 : 4) : (this.pivotDir < 0 ? 1 : 2);
      const rs = this.routeState;
      if (rs === RS_TURN_FWD || rs === RS_TURN_LEAVE || rs === RS_TURN_FIND || rs === RS_REVERSE)
        return this.turnDir < 0 ? 5 : 6;
      if (this.jActive || rs === RS_JUNCTION) return 7;
      if (this.deadEndChecking) return 10;
      return 9;
    }

    // ---------------- Side IR ----------------
    irFilterUpdate(f, black, nowUs) {
      const stableUs = this.params[P.IR_STABLE] * 1000;
      if (black !== f.raw) { f.raw = black; f.sinceUs = nowUs; }
      if (f.raw !== f.state && (nowUs - f.sinceUs) >= stableUs) {
        f.state = f.raw;
        return f.state;
      }
      return false;
    }

    updateIR() {
      const nowUs = this.micros();
      // White line: flipped like the QTR, so "active" = this IR sees the LINE.
      const seesLineL = this.io.readIr(true) !== this.lineInverted;
      const seesLineR = this.io.readIr(false) !== this.lineInverted;
      if (this.lineInverted !== this.irInvertedPrev) {
        this.irInvertedPrev = this.lineInverted;
        this.irFiltL = { state: seesLineL, raw: seesLineL, sinceUs: nowUs };
        this.irFiltR = { state: seesLineR, raw: seesLineR, sinceUs: nowUs };
        this.irLeftRose = this.irRightRose = false;
      }
      if (this.irFilterUpdate(this.irFiltL, seesLineL, nowUs)) {
        this.irLeftRose = true;
        this.irLeftRiseMs = this.millis();
        this.robotEvent(EV_IR_LEFT);
      }
      if (this.irFilterUpdate(this.irFiltR, seesLineR, nowUs)) {
        this.irRightRose = true;
        this.irRightRiseMs = this.millis();
        this.robotEvent(EV_IR_RIGHT);
      }
      this.irLeftActive = this.irFiltL.state;
      this.irRightActive = this.irFiltR.state;
    }

    // ---------------- Inverted line ----------------
    updateInversion(cal) {
      const mode = this.params[P.INVERT_MODE];
      if (mode !== 1) {
        const want = mode === 2;
        if (want !== this.lineInverted) {
          this.lineInverted = want;
          this.robotEvent(want ? EV_INVERTED_ON : EV_INVERTED_OFF);
        }
        return;
      }
      let dark = 0, light = 0;
      const thr = this.params[P.LINE_THRESHOLD] * 10;
      for (let s = 0; s < 8; ++s) {
        if (!this.sensorOn(s)) continue;
        if (cal[s] > thr) dark++; else light++;
      }
      const active = this.workingCount();
      if (active < 2) return;
      const requiredDark = Math.min(this.params[P.INVERT_DARK], active - 1);
      const pattern = dark >= requiredDark && light >= 1;
      const now = this.millis();
      if (!pattern) { this.invertPatternSinceMs = 0; return; }
      if (this.invertPatternSinceMs === 0) this.invertPatternSinceMs = now;
      if (now - this.invertPatternSinceMs >= this.params[P.INVERT_CONFIRM] * 10) {
        this.lineInverted = !this.lineInverted;
        this.invertPatternSinceMs = 0;
        this.log(this.lineInverted ? 'Inverted line detected: following a white line'
          : 'Normal line detected: following a black line');
        this.robotEvent(this.lineInverted ? EV_INVERTED_ON : EV_INVERTED_OFF);
      }
    }

    // ---------------- Junction detection ----------------
    junctionName(t) {
      switch (t) {
        case JT_LEFT_CORNER: return 'left corner';
        case JT_RIGHT_CORNER: return 'right corner';
        case JT_LEFT_BRANCH: return 'left T (left + straight)';
        case JT_RIGHT_BRANCH: return 'right T (right + straight)';
        case JT_T: return 'T junction';
        case JT_CROSS: return 'cross (+)';
        case JT_BOX: return 'box / stop zone';
        default: return 'none';
      }
    }

    reportJunction(type, straight) {
      this.jDoneType = type;
      this.jDoneStraight = straight;
      this.lastJunctionType = type;
      this.junctionSeq = (this.junctionSeq + 1) & 255;
      if (type === JT_LEFT_BRANCH || type === JT_RIGHT_BRANCH || type === JT_T || type === JT_CROSS)
        this.robotEvent(EV_JUNCTION);
      const c = this.counters;
      const key = type === JT_T ? 'tJunctions' : type === JT_LEFT_BRANCH ? 'leftTs'
        : type === JT_RIGHT_BRANCH ? 'rightTs' : type === JT_CROSS ? 'crosses' : null;
      if (key && c[key] < 255) c[key]++;
      this.log('Junction: ' + this.junctionName(type));
    }

    resetJunction() {
      this.jActive = false;
      this.jLooking = false;
      this.jWideCount = this.jClearCount = 0;
      this.jAllDarkSinceMs = 0;
      this.jDoneType = JT_NONE;
    }

    updateJunction(cal) {
      this.jDoneType = JT_NONE;
      if (this.pivotDir !== 0 || (this.routeState !== RS_FOLLOW && this.routeState !== RS_JUNCTION)) {
        this.resetJunction();
        return;
      }
      const thr = this.params[P.LINE_THRESHOLD] * 10;
      const d = new Array(8);
      let dark = 0;
      for (let i = 0; i < 8; ++i) { d[i] = this.sensorOn(i) && cal[i] > thr; if (d[i]) dark++; }
      const center = d[3] || d[4];
      const l1 = this.workingSensor(0, 1), l2 = this.workingSensor(l1 + 1, 1);
      const r1 = this.workingSensor(7, -1), r2 = this.workingSensor(r1 - 1, -1);
      const leftArm = d[l1] && d[l2] && center;
      const rightArm = d[r1] && d[r2] && center;
      const confirm = this.params[P.JUNCTION_CONFIRM];
      const now = this.millis();

      if (!this.jActive) {
        if (!leftArm && !rightArm) { this.jWideCount = 0; return; }
        if (this.jWideCount === 0) { this.jLeft = false; this.jRight = false; }
        this.jLeft = this.jLeft || leftArm;
        this.jRight = this.jRight || rightArm;
        if (++this.jWideCount < confirm) return;
        this.jActive = true;
        this.jLooking = false;
        this.jBoxReported = false;
        this.jClearCount = 0;
        this.jStartMs = now;
        this.jAllDarkSinceMs = 0;
        this.jIrL = this.irLeftActive;
        this.jIrR = this.irRightActive;
        this.log('Junction start: ' + (this.jLeft ? 'LEFT ' : '') + (this.jRight ? 'RIGHT' : ''));
        return;
      }

      this.jIrL = this.jIrL || this.irLeftActive;
      this.jIrR = this.jIrR || this.irRightActive;

      if (!this.jLooking) {
        this.jLeft = this.jLeft || leftArm;
        this.jRight = this.jRight || rightArm;
        if (dark >= Math.max(1, this.workingCount() - 1)) { if (this.jAllDarkSinceMs === 0) this.jAllDarkSinceMs = now; }
        else this.jAllDarkSinceMs = 0;
        if (!this.jBoxReported && this.jAllDarkSinceMs !== 0 &&
            now - this.jAllDarkSinceMs >= this.params[P.BOX_DETECT] * 10) {
          this.jBoxReported = true;
          this.reportJunction(JT_BOX, false);
        }
        const timedOut = now - this.jStartMs > JUNCTION_TIMEOUT_MS;
        const sideDark = d[l1] || d[r1];
        if (sideDark && !timedOut) { this.jClearCount = 0; return; }
        if (!timedOut && ++this.jClearCount < confirm) return;
        if (this.jBoxReported) { this.resetJunction(); return; }
        this.jLooking = true;
        this.jLookStartMs = now;
      }
      if (now - this.jLookStartMs < this.params[P.LOOKAHEAD] * 10) return;

      this.jActive = false;
      this.jLooking = false;
      this.jWideCount = 0;
      const straight = center;
      let left = this.jLeft, right = this.jRight;
      if (this.params[P.JUNCTION_USE_IR]) {
        const since = this.jStartMs - JUNCTION_IR_EARLY_MS;
        const irL = this.jIrL || (this.irLeftRiseMs - since) >= 0;
        const irR = this.jIrR || (this.irRightRiseMs - since) >= 0;
        if (straight) {
          left = left && irL;
          right = right && irR;
          if (!left && !right) { this.log('Side path not seen by IR: ignored (curve)'); return; }
        } else if (left && right) {
          if (irL && !irR) right = false;
          else if (irR && !irL) left = false;
        }
      }
      let type;
      if (left && right) type = straight ? JT_CROSS : JT_T;
      else if (straight) type = left ? JT_LEFT_BRANCH : JT_RIGHT_BRANCH;
      else type = left ? JT_LEFT_CORNER : JT_RIGHT_CORNER;
      this.reportJunction(type, straight);
    }

    updateLineEvents(cal, total) {
      this.updateJunction(cal);
      if (total === 0) {
        this.lineWasLost = true;
      } else {
        if (this.lineWasLost && this.pivotDir === 0 && this.routeState === RS_FOLLOW) this.robotEvent(EV_GAP);
        this.lineWasLost = false;
      }
    }

    // ---------------- Sharp-turn recovery ----------------
    startPivot(dir, source) {
      this.pivotDir = dir;
      this.pivotSource = source;
      this.pivotStartMs = this.millis();
      this.robotEvent(dir < 0 ? EV_LEFT_TURN : EV_RIGHT_TURN);
      this.log((source === SRC_IR ? 'IR turn' : 'Sharp turn') + ': pivoting ' + (dir < 0 ? 'left' : 'right'));
    }

    edgeTurnRules(cal, weighted, total) {
      const sharpOn = (this.ruleFlags & RULE_SHARP_TURN) !== 0;
      const irOn = false;   // the separate IR turn rule was removed from the firmware
      const leftRose = this.cycleIrLeftRose, rightRose = this.cycleIrRightRose;
      if (!sharpOn && !irOn) { this.pivotDir = 0; return false; }

      const seen = total > 0;
      const pos = seen ? idiv(weighted * 1000, total) : -1;
      const zone = this.params[P.EDGE_ZONE] * 100;

      if (this.pivotDir !== 0) {
        let found, timedOut;
        if (this.pivotSource === SRC_IR) {
          found = this.params[P.IR_END_SENSOR] === 1 ? (leftRose || rightRose)
            : (this.pivotDir < 0 ? leftRose : rightRose);
          timedOut = (this.millis() - this.pivotStartMs) > IR_TURN_FAILSAFE_MS;
        } else {
          if (!seen) this.pivotLeftLine = true;
          const window = this.params[P.SHARP_STOP] * 100;
          found = this.pivotLeftLine && seen &&
            (this.pivotDir < 0 ? pos >= 3500 - window : pos <= 3500 + window);
          timedOut = (this.millis() - this.pivotStartMs) > this.params[P.SHARP_TIMEOUT] * 100;
        }
        if (found || timedOut) {
          if (found) this.log('Turn finished (line position ' + pos + '), PID resumes');
          else this.log('Turn safety limit reached, PID resumes');
          this.pivotDir = 0;
          this.lastEdge = 0;
          this.irEdge = 0;
          this.sharpIrEdge = 0;
          this.pidLast = false;
          this.iTerm = 0;
          this.restartRamp();
          return false;
        }
        const speedPct = this.pivotSource === SRC_IR ? this.params[P.IR_SPEED] : this.pivotSpeed;
        const pwm = idiv(speedPct * 255, 100);
        this.setMotors(this.pivotDir < 0 ? -pwm : pwm, this.pivotDir < 0 ? pwm : -pwm);
        return true;
      }

      const leftEdge = seen && pos <= this.workingSensor(0, 1) * 1000 + zone;
      const rightEdge = seen && pos >= this.workingSensor(7, -1) * 1000 - zone;
      const centered = seen && Math.abs(pos - 3500) < Math.trunc(CENTERED_ERROR * 1000);

      if (sharpOn) {
        if (leftEdge) this.lastEdge = -1;
        else if (rightEdge) this.lastEdge = 1;
        else if (centered) this.lastEdge = 0;
        if (this.params[P.SHARP_USE_IR]) {
          const nowMs = this.millis();
          if (leftRose && !rightRose) { this.sharpIrEdge = -1; this.sharpIrWhiteMs = 0; }
          else if (rightRose && !leftRose) { this.sharpIrEdge = 1; this.sharpIrWhiteMs = 0; }
          if (this.irLeftActive || this.irRightActive) {
            this.sharpIrWhiteMs = 0;
          } else if (this.sharpIrEdge !== 0 && seen) {
            if (this.sharpIrWhiteMs === 0) this.sharpIrWhiteMs = nowMs;
            if (nowMs - this.sharpIrWhiteMs >= this.params[P.IR_MEMORY] * 10) this.sharpIrEdge = 0;
          }
          if ((this.sharpIrEdge < 0 && rightEdge) || (this.sharpIrEdge > 0 && leftEdge)) this.sharpIrEdge = 0;
        } else {
          this.sharpIrEdge = 0;
        }
      }
      if (irOn) {
        if (leftRose && !rightRose) this.irEdge = -1;
        else if (rightRose && !leftRose) this.irEdge = 1;
        else if (this.irLeftActive && !this.irRightActive) this.irEdge = -1;
        else if (this.irRightActive && !this.irLeftActive) this.irEdge = 1;
        else if (centered && !this.irLeftActive && !this.irRightActive) this.irEdge = 0;
      }

      if (irOn && this.params[P.IR_TRIGGER] === 1 && (leftRose !== rightRose)) {
        this.startPivot(leftRose ? -1 : 1, SRC_IR);
      } else if (!seen && sharpOn && (this.lastEdge !== 0 || this.sharpIrEdge !== 0)) {
        this.startPivot(this.sharpIrEdge !== 0 ? this.sharpIrEdge : this.lastEdge, SRC_SHARP);
      } else if (!seen && irOn && this.irEdge !== 0) {
        this.startPivot(this.irEdge, SRC_IR);
      } else {
        return false;
      }
      this.pivotLeftLine = !seen;
      const speedPct = this.pivotSource === SRC_IR ? this.params[P.IR_SPEED] : this.pivotSpeed;
      const pwm = idiv(speedPct * 255, 100);
      this.setMotors(this.pivotDir < 0 ? -pwm : pwm, this.pivotDir < 0 ? pwm : -pwm);
      return true;
    }

    // ---------------- Competition route ----------------
    routeReset() {
      this.routeIdx = 0;
      this.routeState = RS_FOLLOW;
      this.routeArmed = false;
      this.armedSinceMs = 0;
      this.showLED(0, 0, 0);
      this.log('Route mode: ' + this.routeLen + ' steps');
    }

    enterRouteState(state) { this.routeState = state; this.routeStateMs = this.millis(); }

    routeBackToFollow() {
      this.enterRouteState(RS_FOLLOW);
      this.routeArmed = false;
      this.armedSinceMs = 0;
      this.pidLast = false;
      this.iTerm = 0;
    }

    routeStartTurn(dir, uturn) {
      this.deadEndArmed = false;
      this.deadEndChecking = false;
      if (!uturn) this.robotEvent(dir < 0 ? EV_LEFT_TURN : EV_RIGHT_TURN);
      this.turnDir = dir;
      this.turnIsUTurn = uturn;
      this.enterRouteState(uturn ? RS_REVERSE : RS_TURN_FWD);
    }

    routeFinish() {
      this.log('Route finished');
      this.stopRobot();
      if (this.io.finished) this.io.finished('Route finished');
    }

    routeFail(why) {
      this.log('Route stopped: ' + why);
      this.stopRobot();
      if (this.io.finished) this.io.finished('Route stopped: ' + why);
    }

    routeNextStep(straightAhead) {
      if (this.routeIdx >= this.routeLen) {
        if (straightAhead) this.routeBackToFollow();
        else this.routeFinish();
        return;
      }
      const step = this.route[this.routeIdx++];
      const act = step >> 4;
      this.log('Route step ' + this.routeIdx + '/' + this.routeLen + ': action ' + act);
      switch (act) {
        case ACT_LEFT: this.routeStartTurn(-1, false); break;
        case ACT_RIGHT: this.routeStartTurn(1, false); break;
        case ACT_STRAIGHT: this.routeBackToFollow(); break;
        case ACT_UTURN: this.routeStartTurn(1, true); break;
        default: this.routeFinish(); break;   // finish (and old wait steps)
      }
    }

    // Junction rule (route OFF, P_JUNCTION_PREFER): chosen side if it exists,
    // otherwise straight, otherwise the other side.
    junctionRuleTurn(type, straight) {
      const hasLeft = type === JT_LEFT_BRANCH || type === JT_T || type === JT_CROSS;
      const hasRight = type === JT_RIGHT_BRANCH || type === JT_T || type === JT_CROSS;
      const preferLeft = this.params[P.JUNCTION_PREFER] === 1;
      if (type === JT_BOX) { this.routeBackToFollow(); return; }
      if (preferLeft ? hasLeft : hasRight) {
        this.log('Junction rule: ' + (preferLeft ? 'left' : 'right'));
        this.routeStartTurn(preferLeft ? -1 : 1, false);
      } else if (straight) {
        this.log('Junction rule: straight (no path on the chosen side)');
        this.routeBackToFollow();
      } else {
        this.log('Junction rule: ' + (preferLeft ? 'right' : 'left') + ' (only way)');
        this.routeStartTurn(preferLeft ? 1 : -1, false);
      }
    }

    junctionRuleOn() {
      return !(this.ruleFlags & RULE_ROUTE) &&
        (this.params[P.JUNCTION_PREFER] === 1 || this.params[P.JUNCTION_PREFER] === 2);
    }

    routeStep(cal, total) {
      const thr = this.params[P.LINE_THRESHOLD] * 10;
      const d = new Array(8);
      for (let s = 0; s < 8; ++s) d[s] = this.sensorOn(s) && cal[s] > thr;
      const center = d[3] || d[4];
      const l1 = this.workingSensor(0, 1), r1 = this.workingSensor(7, -1);
      const leftSide = d[l1] && d[this.workingSensor(l1 + 1, 1)];
      const rightSide = d[r1] && d[this.workingSensor(r1 - 1, -1)];
      const now = this.millis();
      const inState = now - this.routeStateMs;
      const fwd = this.basePwm();
      const spin = idiv(this.pivotSpeed * 255, 100);
      const armMs = this.params[P.ARM] * 10;
      const turnTimeout = this.params[P.TURN_TIMEOUT] * 100;

      switch (this.routeState) {
        case RS_FOLLOW:
        case RS_JUNCTION:
          if (!this.routeArmed) {
            if (center && !leftSide && !rightSide) {
              if (this.armedSinceMs === 0) this.armedSinceMs = now;
              if (now - this.armedSinceMs >= armMs) this.routeArmed = true;
            } else {
              this.armedSinceMs = 0;
            }
            return false;
          }
          if (this.jDoneType === JT_LEFT_CORNER || this.jDoneType === JT_RIGHT_CORNER) {
            const dir = this.jDoneType === JT_LEFT_CORNER ? -1 : 1;
            if (!(this.ruleFlags & RULE_ROUTE)) {
              // Junction rule: a corner is not a junction; PID / sharp turn take it.
              this.lastSeenSide = dir;
              if (this.ruleFlags & RULE_SHARP_TURN) this.lastEdge = dir;
              this.deadEndArmed = false;
              this.deadEndChecking = false;
              this.robotEvent(dir < 0 ? EV_LEFT_TURN : EV_RIGHT_TURN);
              this.routeBackToFollow();
              return false;
            }
            this.routeStartTurn(dir, false);   // route: only one way, no step used
            return true;
          }
          if (this.jDoneType !== JT_NONE) {
            if (this.ruleFlags & RULE_ROUTE) this.routeNextStep(this.jDoneStraight);
            else this.junctionRuleTurn(this.jDoneType, this.jDoneStraight);
            return this.routeState !== RS_FOLLOW || !this.robotOn;
          }
          if (this.jActive) {
            if (this.routeState !== RS_JUNCTION) this.enterRouteState(RS_JUNCTION);
            this.setMotors(fwd, fwd);
            return true;
          }
          if (this.routeState === RS_JUNCTION) this.enterRouteState(RS_FOLLOW);
          return false;

        case RS_REVERSE:
          if (inState < REVERSE_MS) { this.setMotors(-fwd, -fwd); return true; }
          this.enterRouteState(RS_TURN_LEAVE);
          return true;

        case RS_TURN_FWD:
          if (inState < this.turnDelayMs) { this.setMotors(fwd, fwd); return true; }
          this.enterRouteState(RS_TURN_LEAVE);
          return true;

        case RS_TURN_LEAVE: {
          this.setMotors(this.turnDir < 0 ? -spin : spin, this.turnDir < 0 ? spin : -spin);
          const minLeave = this.turnIsUTurn ? UTURN_LEAVE_MIN_MS : TURN_LEAVE_MIN_MS;
          if (!center && inState >= minLeave) this.enterRouteState(RS_TURN_FIND);
          else if (inState > turnTimeout) this.routeFail('could not leave the line');
          return true;
        }

        case RS_TURN_FIND:
          if (center) {
            this.lastSeenSide = this.turnDir;
            this.restartRamp();
            this.routeBackToFollow();
            return false;
          }
          this.setMotors(this.turnDir < 0 ? -spin : spin, this.turnDir < 0 ? spin : -spin);
          if (inState > turnTimeout) this.routeFail('line not found after turn');
          return true;

      }
      return false;
    }

    // ---------------- Line ends (dead end) ----------------
    deadEndRule(weighted, total) {
      const action = this.params[P.DEAD_END_ACTION];
      if (action === 3 || this.routeState !== RS_FOLLOW || this.pivotDir !== 0 || this.jActive) {
        this.deadEndChecking = false;
        return false;
      }
      const now = this.millis();
      const armMs = this.params[P.ARM] * 10;
      if (total > 0) {
        this.lastLinePos = idiv(weighted * 1000, total);
        if (Math.abs(this.lastLinePos - 3500) <= 1500) {
          if (this.deadEndArmMs === 0) this.deadEndArmMs = now;
          if (now - this.deadEndArmMs >= armMs) this.deadEndArmed = true;
        } else {
          this.deadEndArmMs = 0;
        }
        this.deadEndChecking = false;
        return false;
      }
      this.deadEndArmMs = 0;
      if (!this.deadEndArmed || Math.abs(this.lastLinePos - 3500) > 1500) return false;
      if (!this.deadEndChecking) { this.deadEndChecking = true; this.deadEndLostMs = now; }
      if (now - this.deadEndLostMs < this.params[P.DEAD_END_CONFIRM] * 10) {
        this.setMotors(this.basePwm(), this.basePwm());
        return true;
      }
      this.deadEndChecking = false;
      this.deadEndArmed = false;
      if (action === 1) {
        this.log('Line ended: stop');
        this.stopRobot();
        if (this.io.finished) this.io.finished('Line ended: stopped');
        return true;
      }
      if (action === 2 && (this.ruleFlags & RULE_ROUTE)) {
        this.log('Line ended: next route step');
        this.routeNextStep(false);
        return true;
      }
      this.log('Line ended: U-turn');
      this.routeStartTurn(1, true);
      return true;
    }

    // ---------------- One pass of loop() ----------------
    // The simulator calls this every 1 ms of simulated time (the real loop runs
    // faster; the control part still runs every CONTROL_PERIOD_US).
    loopPass() {
      this.updateIR();
      if (!this.calOk || !this.robotOn) return;

      if (this.startPulseActive) {
        if (this.millis() - this.startPulseAtMs < START_PULSE_MS) return;
        this.startPulseActive = false;
        this.pidLast = false;
        this.lastUs = this.micros();
        this.log('Startup pulse complete; PID mode entered');
        return;
      }

      const nowUs = this.micros();
      if (nowUs - this.lastUs < CONTROL_PERIOD_US) return;
      const dt = (nowUs - this.lastUs) * 1e-6;
      this.lastUs = nowUs;
      this.controlCycle++;
      this.cycleIrLeftRose = this.irLeftRose;
      this.cycleIrRightRose = this.irRightRose;
      this.irLeftRose = this.irRightRose = false;

      const calibrated = new Array(8);
      for (let s = 0; s < 8; ++s) {
        if (!this.sensorOn(s)) { calibrated[s] = 0; continue; }
        const raw = this.io.readQtr(s);
        const span = this.black[s] - this.white[s];
        calibrated[s] = constrain(idiv((raw - this.white[s]) * 1000, span), 0, 1000);
        if (this.lineInverted) calibrated[s] = 1000 - calibrated[s];
      }
      this.applySmoothing(calibrated);
      this.applyRelative(calibrated);
      const [weighted, total] = this.linePosition(calibrated);
      for (let s = 0; s < 8; ++s) this.lastProcessed[s] = calibrated[s];
      this.lastProcessedPos = total > 0 ? idiv(weighted * 1000, total) : -1;

      this.updateInversion(calibrated);
      this.updateLineEvents(calibrated, total);
      if (this.ircPending && this.pivotDir === 0 && (this.routeState === RS_FOLLOW || this.routeState === RS_JUNCTION)) {
        this.ircPending = false;
        if (!(this.ruleFlags & RULE_ROUTE)) this.irCountRuleTurn();
      }

      if ((this.ruleFlags & RULE_ROUTE) || this.junctionRuleOn()) {
        if (this.routeStep(calibrated, total)) return;
        if (!this.robotOn) return;
        if (this.routeState === RS_FOLLOW && !this.jActive &&
            this.edgeTurnRules(calibrated, weighted, total)) return;
        if (this.deadEndRule(weighted, total)) return;
      } else {
        if (this.routeState !== RS_FOLLOW && this.routeState !== RS_JUNCTION) {
          if (this.routeStep(calibrated, total)) return;
          if (!this.robotOn) return;
        }
        if (this.edgeTurnRules(calibrated, weighted, total)) return;
        if (this.deadEndRule(weighted, total)) return;
      }

      let error;
      if (total > 0) {
        error = weighted / total - 3.5;
        if (error > 0.25) this.lastSeenSide = 1.0;
        else if (error < -0.25) this.lastSeenSide = -1.0;
      } else {
        error = 3.5 * this.lastSeenSide;
        this.iTerm = 0;
      }
      this.lastErrorShown = error;

      const lineSeen = total > 0;
      if (!this.pidLast || lineSeen !== this.pidLineSeen || this.pidCycle + 1 !== this.controlCycle) {
        this.lastError = error;
        this.dTerm = 0;
      }
      this.pidLineSeen = lineSeen;
      this.pidCycle = this.controlCycle;
      if (this.Ki === 0) this.iTerm = 0;
      else if (total > 0) this.iTerm = constrain(this.iTerm + this.Ki * error * dt, -40, 40);

      const rawD = (error - this.lastError) / dt;
      const dFilter = Math.min(this.params[P.D_FILTER], 2);
      if (dFilter === 0) {
        this.dTerm = rawD;
      } else {
        const tau = D_FILTER_TAU[dFilter];
        this.dTerm += (dt / (tau + dt)) * (rawD - this.dTerm);
      }
      let correction = this.Kp * error + this.iTerm + this.Kd * this.dTerm;
      this.lastError = error;
      this.pidLast = true;

      const MAX_PWM = this.maxPwm();
      let BASE_PWM = this.basePwm();
      let cruise = 1.0;
      if (this.params[P.CURVE_SLOW]) {
        this.updateCurveFactor(error, lineSeen, dt);
        cruise = this.curveFactor;
      } else {
        this.curveFactor = 1.0;
      }
      if (this.params[P.ACCEL]) {
        this.updateRamp(lineSeen, dt);
        cruise = Math.min(cruise, this.rampFactor);
      } else {
        this.rampFactor = 1.0;
      }
      if (this.startFactor < 1) {
        this.startFactor = Math.min(1, this.startFactor + constrain(dt, 0, CURVE_MAX_DT) / SOFT_START_S);
        cruise = Math.min(cruise, this.startFactor);
      }
      if (this.params[P.CURVE_SLOW] || this.params[P.ACCEL] || cruise < 1) BASE_PWM = Math.round(BASE_PWM * cruise);
      correction = constrain(correction, -2 * MAX_PWM, 2 * MAX_PWM);
      let left = BASE_PWM + Math.trunc(correction);
      let right = BASE_PWM - Math.trunc(correction);
      if (left > MAX_PWM) { right -= left - MAX_PWM; left = MAX_PWM; }
      if (right > MAX_PWM) { left -= right - MAX_PWM; right = MAX_PWM; }
      left = constrain(left, -MAX_PWM, MAX_PWM);
      right = constrain(right, -MAX_PWM, MAX_PWM);
      this.setMotors(left, right);
    }
  }

  g.LFRFirmware = {
    Firmware, P, PARAM_COUNT, PARAM_DEFS, ACTIVITY,
    RULE_SHARP_TURN, RULE_KEEP_OLD_CAL, RULE_ROUTE,
    ACT_LEFT, ACT_RIGHT, ACT_STRAIGHT, ACT_UTURN, ACT_FINISH,
    JT: { JT_NONE, JT_LEFT_CORNER, JT_RIGHT_CORNER, JT_LEFT_BRANCH, JT_RIGHT_BRANCH, JT_T, JT_CROSS, JT_BOX },
  };
})(typeof window !== 'undefined' ? window : globalThis);
