// LineForge LFR simulator: robot body, motors, sensors and scoring.
// Works without a browser (used by the Node tests too).
(function (g) {
  'use strict';

  const DEFAULT_ROBOT = {
    wheelBase: 130,        // mm between the two wheel centres
    sensorForward: 70,     // mm from the wheel axle to the QTR sensor row
    sensorPitch: 9.525,    // mm between QTR-8A sensors
    sensorSpot: 3,         // mm radius each sensor "sees"
    irForward: 40,         // mm from the axle to the side IR sensors
    irSide: 55,            // mm from the centre line to each side IR
    topSpeed: 1200,        // mm/s of a wheel at 100 % PWM (motor RPM x wheel circumference)
    motorLag: 50,          // ms: how fast a wheel reaches a new speed (inertia)
    deadband: 6,           // % PWM below which the wheel does not turn
    leftStrength: 100,     // % : real motors are never identical; trim fixes this
    rightStrength: 100,
    noise: 2,              // % of the white-black range, random on every reading
    rawWhite: 350,         // 12-bit ADC on the white tape
    rawBlack: 3200,        // 12-bit ADC on the black floor
    length: 170, width: 150,  // chassis outline for drawing only (limit: 254 x 254 mm)
  };

  // Standard normal random number (Box-Muller).
  function gauss() {
    let u = 0, v = 0;
    while (u === 0) u = Math.random();
    while (v === 0) v = Math.random();
    return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v);
  }

  class World {
    constructor(track, robotCfg, Firmware) {
      this.track = track;
      this.cfg = Object.assign({}, DEFAULT_ROBOT, robotCfg || {});
      this.logs = [];
      this.onLog = null;
      this.onFinished = null;
      const self = this;
      this.fw = new Firmware({
        readQtr: s => self.readQtr(s),
        readIr: left => self.readIr(left),
        motors: (l, r) => { self.pwmL = l; self.pwmR = r; },
        log: t => self.log(t),
        led: (r, gr, b) => { self.led = [r, gr, b]; },
        finished: why => { self.finishedWhy = why; if (self.onFinished) self.onFinished(why); },
      });
      this.reset();
    }

    log(text) {
      const t = ((this.simMs) / 1000).toFixed(2);
      const line = t + ' s  ' + text;
      this.logs.push(line);
      if (this.logs.length > 400) this.logs.shift();
      if (this.onLog) this.onLog(line);
    }

    setTrack(track) { this.track = track; this.reset(); }

    reset(start) {
      const s = start || this.track.start;
      this.x = s.x; this.y = s.y; this.h = s.h;
      this.vL = 0; this.vR = 0;
      this.pwmL = 0; this.pwmR = 0;
      this.simMs = 0;
      this.runMs = 0;
      this.distance = 0;
      this.trail = [];
      this.offTrack = 0;          // number of times the robot left the track
      this.offNow = false;
      this.offSinceMs = 0;
      this.laps = [];
      this.lapStartMs = 0;
      this.awayFromStart = false;
      this.finishedWhy = '';
      this.led = [0, 40, 0];
      this.startPose = { x: s.x, y: s.y, h: s.h };
      this.fw.stopRobot();
      this.fw.resetState();
      this.fw.updatePID();
      this.calibrate();
    }

    // Like a good calibration: white tape and black floor, both seen fully.
    calibrate() {
      for (let s = 0; s < 8; s++) {
        this.fw.white[s] = this.cfg.rawWhite;
        this.fw.black[s] = this.cfg.rawBlack;
      }
      this.fw.calOk = true;
    }

    start() {
      this.finishedWhy = '';
      this.runMs = 0;
      this.lapStartMs = this.simMs;
      this.awayFromStart = false;
      return this.fw.startRobot(false);
    }

    stop() { this.fw.stopRobot(); }

    // Robot-frame point (forward f, right r) -> world point.
    toWorld(f, r) {
      const c = Math.cos(this.h), s = Math.sin(this.h);
      return [this.x + f * c - r * s, this.y + f * s + r * c];
    }

    sensorPoints() {
      const pts = [];
      for (let s = 0; s < 8; s++) pts.push(this.toWorld(this.cfg.sensorForward, (s - 3.5) * this.cfg.sensorPitch));
      return pts;
    }

    irPoints() {
      return [this.toWorld(this.cfg.irForward, -this.cfg.irSide), this.toWorld(this.cfg.irForward, this.cfg.irSide)];
    }

    // Average brightness over a small spot (centre + 4 points).
    spotLum(x, y, r) {
      const t = this.track;
      return (t.lum(x, y) * 2 + t.lum(x + r, y) + t.lum(x - r, y) + t.lum(x, y + r) + t.lum(x, y - r)) / 6;
    }

    // QTR-8A analogue reading: high = dark (black), low = light (white tape).
    readQtr(s) {
      const [x, y] = this.toWorld(this.cfg.sensorForward, (s - 3.5) * this.cfg.sensorPitch);
      const darkness = 1 - this.spotLum(x, y, this.cfg.sensorSpot) / 255;
      const span = this.cfg.rawBlack - this.cfg.rawWhite;
      // Map the track's darkness range (white tape .. black floor) onto the raw range.
      const lo = 1 - Math.max(this.track.lineLum, this.track.floorLum) / 255;
      const hi = 1 - Math.min(this.track.lineLum, this.track.floorLum) / 255;
      const k = (darkness - lo) / (hi - lo);
      // noise: bell-curve spread, or exactly +/- noise % when cfg.noiseUniform is set
      const n = this.cfg.noiseUniform ? (Math.random() * 2 - 1) : gauss();
      const raw = this.cfg.rawWhite + span * k + span * (this.cfg.noise / 100) * n;
      return Math.round(Math.min(4095, Math.max(0, raw)));
    }

    // Digital side IR module: HIGH ("black") when it sees a dark surface.
    // The firmware flips it for a white line (updateIR).
    readIr(left) {
      const [x, y] = this.toWorld(this.cfg.irForward, left ? -this.cfg.irSide : this.cfg.irSide);
      return this.spotLum(x, y, 2) < 128;
    }

    // One millisecond of simulated time.
    step() {
      const dt = 0.001;
      const c = this.cfg;
      const target = (pwm, strength) => {
        const f = Math.abs(pwm) / 255;
        const db = c.deadband / 100;
        const eff = f <= db ? 0 : (f - db) / (1 - db);
        return Math.sign(pwm) * eff * c.topSpeed * strength / 100;
      };
      const k = Math.min(1, dt * 1000 / Math.max(1, c.motorLag));
      this.vL += (target(this.pwmL, c.leftStrength) - this.vL) * k;
      this.vR += (target(this.pwmR, c.rightStrength) - this.vR) * k;
      const v = (this.vL + this.vR) / 2;
      const w = (this.vL - this.vR) / c.wheelBase;   // + = turning right (clockwise on screen)
      this.h += w * dt;
      this.x += v * Math.cos(this.h) * dt;
      this.y += v * Math.sin(this.h) * dt;
      this.distance += Math.abs(v) * dt;

      this.simMs += 1;
      this.fw.timeUs += 1000;
      this.fw.loopPass();

      if (this.fw.robotOn) {
        this.runMs += 1;
        this.score();
      }
      if (this.simMs % 20 === 0) {
        this.trail.push([this.x, this.y, this.fw.activityCode()]);
        if (this.trail.length > (this.trailMax || 3000)) this.trail.shift();
      }
    }

    // Off-track: the axle centre is more than offTrackMm from the line for
    // 100 ms. Lap: back within 100 mm of the start after going 600 mm away.
    score() {
      const offTrackMm = this.offTrackMm || 80;
      const d = this.track.lineDist(this.x, this.y);
      if (d > offTrackMm) {
        if (!this.offNow) {
          if (this.offSinceMs === 0) this.offSinceMs = this.simMs;
          if (this.simMs - this.offSinceMs >= 100) {
            this.offNow = true;
            this.offTrack++;
            this.log('OFF TRACK (+2 s penalty)');
          }
        }
      } else {
        this.offSinceMs = 0;
        this.offNow = false;
      }
      if (this.x < -200 || this.y < -200 || this.x > this.track.width + 200 || this.y > this.track.height + 200) {
        this.log('Robot left the arena: stopped');
        this.fw.stopRobot();
        this.finishedWhy = 'Left the arena';
        if (this.onFinished) this.onFinished(this.finishedWhy);
        return;
      }
      // A track may set its own finish (lapPoint / lapRadius), e.g. a start/finish box.
      const lp = this.track.lapPoint || this.startPose;
      const ds = Math.hypot(this.x - lp.x, this.y - lp.y);
      if (ds > 600) this.awayFromStart = true;
      if (this.awayFromStart && ds < (this.track.lapRadius || 100)) {
        const lapMs = this.simMs - this.lapStartMs;
        this.laps.push(lapMs);
        this.lapStartMs = this.simMs;
        this.awayFromStart = false;
        this.log('LAP ' + this.laps.length + ': ' + (lapMs / 1000).toFixed(2) + ' s');
        if (this.onLap) this.onLap(lapMs);
      }
    }
  }

  g.LFRWorld = { World, DEFAULT_ROBOT };
})(typeof window !== 'undefined' ? window : globalThis);
