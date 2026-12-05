// LineForge LFR simulator: tracks.
// All sizes are in millimetres; x to the right, y DOWN (like the screen),
// angles in radians measured clockwise from +x (0 = east, PI/2 = south).
//
// Two kinds of track:
//  - GeoTrack: drawn from straight segments and arcs. The line brightness at
//    any point is computed exactly from the distance to those shapes.
//  - ImageTrack: any picture of a track (PNG/JPG). It is converted to a pure
//    line / floor bitmap at 2 mm per pixel.
(function (g) {
  'use strict';

  const clamp = (v, lo, hi) => (v < lo ? lo : v > hi ? hi : v);
  const TWO_PI = Math.PI * 2;
  const LINE_LUM_WHITE = 235, FLOOR_LUM_BLACK = 20;   // competition: white tape on black

  // ------------------------------------------------------------ geometry track
  // Primitives:
  //   {t:'seg', a:[x,y], b:[x,y], capA:true, capB:true}   cap false = square end
  //   {t:'arc', c:[x,y], r, a0, a1}                       from angle a0 to a1
  // Returns the distance to the segment's centre line, such that
  // (result - hw) is the distance to the tape's edge (hw = half line width).
  function segDist(p, s, hw) {
    const ax = s.a[0], ay = s.a[1], bx = s.b[0], by = s.b[1];
    const dx = bx - ax, dy = by - ay;
    const len2 = dx * dx + dy * dy;
    let t = len2 > 0 ? ((p[0] - ax) * dx + (p[1] - ay) * dy) / len2 : 0;
    // A square (butt) end: distance to the end of the tape's rectangle.
    if ((t < 0 && s.capA === false) || (t > 1 && s.capB === false)) {
      const len = Math.sqrt(len2);
      const along = (t < 0 ? -t : t - 1) * len;
      const perp = Math.abs((p[0] - ax) * dy - (p[1] - ay) * dx) / len;
      return Math.hypot(along, Math.max(0, perp - hw)) + hw;
    }
    t = clamp(t, 0, 1);
    const qx = ax + t * dx - p[0], qy = ay + t * dy - p[1];
    return Math.sqrt(qx * qx + qy * qy);
  }

  function angleIn(phi, a0, a1) {
    const sweep = a1 - a0;
    if (sweep >= 0) {
      let rel = (phi - a0) % TWO_PI; if (rel < 0) rel += TWO_PI;
      return rel <= sweep + 1e-9;
    }
    let rel = (a0 - phi) % TWO_PI; if (rel < 0) rel += TWO_PI;
    return rel <= -sweep + 1e-9;
  }

  function arcDist(p, a) {
    const dx = p[0] - a.c[0], dy = p[1] - a.c[1];
    const phi = Math.atan2(dy, dx);
    if (angleIn(phi, a.a0, a.a1)) return Math.abs(Math.sqrt(dx * dx + dy * dy) - a.r);
    let best = Infinity;
    for (const ang of [a.a0, a.a1]) {
      const ex = a.c[0] + a.r * Math.cos(ang) - p[0], ey = a.c[1] + a.r * Math.sin(ang) - p[1];
      best = Math.min(best, Math.sqrt(ex * ex + ey * ey));
    }
    return best;
  }

  class GeoTrack {
    constructor(o) {
      this.name = o.name;
      this.note = o.note || '';
      this.width = o.width;
      this.height = o.height;
      this.lineWidth = o.lineWidth || 30;
      this.prims = o.prims;
      this.start = o.start;
      this.lineWhite = o.lineWhite !== false;
      this.lineLum = this.lineWhite ? LINE_LUM_WHITE : FLOOR_LUM_BLACK;
      this.floorLum = this.lineWhite ? FLOOR_LUM_BLACK : LINE_LUM_WHITE;
      this.labels = o.labels || [];
      this.lapPoint = o.lapPoint || null;     // finish point (default: the start)
      this.lapRadius = o.lapRadius || 100;
    }

    // Distance (mm) from p to the CENTRE of the nearest line.
    centerDist(x, y) {
      const p = [x, y];
      let best = Infinity;
      for (const pr of this.prims) {
        const d = pr.t === 'seg' ? segDist(p, pr, this.lineWidth / 2) : arcDist(p, pr);
        if (d < best) best = d;
      }
      return best;
    }

    // Distance (mm) from p to the nearest line EDGE (0 when on the line).
    lineDist(x, y) { return Math.max(0, this.centerDist(x, y) - this.lineWidth / 2); }

    // Brightness 0..255 at (x, y), with a 1 mm soft edge.
    lum(x, y) {
      if (x < 0 || y < 0 || x > this.width || y > this.height) return this.floorLum;
      const d = this.centerDist(x, y) - this.lineWidth / 2;
      const t = clamp(0.5 - d, 0, 1);
      return this.floorLum + (this.lineLum - this.floorLum) * t;
    }

    draw(ctx) {
      ctx.fillStyle = this.lineWhite ? '#0d0d0d' : '#f2f2f2';
      ctx.fillRect(0, 0, this.width, this.height);
      ctx.strokeStyle = this.lineWhite ? '#f0f0f0' : '#111';
      ctx.fillStyle = ctx.strokeStyle;
      ctx.lineWidth = this.lineWidth;
      ctx.lineCap = 'butt';
      for (const pr of this.prims) {
        ctx.beginPath();
        if (pr.t === 'seg') {
          ctx.moveTo(pr.a[0], pr.a[1]);
          ctx.lineTo(pr.b[0], pr.b[1]);
          ctx.stroke();
          for (const [pt, cap] of [[pr.a, pr.capA], [pr.b, pr.capB]]) {
            if (cap === false) continue;
            ctx.beginPath();
            ctx.arc(pt[0], pt[1], this.lineWidth / 2, 0, TWO_PI);
            ctx.fill();
          }
        } else {
          ctx.arc(pr.c[0], pr.c[1], pr.r, pr.a0, pr.a1, pr.a1 < pr.a0);
          ctx.stroke();
        }
      }
    }
  }

  // ------------------------------------------------------------ built-in tracks
  const seg = (a, b, capA = true, capB = true) => ({ t: 'seg', a, b, capA, capB });
  const arc = (c, r, a0, a1) => ({ t: 'arc', c, r, a0, a1 });
  const PI = Math.PI;

  // Capital Youth Expo 2026 sample map, rebuilt from the organisers' picture.
  // Arena 12 x 6 ft = 3658 x 1829 mm; the grid is 6 columns (2 ft) x 6 rows (1 ft).
  // Positions were measured from a small picture: about +/- 30 mm. Line 30 mm.
  // Clockwise lap from the start: top -> right side -> bottom right -> up the
  // middle line (cross, then T: turn LEFT) -> S curve -> bottom left ->
  // zig-zag up the left side -> top-left curve.
  function sampleMap() {
    return new GeoTrack({
      name: 'Capital Youth Expo 2026 — sample map',
      note: 'Rebuilt from the sample picture (about ±30 mm). White line on black, 30 mm wide. '
        + 'Clockwise: cross = straight, T = turn left.',
      width: 3658, height: 1829, lineWidth: 30,
      start: { x: 1000, y: 277, h: 0 },
      prims: [
        seg([724, 277], [1640, 277], true, false),           // top line, left part
        seg([1700, 277], [3017, 277], false, true),          // top line after the 60 mm gap
        arc([3017, 537], 260, -PI / 2, 0),                   // top-right curve
        seg([3277, 537], [3277, 1563]),                      // right side
        seg([3277, 1563], [2362, 1563]),                     // bottom right (square corners)
        seg([2362, 1563], [2362, 715]),                      // middle vertical line
        seg([2118, 1147], [2614, 1147], false, false),       // cross bar
        seg([2629, 715], [1938, 715], false, true),          // T bar (short stub to the right)
        arc([1938, 1015], 300, -PI / 2, -PI),                // S curve, upper bend
        seg([1638, 1015], [1638, 1246]),
        arc([1338, 1246], 300, 0, PI / 2),                   // S curve, lower bend
        seg([1338, 1546], [358, 1546]),                      // bottom left
        seg([358, 1546], [358, 1103]),                       // left side
        seg([358, 1103], [556, 914]),                        // zig-zag
        seg([556, 914], [358, 715]),
        seg([358, 715], [358, 643]),
        arc([724, 643], 366, PI, 1.5 * PI),                  // top-left curve
      ],
      labels: [
        { x: 1670, y: 230, text: 'gap 60 mm' },
        { x: 2660, y: 1110, text: 'cross' },
        { x: 2660, y: 680, text: 'T' },
        { x: 620, y: 930, text: 'zig-zag' },
      ],
    });
  }

  // LFR Main Track (practice version sent by the organisers; the competition
  // track will be a little different). 12 x 6 ft, measured from the PDF
  // (1568 px = 3658 mm, about +/- 25 mm). One closed loop with: a dashed
  // section, a hairpin, zig-zags, angled sections, a cross on the right side,
  // two 90 degree corners and a small loop that crosses itself.
  function mainTrack() {
    const prims = [];
    // Top line: solid, 16 dashes (28 mm long, 44 mm gaps), solid.
    prims.push(seg([397, 105], [1097, 105], true, false));
    for (let i = 0; i < 16; i++) {
      const x0 = 1139 + i * 72.3;
      prims.push(seg([x0, 105], [x0 + 28, 105], false, false));
    }
    prims.push(seg([2298, 105], [3518, 105], false, true));
    prims.push(
      seg([3518, 105], [3518, 1435]),                     // right side (square corners)
      seg([3411, 660], [3630, 660], false, false),        // cross bar on the right side
      seg([3518, 1435], [2998, 1435]),                    // bottom right, through the loop crossing
      arc([2998, 1237], 195, PI / 2, 2 * PI),             // small loop (crosses the bottom-right line)
      seg([3193, 1237], [3193, 1563]),                    // loop's right side, down through the crossing
      arc([3033, 1563], 160, 0, PI / 2),
      seg([3033, 1722], [1877, 1722]),                    // bottom line
      arc([1877, 1637], 85, PI / 2, PI),
      arc([1478, 1637], 314, 0, -PI / 4),
      seg([1700, 1415], [1428, 1143]),                    // 45 degree section
      seg([1428, 1143], [747, 1143]),
      arc([747, 1290], 145, -PI / 2, -1.5 * PI),          // left hairpin
      seg([747, 1435], [1253, 1435]),
      arc([1253, 1580], 142, -PI / 2, PI / 2),            // right hairpin
      seg([1253, 1722], [357, 1722]),
      arc([357, 1528], 198, PI / 2, PI),
      seg([159, 1528], [159, 1057]),                      // left side
      arc([357, 1057], 198, PI, 1.5 * PI),
      seg([357, 859], [1610, 859]),
      seg([1610, 859], [1848, 1097]),                     // 45 degree step down
      seg([1848, 1097], [2251, 1097]),
      seg([2251, 1097], [2501, 945]),                     // angled "nose"
      seg([2501, 945], [2597, 719]),
      seg([2597, 719], [2501, 518]),
      seg([2501, 518], [2282, 392]),
      seg([2282, 392], [2200, 392]),
      seg([2200, 392], [1901, 572]),                      // zig-zag
      seg([1901, 572], [1600, 392]),
      seg([1600, 392], [1300, 572]),
      seg([1300, 572], [1003, 392]),
      seg([1003, 392], [397, 392]),
      arc([397, 248], 144, PI / 2, 1.5 * PI),             // top-left hairpin
    );
    return new GeoTrack({
      name: 'LFR Main Track (practice)',
      note: 'Measured from the organisers\' PDF (about ±25 mm). The competition track will be a little different. '
        + 'Dashed top line (44 mm gaps), cross on the right, a self-crossing loop, hairpins and zig-zags.',
      width: 3658, height: 1829, lineWidth: 30,
      start: { x: 2800, y: 105, h: PI },
      prims,
      labels: [
        { x: 1150, y: 70, text: 'dashed line' },
        { x: 3300, y: 610, text: 'cross' },
        { x: 2860, y: 1520, text: 'loop crossing' },
      ],
    });
  }

  // University track (partial picture from the organisers, completed here).
  // The picture shows the LEFT half: START box at the top middle, a top line,
  // a serpentine down the left side, and a tall lobe with a cross on its
  // left leg whose outer line runs down to the middle. The organisers said
  // the rest is symmetrical, so the right half mirrors it around the START
  // box (x = 1250 mm). GUESSED (not in the picture): the bend at the bottom
  // that joins the serpentine to the lobe, and the sharp V where the two
  // lobes meet in the middle. One run: START -> left half -> V -> right half
  // -> back to the same box from the other side (set "When the line ends" to
  // Stop to finish there). Picture: 5 mm per pixel, black line on white.
  function uniTrack() {
    const K = 5, AX = 250;                               // mm per pixel, mirror axis (px)
    const L = (x, y) => [x * K, y * K];
    const R = (x, y) => [(2 * AX - x) * K, y * K];
    const half = [];                                     // left half in picture pixels
    const s = (a, b, ca, cb) => half.push({ t: 'seg', a, b, capA: ca, capB: cb });
    const a = (c, r, a0, a1) => half.push({ t: 'arc', c, r, a0, a1 });
    s([70, 29], [216, 29], true, false);                 // top line, square end at the START box
    a([70, 52], 23, PI, 1.5 * PI);                       // top-left corner
    s([47, 52], [47, 131]);                              // down the left side
    a([70, 131], 23, PI / 2, PI);
    s([70, 154], [97, 154]);
    a([97, 177], 23, -PI / 2, PI / 2);                   // serpentine: bump to the right
    s([97, 200], [70, 200]);
    a([70, 221], 21, PI / 2, 1.5 * PI);                  // ... and back to the left
    s([70, 242], [101, 242]);
    a([101, 265], 23, -PI / 2, 0);                       // turns down (bottom edge of the picture)
    s([124, 265], [124, 279.2]);
    a([164, 279.2], 40, -0.528, PI);                     // GUESSED bottom bend into the lobe
    s([198.6, 259], [167, 205]);                         // lobe: inner leg (diagonal)
    s([167, 205], [167, 96]);                            // lobe: left leg, through the cross
    s([146, 157], [188, 157], false, false);             // cross bar
    a([189, 96], 22, PI, 2 * PI - 0.281);                // lobe top
    s([210.1, 89.9], [250, 228.3]);                      // outer leg down to the middle (V tip)
    const prims = [];
    for (const p of half) {
      if (p.t === 'seg') {
        prims.push(seg(L(...p.a), L(...p.b), p.capA, p.capB));
        prims.push(seg(R(...p.a), R(...p.b), p.capA, p.capB));
      } else {
        prims.push(arc(L(...p.c), p.r * K, p.a0, p.a1));
        prims.push(arc(R(...p.c), p.r * K, PI - p.a1, PI - p.a0));   // mirrored
      }
    }
    return new GeoTrack({
      name: 'University track (completed from part)',
      note: 'Left half from the organisers\' picture (about ±15 mm); the right half is mirrored. GUESSED: the '
        + 'bottom bends and the V in the middle. Black line on white. One run from START back to the same box. '
        + 'Set Line colour = Black line and "When the line ends" = Stop so the robot stops there (time = LAP).',
      width: 2500, height: 1700, lineWidth: 30, lineWhite: false,
      start: { x: 1130, y: 145, h: PI },
      lapPoint: { x: 1250, y: 145 }, lapRadius: 200,
      prims,
      labels: [
        { x: 1160, y: 60, text: 'START / FINISH' },
        { x: 1180, y: 1230, text: 'V (guessed)' },
        { x: 560, y: 1650, text: 'bottom bend (guessed)' },
      ],
    });
  }

  // Simple oval for PID and speed tuning.
  function ovalTrack() {
    return new GeoTrack({
      name: 'Practice oval',
      note: 'Two 1.8 m straights and two 350 mm radius curves. Good for PID and speed tuning.',
      width: 3400, height: 1500, lineWidth: 30,
      start: { x: 1200, y: 400, h: 0 },
      prims: [
        seg([800, 400], [2600, 400]),
        arc([2600, 750], 350, -PI / 2, PI / 2),
        seg([2600, 1100], [800, 1100]),
        arc([800, 750], 350, PI / 2, 1.5 * PI),
      ],
    });
  }

  // Short test piece: cross, T (left), gap and a 90 degree corner.
  function testTrack() {
    return new GeoTrack({
      name: 'Test piece: cross, gap, T, corner',
      note: 'Straight with a cross, a 60 mm gap, then a T (turn left or right) and a 90° corner.',
      width: 3000, height: 1600, lineWidth: 30,
      start: { x: 300, y: 1300, h: 0 },
      prims: [
        seg([150, 1300], [1100, 1300], true, false),
        seg([1160, 1300], [2400, 1300], false, true),
        seg([700, 1150], [700, 1450], false, false),          // cross bar
        seg([2400, 1300], [2400, 300]),                       // up from a 90 degree corner
        seg([1500, 300], [2800, 300], false, false),          // T at the top
      ],
    });
  }

  // ------------------------------------------------------------ image track
  // mmPerPx: 2. Pixels are classified line / floor with an automatic (Otsu)
  // threshold; small marks (text, thin grid lines) can be removed. The result
  // is always stored as competition colours unless keepColours is set.
  class ImageTrack {
    constructor(name, mask, w, h, mmPerPx, start, lineWhite) {
      this.name = name;
      this.note = 'Loaded picture, ' + Math.round(w * mmPerPx) + ' × ' + Math.round(h * mmPerPx) + ' mm.';
      this.mask = mask;            // Uint8Array, 1 = line
      this.w = w; this.h = h;
      this.mmPerPx = mmPerPx;
      this.width = w * mmPerPx;
      this.height = h * mmPerPx;
      this.start = start;
      this.lineWhite = lineWhite;
      this.lineLum = lineWhite ? LINE_LUM_WHITE : FLOOR_LUM_BLACK;
      this.floorLum = lineWhite ? FLOOR_LUM_BLACK : LINE_LUM_WHITE;
      this.dist = chamferDistance(mask, w, h);   // px to the nearest line pixel
      this.labels = [];
      this.canvas = null;
    }

    lum(x, y) {
      // Bilinear blend of the four nearest pixels (a sensor sees a soft edge).
      const fx = x / this.mmPerPx - 0.5, fy = y / this.mmPerPx - 0.5;
      const x0 = Math.floor(fx), y0 = Math.floor(fy);
      const tx = fx - x0, ty = fy - y0;
      const m = (xx, yy) => (xx < 0 || yy < 0 || xx >= this.w || yy >= this.h) ? 0 : this.mask[yy * this.w + xx];
      const v = (m(x0, y0) * (1 - tx) + m(x0 + 1, y0) * tx) * (1 - ty) +
        (m(x0, y0 + 1) * (1 - tx) + m(x0 + 1, y0 + 1) * tx) * ty;
      return this.floorLum + (this.lineLum - this.floorLum) * v;
    }

    lineDist(x, y) {
      const px = clamp(Math.floor(x / this.mmPerPx), 0, this.w - 1);
      const py = clamp(Math.floor(y / this.mmPerPx), 0, this.h - 1);
      return this.dist[py * this.w + px] * this.mmPerPx;
    }

    draw(ctx) {
      if (!this.canvas && typeof document !== 'undefined') {
        const c = document.createElement('canvas');
        c.width = this.w; c.height = this.h;
        const cx = c.getContext('2d');
        const img = cx.createImageData(this.w, this.h);
        for (let i = 0; i < this.mask.length; i++) {
          const v = this.mask[i] ? this.lineLum : this.floorLum;
          img.data[4 * i] = img.data[4 * i + 1] = img.data[4 * i + 2] = v;
          img.data[4 * i + 3] = 255;
        }
        cx.putImageData(img, 0, 0);
        this.canvas = c;
      }
      if (this.canvas) {
        ctx.imageSmoothingEnabled = false;
        ctx.drawImage(this.canvas, 0, 0, this.width, this.height);
      }
    }
  }

  // Two-pass 3-4 chamfer distance (in pixels) to the nearest mask pixel.
  function chamferDistance(mask, w, h) {
    const INF = 1e9;
    const d = new Float32Array(w * h);
    for (let i = 0; i < d.length; i++) d[i] = mask[i] ? 0 : INF;
    for (let y = 0; y < h; y++) {
      for (let x = 0; x < w; x++) {
        const i = y * w + x;
        let v = d[i];
        if (x > 0) v = Math.min(v, d[i - 1] + 3);
        if (y > 0) {
          v = Math.min(v, d[i - w] + 3);
          if (x > 0) v = Math.min(v, d[i - w - 1] + 4);
          if (x < w - 1) v = Math.min(v, d[i - w + 1] + 4);
        }
        d[i] = v;
      }
    }
    for (let y = h - 1; y >= 0; y--) {
      for (let x = w - 1; x >= 0; x--) {
        const i = y * w + x;
        let v = d[i];
        if (x < w - 1) v = Math.min(v, d[i + 1] + 3);
        if (y < h - 1) {
          v = Math.min(v, d[i + w] + 3);
          if (x < w - 1) v = Math.min(v, d[i + w + 1] + 4);
          if (x > 0) v = Math.min(v, d[i + w - 1] + 4);
        }
        d[i] = v;
      }
    }
    for (let i = 0; i < d.length; i++) d[i] /= 3;
    return d;
  }

  // Otsu threshold of a luminance array.
  function otsu(lum) {
    const hist = new Array(256).fill(0);
    for (let i = 0; i < lum.length; i++) hist[lum[i]]++;
    const total = lum.length;
    let sum = 0;
    for (let i = 0; i < 256; i++) sum += i * hist[i];
    let sumB = 0, wB = 0, best = 0, thr = 128;
    for (let t = 0; t < 256; t++) {
      wB += hist[t]; if (!wB) continue;
      const wF = total - wB; if (!wF) break;
      sumB += t * hist[t];
      const mB = sumB / wB, mF = (sum - sumB) / wF;
      const between = wB * wF * (mB - mF) * (mB - mF);
      if (between > best) { best = between; thr = t; }
    }
    return thr;
  }

  // Square min / max filter of radius r on a 0/1 mask (separable).
  function morph(mask, w, h, r, isMax) {
    const tmp = new Uint8Array(w * h), out = new Uint8Array(w * h);
    const pick = isMax ? (a, b) => a | b : (a, b) => a & b;
    for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) {
      let v = isMax ? 0 : 1;
      for (let k = -r; k <= r; k++) {
        const xx = x + k;
        v = pick(v, (xx < 0 || xx >= w) ? (isMax ? 0 : 1) : mask[y * w + xx]);
      }
      tmp[y * w + x] = v;
    }
    for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) {
      let v = isMax ? 0 : 1;
      for (let k = -r; k <= r; k++) {
        const yy = y + k;
        v = pick(v, (yy < 0 || yy >= h) ? (isMax ? 0 : 1) : tmp[yy * w + x]);
      }
      out[y * w + x] = v;
    }
    return out;
  }

  // rgba: Uint8ClampedArray of the picture already scaled to w x h pixels (2 mm each).
  // lineIs: 'auto' | 'dark' | 'light'. cleanMm: remove marks thinner than this.
  function buildImageTrack(name, rgba, w, h, opts) {
    const mmPerPx = opts.mmPerPx || 2;
    const lum = new Uint8Array(w * h);
    let mean = 0;
    for (let i = 0; i < w * h; i++) {
      const v = Math.round(0.299 * rgba[4 * i] + 0.587 * rgba[4 * i + 1] + 0.114 * rgba[4 * i + 2]);
      lum[i] = v; mean += v;
    }
    mean /= w * h;
    const thr = otsu(lum);
    // The floor covers most of the picture: if the average is darker than the
    // threshold, the floor is dark and the line is light.
    let lineLight = opts.lineIs === 'light' ? true : opts.lineIs === 'dark' ? false : mean < thr;
    let mask = new Uint8Array(w * h);
    for (let i = 0; i < w * h; i++) mask[i] = lineLight ? (lum[i] > thr ? 1 : 0) : (lum[i] <= thr ? 1 : 0);
    const r = Math.max(0, Math.round((opts.cleanMm || 0) / mmPerPx / 2));
    if (r > 0) mask = morph(morph(mask, w, h, r, false), w, h, r, true);   // opening
    const lineWhite = opts.output === 'black' ? false : true;
    const start = { x: w * mmPerPx / 2, y: h * mmPerPx / 2, h: 0 };
    return new ImageTrack(name, mask, w, h, mmPerPx, start, lineWhite);
  }

  g.LFRTracks = {
    GeoTrack, ImageTrack, buildImageTrack,
    builtIn: [
      { id: 'main', make: mainTrack },
      { id: 'uni', make: uniTrack },
      { id: 'sample', make: sampleMap },
      { id: 'test', make: testTrack },
      { id: 'oval', make: ovalTrack },
    ],
  };
})(typeof window !== 'undefined' ? window : globalThis);
