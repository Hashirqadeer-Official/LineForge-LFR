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
      { id: 'sample', make: sampleMap },
      { id: 'test', make: testTrack },
      { id: 'oval', make: ovalTrack },
    ],
  };
})(typeof window !== 'undefined' ? window : globalThis);
