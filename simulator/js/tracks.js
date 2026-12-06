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

  // RoboCust 2026 v2 Robo Race track (rule book, Figure 5): 24 x 16 ft = 7315 x 4877 mm.
  // Measured from the picture in the PDF (1550 px = 24 ft, 4.72 mm per px, about +/- 10 mm).
  // Mirror symmetric: two robots race at once, each from its own START (top left /
  // top right) to the shared FINISH bar in the middle at the bottom. The robot here
  // starts at the LEFT start, heading west. No junctions on the way; sharp parts:
  // the fingers on the left side, the narrow V and the four long hairpins.
  function roboCustTrack() {
    const K = 4.72, X0 = 8, Y0 = 90, AX = 783;          // mm per px, frame corner, mirror axis (px)
    const half = [];
    const s = (a, b, ca = true, cb = true) => half.push({ t: 'seg', a, b, capA: ca, capB: cb });
    const a = (c, r, a0, a1) => half.push({ t: 'arc', c, r, a0, a1 });
    const LX = 60;                                       // left edge line
    s([308, 169], [95, 169], false, true);               // from START (square end) to the west
    a([95, 204], 35, 1.5 * PI, PI);                      // top-left corner
    s([LX, 204], [LX, 332]);
    a([95, 332], 35, PI, PI / 2);
    // Fingers: pairs of horizontal lines; 'R' = tip to the right, 'L' = bump on the left edge.
    const fingers = [[366.5, 435.5, 'R', 168], [435.5, 505, 'L'], [505, 574, 'R', 176], [574, 641, 'L'],
      [641, 713, 'R', 281.5], [713, 781, 'L'], [781, 847, 'R', 339]];
    let fromX = 95;
    for (const [y0, y1, side, tip] of fingers) {
      const r = (y1 - y0) / 2, cy = (y0 + y1) / 2;
      const cx = side === 'R' ? tip - r : LX + r;
      s([fromX, y0], [cx, y0]);
      if (side === 'R') a([cx, cy], r, -PI / 2, PI / 2);
      else a([cx, cy], r, 1.5 * PI, PI / 2);
      fromX = cx;
    }
    s([fromX, 847], [93, 847]);
    a([93, 880], 33, 1.5 * PI, PI);
    s([LX, 880], [LX, 950]);
    a([95, 950], 35, PI, PI / 2);                        // bottom-left corner
    s([95, 985], [406, 985]);
    a([406, 950], 35, PI / 2, 0);                        // bottom-right corner of the left block
    s([441, 950], [441, 690]);
    a([401, 690], 40, 0, -PI / 2);
    s([401, 650], [351, 650]);
    s([351, 650], [235, 439]);                           // long diagonal up to the left
    s([235, 439], [235, 270]);
    a([266, 270], 31, PI, 2 * PI - 0.31);                // narrow top of the V
    s([295.3, 260.6], [361, 465]);                       // back down the V
    s([361, 465], [362, 547]);
    a([401.5, 547], 39.5, PI, 0);                        // U at the bottom of the V
    s([441, 547], [441, 178]);
    a([492.5, 178], 51.5, PI, 2 * PI);                   // hairpin 1 (top)
    s([544, 178], [544, 932.5]);
    a([594.5, 932.5], 50.5, PI, 0);                      // hairpin 2 (bottom)
    s([645, 932.5], [645, 178.5]);
    a([696, 178.5], 51, PI, 2 * PI);                     // hairpin 3 (top)
    s([747, 178.5], [747, 934]);                         // down to the FINISH bar
    const mm = ([x, y]) => [(x - X0) * K, (y - Y0) * K];
    const mmR = ([x, y]) => [(2 * AX - x - X0) * K, (y - Y0) * K];
    const prims = [seg(mm([727, 934]), mm([839, 934]), false, false)];   // FINISH bar (shared)
    for (const p of half) {
      if (p.t === 'seg') {
        prims.push(seg(mm(p.a), mm(p.b), p.capA, p.capB));
        prims.push(seg(mmR(p.a), mmR(p.b), p.capA, p.capB));
      } else {
        prims.push(arc(mm(p.c), p.r * K, p.a0, p.a1));
        prims.push(arc(mmR(p.c), p.r * K, PI - p.a1, PI - p.a0));   // mirrored
      }
    }
    return new GeoTrack({
      name: 'RoboCust 2026 Robo Race (24 x 16 ft)',
      note: 'From the rule book picture (about ±10 mm). Black line on white. The robot starts at the LEFT START and runs '
        + 'to the FINISH bar in the middle (the right half is the other robot\'s mirror lane). Set Line colour = Black '
        + 'line; LAP = time to the finish.',
      width: 7315, height: 4877, lineWidth: 25, lineWhite: false,
      start: { x: (295 - X0) * K, y: (169 - Y0) * K, h: PI },
      lapPoint: { x: (AX - X0) * K, y: (934 - Y0) * K }, lapRadius: 250,
      prims,
      labels: [
        { x: (318 - X0) * K, y: (125 - Y0) * K, text: 'START' },
        { x: (1196 - X0) * K, y: (125 - Y0) * K, text: 'START (other robot)' },
        { x: (752 - X0) * K, y: (985 - Y0) * K, text: 'FINISH' },
      ],
    });
  }

  // Floor track from a photo taken at an angle (black tape on a light tiled floor).
  // The tape centre line was traced by hand on the photo and projected to the floor
  // with an estimated camera model (horizon and tape-width fit). The scale assumes
  // 22 mm tape, which makes the track about 1.82 x 3.66 m, i.e. a 6 x 12 ft arena.
  // Expect about +/- 5 % in sizes and some error in angles. GUESSED (hidden by glare
  // or people in the photo): how the line meets the two small loops at the far end
  // and the far right side of the rectangle. One run: START (S mark, top of the long
  // left line, heading towards the camera) ... to the end near the F mark (FINISH).
  // Junctions: a T where the U joins the wavy / zig-zag block, a T where the wavy
  // line meets the long middle line, a cross in the small rectangle and the joins
  // at the two far loops. Dashed: two short broken patches on the long left line,
  // the diagonal at the bottom and the top of the bottom-right shape.
  function floorTrack() {
    const lines = [   // [square start?, square end?, x0,y0, x1,y1, ...] in mm
      [0, 1, 223,2067,223,2813],   // start straight
      [1, 1, 224,2882,223,3098],   // left line middle
      [1, 0, 225,3184,236,3649],   // left line low
      [0, 0, 236,3649,243,3673,249,3688,256,3704,265,3719,276,3735,289,3751,302,3766,316,3779,332,3792,348,3805,365,3816,384,3826,403,3835,423,3843,442,3850,461,3854,479,3857,498,3858,517,3858,537,3856,559,3853,581,3848,603,3843,624,3838,646,3832,667,3825,686,3819,703,3815,719,3811,733,3806,747,3799,762,3786,777,3770,791,3752,805,3734,818,3717,830,3699,841,3680,853,3661,865,3642,877,3623,888,3603,897,3582,903,3561,908,3539,911,3517,913,3496,913,3476,911,3458,908,3440,903,3422,896,3404,889,3386,879,3369,868,3354,855,3340,840,3329,823,3318,804,3306,783,3292,758,3276,733,3262,711,3250,691,3242,673,3237,658,3234,647,3231],   // bowl curve
      [0, 1, 647,3231,469,3225,437,3108,437,2987,530,2964,781,2964,948,3018,1076,3210],   // 6 inner
      [1, 0, 1248,3427,1347,3552,1662,3548,1778,3318,1865,3290,1953,3266],   // after dashes
      [0, 1, 1953,3266,1976,3248,1991,3236,2002,3225,2010,3215,2021,3182,2022,3168,2021,3153,2018,3137,2014,3121,2008,3107,2001,3093,1991,3080,1979,3067,1965,3056,1948,3045,1929,3035,1908,3028,1884,3023,1858,3020,1832,3019,1809,3018,1787,3017,1766,3017,1749,3018,1736,3018],   // right bulge
      [1, 0, 1545,3020,1472,3025,1322,2798,1437,2542,1820,2452,1839,2269,1697,2221,1697,2134],   // to blob
      [0, 0, 1697,2134,1705,2117,1717,2092,1729,2064,1735,2037,1735,2011,1730,1984,1722,1958,1712,1934,1699,1913,1683,1895,1664,1878,1641,1864,1614,1852,1582,1841,1548,1834,1516,1831,1486,1831,1455,1834,1427,1842,1403,1853,1383,1868,1367,1886,1354,1908,1344,1934,1336,1963,1332,1994,1329,2030,1325,2071,1322,2121,1319,2176,1315,2232,1307,2282,1297,2326,1284,2367,1269,2406,1253,2445,1234,2483,1213,2521,1192,2558,1172,2591,1155,2623,1138,2652,1121,2680,1102,2705,1083,2728,1062,2750,1041,2769,1019,2786,996,2802,971,2816,947,2827,925,2837,905,2843,885,2848,866,2850,848,2851,831,2850,813,2848,797,2844,781,2837,767,2827,753,2815,740,2801,728,2783,717,2762,707,2738,699,2711,691,2682,686,2650,683,2615,681,2579,680,2545,678,2514,677,2483,677,2456,677,2437],   // blob
      [0, 0, 455,2429,976,2425],   // bottom bar
      [0, 0, 976,2425,993,2405,1003,2390,1011,2374,1014,2354,1016,2332,1015,2310,1013,2290,1009,2275,1004,2263,997,2252,986,2243,970,2234,948,2227,927,2221,913,2216],   // zigzag corner
      [0, 0, 913,2216,747,2157,1165,1945,730,1774,722,1318,708,742],   // zigzag
      [0, 0, 722,1318,698,1316,664,1313,626,1311,594,1311,569,1313,547,1318,526,1324,507,1333,489,1342,471,1354,456,1367,444,1383,436,1402,430,1424,427,1446,427,1466,428,1483,432,1498,438,1512,451,1526,472,1540,500,1553,530,1566,553,1579,570,1591,582,1604,593,1616,601,1629,607,1643,612,1656,614,1670,614,1685,611,1700,606,1716,598,1731,587,1744,573,1756,555,1766,536,1775,516,1785,495,1796,472,1806,451,1818,434,1831,423,1846,416,1862,411,1880,410,1897,411,1915,415,1933,422,1951,432,1966,445,1977,461,1987,480,1995,500,2002,523,2006,549,2009,574,2011,596,2017,612,2025,625,2036,636,2048,644,2062,650,2077,654,2095,656,2113,655,2129,652,2143,646,2156,639,2169,628,2180,616,2190,602,2199,585,2208,566,2216,540,2226,510,2236,481,2245,461,2252],   // wavy
      [0, 0, 461,2252,455,2324,455,2429],   // wavy end
      [0, 0, 708,742,1131,1078,1148,1311,1563,1311,1575,1028,1308,1028,1305,1311,1310,1452],   // diag
      [0, 0, 1310,1452,1315,1472,1323,1499,1332,1527,1343,1546,1358,1556,1405,1553,1512,1547,1662,1537,1811,1527,1913,1520],   // rect bottom
      [0, 0, 1913,1520,1820,761,1651,761],   // long diag
      [0, 0, 1649,770,1641,802,1625,830,1603,855,1576,874,1546,885,1514,889,1484,885,1456,874,1433,855,1415,830,1406,802,1404,770,1411,738,1426,708,1448,682,1475,662,1507,649,1540,645,1572,649,1601,662,1624,682,1641,708,1649,738,1649,770],   // loop 2
      [0, 0, 1639,684,1583,491,1323,480],   // loop 2 link
      [0, 0, 1188,350,1209,350,1239,350,1270,353,1294,361,1308,370,1318,380,1323,399,1326,438,1325,506,1321,594,1315,680,1308,742,1304,775,1301,792,1292,801,1271,807,1230,814,1174,816,1118,814,1078,807,1057,801,1049,792,1046,775,1044,742,1041,680,1040,595,1041,507,1045,438,1050,397,1057,373,1067,360,1082,350,1106,343,1137,344,1167,348,1188,350],   // loop 1
      [0, 0, 1082,350,934,338],   // loop 1 top
      [0, 0, 1044,674,948,605,912,200],   // loop 1 in
      [0, 0, 912,200,428,200,422,605,415,907,396,1002,347,1019,200,1028],   // finish
    ];
    const dashes = [   // short pieces with square ends
      [223,2822,224,2840], [224,2857,224,2874], [223,3109,224,3131], [224,3153,224,3174],
      [1081,3217,1092,3230], [1102,3243,1112,3256], [1122,3269,1132,3281], [1142,3294,1152,3306],
      [1162,3318,1171,3330], [1181,3342,1190,3354], [1199,3366,1208,3377], [1217,3388,1226,3400],
      [1235,3411,1244,3422], [1729,3018,1716,3018], [1702,3018,1689,3019], [1675,3019,1661,3019],
      [1648,3019,1634,3019], [1620,3019,1607,3020], [1593,3020,1579,3020], [1566,3020,1552,3020],
    ];
    const prims = [];
    for (const l of lines) {
      const n = (l.length - 2) / 2;
      for (let i = 0; i < n - 1; i++) {
        const a = [l[2 + 2 * i], l[3 + 2 * i]], b = [l[4 + 2 * i], l[5 + 2 * i]];
        prims.push(seg(a, b, !(i === 0 && l[0]), !(i === n - 2 && l[1])));
      }
    }
    for (const d of dashes) prims.push(seg([d[0], d[1]], [d[2], d[3]], false, false));
    return new GeoTrack({
      name: 'Floor track (from photo)',
      note: 'Traced from an angled photo; sizes estimated (about ±5 %, 22 mm tape assumed). GUESSED: the joins at the two '
        + 'small far loops (glare). Black line on white. One run from START (S) to FINISH (F): set Line colour = Black line, '
        + 'line gone long enough for the dashed parts, and "When the line ends" = Stop.',
      width: 2222, height: 4058, lineWidth: 22, lineWhite: false,
      start: { x: 223, y: 2090, h: PI / 2 },
      lapPoint: { x: 200, y: 1028 }, lapRadius: 120,
      prims,
      labels: [
        { x: 60, y: 2060, text: 'START (S)' },
        { x: 40, y: 990, text: 'FINISH (F)' },
        { x: 1260, y: 3200, text: 'dashed' },
        { x: 1560, y: 2990, text: 'dashed' },
        { x: 1420, y: 640, text: 'loops (guessed joins)' },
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
      { id: 'robocust', make: roboCustTrack },
      { id: 'uni', make: uniTrack },
      { id: 'floor', make: floorTrack },
      { id: 'sample', make: sampleMap },
      { id: 'test', make: testTrack },
      { id: 'oval', make: ovalTrack },
    ],
  };
})(typeof window !== 'undefined' ? window : globalThis);
