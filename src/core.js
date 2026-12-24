// LIFTGrind core: plate measurement, end-cap tracker, rep detection, rep metrics.
// Pure JS, no DOM, so it runs in the browser and in Node for testing.
const LG = (() => {
  // ---------- image helpers ----------
  function toGray(rgba, w, h, out) {
    const n = w * h; out = out && out.length === n ? out : new Float32Array(n);
    for (let i = 0, j = 0; i < n; i++, j += 4) out[i] = (rgba[j] * 77 + rgba[j + 1] * 150 + rgba[j + 2] * 29) / 256;
    return out;
  }
  function bil(g, w, h, x, y) {
    if (x < 0 || y < 0 || x > w - 1.001 || y > h - 1.001) return NaN;
    const x0 = x | 0, y0 = y | 0, fx = x - x0, fy = y - y0, i = y0 * w + x0;
    return (g[i] * (1 - fx) + g[i + 1] * fx) * (1 - fy) + (g[i + w] * (1 - fx) + g[i + w + 1] * fx) * fy;
  }
  function median(a) { if (!a.length) return NaN; const s = a.slice().sort((p, q) => p - q), m = s.length >> 1; return s.length % 2 ? s[m] : (s[m - 1] + s[m]) / 2; }
  function fitCircle(pts) { // Kasa least squares
    let sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0, sxz = 0, syz = 0, sz = 0; const n = pts.length;
    if (n < 5) return null;
    for (const [x, y] of pts) { const z = x * x + y * y; sx += x; sy += y; sxx += x * x; syy += y * y; sxy += x * y; sxz += x * z; syz += y * z; sz += z; }
    const A = [[sxx, sxy, sx], [sxy, syy, sy], [sx, sy, n]], B = [-sxz, -syz, -sz];
    const det = m => m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    const D = det(A); if (Math.abs(D) < 1e-9) return null;
    const sol = [0, 1, 2].map(c => det(A.map((r, i) => r.map((v, j) => (j === c ? B[i] : v)))) / D);
    const cx = -sol[0] / 2, cy = -sol[1] / 2, r2 = cx * cx + cy * cy - sol[2];
    return r2 > 0 ? { cx, cy, r: Math.sqrt(r2) } : null;
  }

  // Ellipse fit: A x^2 + B xy + C y^2 + D x + E y = 1 (points centred and scaled first).
  // Returns centre, semi-axes a >= b and the long axis angle (radians, from the image x axis).
  function fitEllipse(pts, cx0, cy0, sc) {
    if (pts.length < 8) return null;
    const M = [[0, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0]];
    for (const [px, py] of pts) {
      const x = (px - cx0) / sc, y = (py - cy0) / sc, v = [x * x, x * y, y * y, x, y];
      for (let i = 0; i < 5; i++) { for (let j = 0; j < 5; j++) M[i][j] += v[i] * v[j]; M[i][5] += v[i]; }
    }
    for (let c = 0; c < 5; c++) { // Gauss-Jordan with partial pivoting
      let piv = c; for (let r = c + 1; r < 5; r++) if (Math.abs(M[r][c]) > Math.abs(M[piv][c])) piv = r;
      if (Math.abs(M[piv][c]) < 1e-12) return null; [M[c], M[piv]] = [M[piv], M[c]];
      for (let r = 0; r < 5; r++) if (r !== c) { const f = M[r][c] / M[c][c]; for (let k = c; k < 6; k++) M[r][k] -= f * M[c][k]; }
    }
    const [A, B, C, D, E] = M.map((r, i) => r[5] / r[i]);
    const den = 4 * A * C - B * B; if (den <= 0) return null; // not an ellipse
    const x0 = (B * E - 2 * C * D) / den, y0 = (B * D - 2 * A * E) / den;
    const F = 1 + A * x0 * x0 + B * x0 * y0 + C * y0 * y0; // value at centre, moved to the right side
    const t = 0.5 * Math.atan2(B, A - C), ct = Math.cos(t), st = Math.sin(t);
    const l1 = A * ct * ct + B * ct * st + C * st * st, l2 = A * st * st - B * ct * st + C * ct * ct;
    if (l1 <= 0 || l2 <= 0 || F <= 0) return null;
    let a1 = Math.sqrt(F / l1) * sc, a2 = Math.sqrt(F / l2) * sc, ang = t;
    if (a2 > a1) { [a1, a2] = [a2, a1]; ang = t + Math.PI / 2; }
    return { cx: cx0 + x0 * sc, cy: cy0 + y0 * sc, a: a1, b: a2, ang };
  }
  function circ3(a, b, c) {
    const ax = a[0], ay = a[1], bx = b[0], by = b[1], cx = c[0], cy = c[1];
    const d = 2 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by)); if (Math.abs(d) < 1e-6) return null;
    const a2 = ax * ax + ay * ay, b2 = bx * bx + by * by, c2 = cx * cx + cy * cy;
    const ux = (a2 * (by - cy) + b2 * (cy - ay) + c2 * (ay - by)) / d, uy = (a2 * (cx - bx) + b2 * (ax - cx) + c2 * (bx - ax)) / d;
    return { cx: ux, cy: uy, r: Math.hypot(ax - ux, ay - uy) };
  }
  // ---------- plate measurement (on tap) ----------
  // Casts rays from the tapped point, votes for a circular edge, picks the largest
  // consistent circle (the plate edge rather than the sleeve), then fits it.
  function measurePlate(g, w, h, px, py, opt) {
    const N = 64, rMin = Math.max(5, (opt && opt.rMin) || Math.min(w, h) * 0.02), rMax = Math.min(Math.min(w, h) * 0.45, (opt && opt.rMax) || 1e9);
    let cx = px, cy = py, best = null;
    for (let iter = 0; iter < 3; iter++) {
      const rays = [];
      for (let k = 0; k < N; k++) {
        const a = (k / N) * Math.PI * 2, ca = Math.cos(a), sa = Math.sin(a), prof = [];
        for (let r = 0; r <= rMax + 3; r++) {
          // average across 3 px perpendicular to the ray, to cut noise
          let s = 0, c = 0;
          for (let t = -1; t <= 1; t++) { const v = bil(g, w, h, cx + ca * r - sa * t, cy + sa * r + ca * t); if (v === v) { s += v; c++; } }
          prof.push(c ? s / c : NaN);
        }
        const peaks = [];
        let mx = 0; const d = [];
        for (let r = 2; r < prof.length - 2; r++) { const v = Math.abs(prof[r + 2] - prof[r - 2]); d[r] = v === v ? v : 0; if (r >= rMin && d[r] > mx) mx = d[r]; }
        for (let r = Math.ceil(rMin); r < prof.length - 3; r++) if (d[r] >= d[r - 1] && d[r] > d[r + 1] && d[r] > Math.max(12, mx * 0.3)) peaks.push([r, d[r]]);
        rays.push({ ca, sa, peaks });
      }
      // RANSAC circle over the edge points (each ray keeps its 4 strongest edges)
      const P = [];
      rays.forEach((ry, k) => { ry.peaks.sort((p, q) => q[1] - p[1]).slice(0, 4).forEach(([r]) => P.push([cx + ry.ca * r, cy + ry.sa * r, k])); });
      if (P.length < 10) break;
      let seed = 12345; const rnd = () => (seed = (seed * 1103515245 + 12345) & 0x7fffffff) / 0x7fffffff;
      const score = (c) => { const tol = Math.max(1.5, c.r * 0.04), hit = new Uint8Array(N); let n = 0; for (const p of P) if (!hit[p[2]] && Math.abs(Math.hypot(p[0] - c.cx, p[1] - c.cy) - c.r) <= tol) { hit[p[2]] = 1; n++; } return n; };
      const found = [];
      for (let it = 0; it < 2500; it++) {
        const a1 = P[(rnd() * P.length) | 0], a2 = P[(rnd() * P.length) | 0], a3 = P[(rnd() * P.length) | 0];
        if (a1[2] === a2[2] || a1[2] === a3[2] || a2[2] === a3[2]) continue;
        const c = circ3(a1, a2, a3);
        if (!c || c.r < rMin || c.r > rMax || Math.hypot(c.cx - px, c.cy - py) > 0.6 * c.r) continue;
        c.s = score(c); found.push(c);
      }
      if (!found.length) break;
      found.sort((p, q) => q.s - p.s);
      let pick = found[0];
      // tapped on the end cap? prefer a clearly larger circle (the plate) if nearly as well supported
      const big = found.filter(c => c.r >= pick.r * 3 && c.s >= pick.s * 0.8 && Math.hypot(c.cx - pick.cx, c.cy - pick.cy) < pick.r * 1.5);
      if (big.length) pick = big[0];
      if (pick.s < N * 0.3) break;
      const tol = Math.max(1.5, pick.r * 0.06), pts = [], radH = [], radV = [];
      for (const p of P) { const d = Math.hypot(p[0] - pick.cx, p[1] - pick.cy); if (Math.abs(d - pick.r) <= tol) { pts.push([p[0], p[1]]); const a = Math.atan2(p[1] - pick.cy, p[0] - pick.cx); if (Math.abs(Math.cos(a)) > 0.85) radH.push(d); if (Math.abs(Math.sin(a)) > 0.85) radV.push(d); } }
      const fit = fitCircle(pts);
      if (!fit) break;
      best = { cx: fit.cx, cy: fit.cy, r: fit.r, support: pick.s / N, rx: median(radH), ry: median(radV), ell: fitEllipse(pts, fit.cx, fit.cy, fit.r) };
      if (Math.hypot(fit.cx - cx, fit.cy - cy) < 0.5) break;
      cx = fit.cx; cy = fit.cy;
    }
    return best;
  }


  // ---------- auto find: gradient circle Hough ----------
  // Each strong edge votes for centres along its gradient line (both ways), for radii rMin..rMax.
  // Peaks are checked for how much of the circle's rim has edges pointing at the centre.
  function findCircles(g, w, h, opt) {
    opt = opt || {};
    const rMin = opt.rMin || Math.min(w, h) * 0.05, rMax = opt.rMax || Math.min(w, h) * 0.35;
    const gx = new Float32Array(w * h), gy = new Float32Array(w * h), mag = new Float32Array(w * h);
    let mmax = 0;
    for (let y = 1; y < h - 1; y++) for (let x = 1; x < w - 1; x++) {
      const i = y * w + x;
      const a = g[i - w - 1], b = g[i - w], c = g[i - w + 1], d = g[i - 1], f = g[i + 1], k = g[i + w - 1], l = g[i + w], m = g[i + w + 1];
      const X = (c + 2 * f + m) - (a + 2 * d + k), Y = (k + 2 * l + m) - (a + 2 * b + c);
      gx[i] = X; gy[i] = Y; const v = Math.hypot(X, Y); mag[i] = v; if (v > mmax) mmax = v;
    }
    const th = Math.max(40, mmax * 0.15), acc = new Float32Array(w * h), E = [];
    for (let y = 2; y < h - 2; y++) for (let x = 2; x < w - 2; x++) {
      const i = y * w + x, v = mag[i]; if (v < th) continue;
      const ux = gx[i] / v, uy = gy[i] / v; E.push(x, y, ux, uy);
      for (const sg of [-1, 1]) for (let r = rMin; r <= rMax; r += 1) {
        const cx = Math.round(x + sg * ux * r), cy = Math.round(y + sg * uy * r);
        if (cx < 0 || cy < 0 || cx >= w || cy >= h) break;
        acc[cy * w + cx] += 1 / r; // normalise: big circles have more edge pixels
      }
    }
    // smooth 3x3 and take local maxima
    const sm = new Float32Array(w * h);
    for (let y = 1; y < h - 1; y++) for (let x = 1; x < w - 1; x++) { let t = 0; for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) t += acc[(y + dy) * w + x + dx]; sm[y * w + x] = t; }
    const pk = [];
    for (let y = 2; y < h - 2; y++) for (let x = 2; x < w - 2; x++) {
      const v = sm[y * w + x]; if (v <= 0) continue; let ok = true;
      for (let dy = -2; dy <= 2 && ok; dy++) for (let dx = -2; dx <= 2; dx++) if ((dx || dy) && sm[(y + dy) * w + x + dx] > v) { ok = false; break; }
      if (ok) pk.push([x, y, v]);
    }
    pk.sort((a, b) => b[2] - a[2]);
    if (opt.roi) { const q = opt.roi; for (let i = pk.length - 1; i >= 0; i--) if (pk[i][0] < q.x0 || pk[i][0] > q.x1 || pk[i][1] < q.y0 || pk[i][1] > q.y1) pk.splice(i, 1); }
    if (opt.debug) opt.debug.sm = sm, opt.debug.pk = pk;
    const out = [], NB = 48, nE = E.length / 4;
    for (const [cx, cy] of pk.slice(0, 25)) {
      // radius histogram from edges whose gradient points along the radius
      const hist = new Float32Array(Math.ceil(rMax) + 2);
      for (let j = 0; j < nE; j++) {
        const dx = E[4 * j] - cx, dy = E[4 * j + 1] - cy, d = Math.hypot(dx, dy); if (d < rMin || d > rMax) continue;
        if (Math.abs((dx * E[4 * j + 2] + dy * E[4 * j + 3]) / d) > 0.9) hist[Math.round(d)] += 1 / d;
      }
      let br = 0, bv = 0; for (let r = Math.ceil(rMin); r < hist.length - 1; r++) { const v = hist[r - 1] + hist[r] + hist[r + 1]; if (v > bv) { bv = v; br = r; } }
      if (!br) continue;
      // rim coverage: share of angle bins with a matching edge
      const bins = new Uint8Array(NB), tol = Math.max(1.5, br * 0.06);
      for (let j = 0; j < nE; j++) {
        const dx = E[4 * j] - cx, dy = E[4 * j + 1] - cy, d = Math.hypot(dx, dy);
        if (Math.abs(d - br) > tol || Math.abs((dx * E[4 * j + 2] + dy * E[4 * j + 3]) / d) < 0.85) continue;
        bins[Math.floor((Math.atan2(dy, dx) + Math.PI) / (2 * Math.PI) * NB) % NB] = 1;
      }
      let cov = 0; for (const b of bins) cov += b;
      out.push({ cx, cy, r: br, cov: cov / NB });
    }
    // drop near-duplicates (keep the better covered)
    out.sort((a, b) => b.cov - a.cov);
    return out.filter((c, i) => !out.slice(0, i).some(o => Math.hypot(o.cx - c.cx, o.cy - c.cy) < Math.min(o.r, c.r) * 0.5 && Math.abs(o.r - c.r) < Math.max(o.r, c.r) * 0.3));
  }


  // ---------- snap a rough ring to the plate edge ----------
  // e = {cx, cy, rx, ry, ang}: the ring the user placed. Along rays from its centre, the strongest
  // edge between 0.75x and 1.25x of the ring is taken; an ellipse is fitted, the worst quarter of the
  // points dropped, and fitted again. Returns {cx, cy, a, b, ang, support} or null if it does not agree.
  function snapEllipse(g, w, h, e) {
    const N = 96, ca0 = Math.cos(e.ang || 0), sa0 = Math.sin(e.ang || 0);
    let cur = { cx: e.cx, cy: e.cy, a: Math.max(e.rx, e.ry), b: Math.min(e.rx, e.ry), ang: (e.ang || 0) + (e.ry > e.rx ? Math.PI / 2 : 0) };
    const rAt = (c, th) => { const d = th - c.ang, x = Math.cos(d) / c.a, y = Math.sin(d) / c.b; return 1 / Math.hypot(x, y); };
    let support = 0;
    for (let iter = 0; iter < 3; iter++) {
      const pts = [], mags = [];
      for (let k = 0; k < N; k++) {
        const th = k / N * Math.PI * 2, ct = Math.cos(th), st = Math.sin(th), r0 = rAt(cur, th);
        const lo = Math.max(2, r0 * 0.75), hi = r0 * 1.25, step = Math.max(0.5, r0 / 120);
        let best = 0, br = -1, prev = NaN, prev2 = NaN;
        for (let r = lo - 2 * step; r <= hi + 2 * step; r += step) {
          let v = 0, n = 0; for (let t = -1; t <= 1; t++) { const q = bil(g, w, h, cur.cx + ct * r - st * t, cur.cy + st * r + ct * t); if (q === q) { v += q; n++; } }
          v = n ? v / n : NaN;
          if (r - step >= lo && r - step <= hi && v === v && prev2 === prev2) { const d = Math.abs(v - prev2); if (d > best) { best = d; br = r - step; } }
          prev2 = prev; prev = v;
        }
        if (br > 0) { pts.push([cur.cx + ct * br, cur.cy + st * br]); mags.push(best); }
      }
      if (pts.length < 12) return null;
      const thr = Math.max(8, median(mags.slice()) * 0.5), P = pts.filter((p, i) => mags[i] >= thr);
      if (P.length < 12) return null;
      let f = fitEllipse(P, cur.cx, cur.cy, cur.a); if (!f) return null;
      // drop the worst quarter (body, bar, shadow edges) and fit again
      const res = P.map(p => { const d = Math.atan2(p[1] - f.cy, p[0] - f.cx); return Math.abs(Math.hypot(p[0] - f.cx, p[1] - f.cy) - rAt(f, d)); });
      const cut = res.slice().sort((a, b) => a - b)[Math.floor(res.length * 0.75)];
      const P2 = P.filter((p, i) => res[i] <= cut); f = fitEllipse(P2, cur.cx, cur.cy, cur.a) || f;
      support = P2.filter(p => { const d = Math.atan2(p[1] - f.cy, p[0] - f.cx); return Math.abs(Math.hypot(p[0] - f.cx, p[1] - f.cy) - rAt(f, d)) < Math.max(1.5, f.a * 0.04); }).length / N;
      const moved = Math.hypot(f.cx - cur.cx, f.cy - cur.cy);
      cur = f; if (moved < 0.3) break;
    }
    const a0 = Math.max(e.rx, e.ry);
    if (Math.hypot(cur.cx - e.cx, cur.cy - e.cy) > a0 * 0.45 || cur.a > a0 * 1.4 || cur.a < a0 * 0.65 || cur.b / cur.a < 0.4) return null;
    return { cx: cur.cx, cy: cur.cy, a: cur.a, b: cur.b, ang: cur.ang, support };
  }

  // ---------- template tracker ----------
  function makeTemplate(g, w, h, cx, cy, R) {
    const rt = R * 1.15, off = [], wt = [];
    for (let dy = -Math.ceil(rt); dy <= Math.ceil(rt); dy++) for (let dx = -Math.ceil(rt); dx <= Math.ceil(rt); dx++) {
      const d = Math.hypot(dx, dy); if (d > rt) continue;
      off.push(dx, dy);
      wt.push(d > R * 0.85 ? 2 : 1); // weight the plate edge ring more
    }
    const t = { off: Int16Array.from(off), wt: Float32Array.from(wt), n: wt.length, R, v: new Float32Array(wt.length) };
    const raw = patch(g, w, h, t, Math.round(cx), Math.round(cy));
    if (!raw) return null;
    setVals(t, raw);
    t.v0 = t.v.slice();
    return t;
  }
  function patch(g, w, h, t, cx, cy, sc) {
    const out = new Float32Array(t.n); sc = sc || 1;
    for (let i = 0; i < t.n; i++) { const x = Math.round(cx + t.off[2 * i] * sc), y = Math.round(cy + t.off[2 * i + 1] * sc); if (x < 0 || y < 0 || x >= w || y >= h) return null; out[i] = g[y * w + x]; }
    return out;
  }
  function setVals(t, raw) { // zero-mean weighted, unit norm
    let sw = 0, m = 0; for (let i = 0; i < t.n; i++) { m += raw[i] * t.wt[i]; sw += t.wt[i]; } m /= sw;
    let ss = 0; for (let i = 0; i < t.n; i++) { const v = (raw[i] - m) * t.wt[i]; t.v[i] = v; ss += v * (raw[i] - m); }
    const s = Math.sqrt(ss) || 1; for (let i = 0; i < t.n; i++) t.v[i] /= s;
  }
  // weighted NCC with partial overlap; returns {c, frac}
  function nccAt(g, w, h, t, tv, cx, cy, sc) {
    let n = 0, sw = 0, sx = 0, sxx = 0, sxt = 0, st = 0, stt = 0; sc = sc || 1;
    for (let i = 0; i < t.n; i++) {
      const x = sc === 1 ? cx + t.off[2 * i] : Math.round(cx + t.off[2 * i] * sc), y = sc === 1 ? cy + t.off[2 * i + 1] : Math.round(cy + t.off[2 * i + 1] * sc);
      if (x < 0 || y < 0 || x >= w || y >= h) continue;
      const p = g[y * w + x], wt = t.wt[i], tvi = tv[i] / wt; // tv already weighted; recover unweighted template
      n++; sw += wt; sx += wt * p; sxx += wt * p * p; st += wt * tvi; stt += wt * tvi * tvi; sxt += wt * p * tvi;
    }
    const frac = n / t.n; if (frac < 0.45 || sw === 0) return { c: -1, frac };
    const vx = sxx - sx * sx / sw, vt = stt - st * st / sw, cov = sxt - sx * st / sw;
    if (vx <= 1e-6 || vt <= 1e-12) return { c: 0, frac };
    // partial overlap at the frame edge is easy to fake: penalise it
    return { c: cov / Math.sqrt(vx * vt) - 0.5 * (1 - frac), frac };
  }
  function search(g, w, h, t, tv, px, py, S, step, sc) {
    let best = { c: -2, x: px, y: py, sc };
    const x0 = Math.round(px), y0 = Math.round(py);
    for (let dy = -S; dy <= S; dy += step) for (let dx = -S; dx <= S; dx += step) {
      const r = nccAt(g, w, h, t, tv, x0 + dx, y0 + dy, sc);
      if (r.c > best.c) best = { c: r.c, x: x0 + dx, y: y0 + dy, frac: r.frac, sc };
    }
    return best;
  }
  function refine(g, w, h, t, tv, b) {
    let cur = b; const sc = b.sc || 1;
    for (let k = 0; k < 3; k++) {
      const s = search(g, w, h, t, tv, cur.x, cur.y, 1, 1, sc);
      if (s.x === cur.x && s.y === cur.y) { cur = s; break; } cur = s;
    }
    // sub-pixel parabola fit
    const f = (dx, dy) => nccAt(g, w, h, t, tv, cur.x + dx, cur.y + dy, sc).c;
    const c0 = cur.c, l = f(-1, 0), r = f(1, 0), u = f(0, -1), d = f(0, 1);
    const sx = (l - r) / (2 * (l - 2 * c0 + r)), sy = (u - d) / (2 * (u - 2 * c0 + d));
    return { sc, c: cur.c, frac: cur.frac, x: cur.x + (Math.abs(sx) < 1 ? sx : 0), y: cur.y + (Math.abs(sy) < 1 ? sy : 0) };
  }

  // Tracker works on a down-scaled gray image where the plate radius is ~RW px.
  const RW = 16;
  function Tracker() {
    this.t = null; this.pos = null; this.vel = [0, 0]; this.lostN = 0; this.q = 0;
  }
  Tracker.prototype.lock = function (g, w, h, cx, cy, R) { // all in work coords
    this.t = makeTemplate(g, w, h, cx, cy, R);
    if (!this.t) return false;
    this.pos = [cx, cy]; this.vel = [0, 0]; this.lostN = 0; this.q = 2; this.c = 1; this.sc = 1; this.bank = [this.t.v0]; this.nAd = 0; this.lastGood = [cx, cy];
    return true;
  };
  // returns {x,y,q,c}; q: 2 locked, 1 guessing (blur), 0 lost
  // fk = time since the last frame in "normal frames" (2 = one frame was skipped): the prediction,
  // search area and allowed jump grow with it, so a phone that drops frames during a fast pull keeps the bar.
  Tracker.prototype.step = function (g, w, h, fk) {
    const t = this.t; if (!t) return null;
    const R = t.R; fk = Math.max(1, Math.min(4, fk || 1));
    if (this.lostN < 6) {
      const sp = Math.hypot(this.vel[0], this.vel[1]) * fk, sc = this.sc;
      const px = this.pos[0] + this.vel[0] * fk, py = this.pos[1] + this.vel[1] * fk;
      const S = Math.min(Math.round(R * (1.5 + 0.5 * (fk - 1))), Math.round(R * 0.45 + sp * 0.3 + 2 + this.lostN * R * 0.25));
      const run = (tv) => {
        let b = refine(g, w, h, t, tv, search(g, w, h, t, tv, px, py, S, S > 6 ? 2 : 1, sc));
        // plate size changes with distance/angle: try slightly smaller and larger
        for (const f of [0.92, 1.08]) { const s2 = sc * f; if (s2 < 0.5 || s2 > 2) continue; const b2 = refine(g, w, h, t, tv, Object.assign({}, b, { sc: s2 })); if (b2.c > b.c + 0.01) b = b2; }
        return b;
      };
      let b = run(t.v);
      if (b.c < 0.6) { const b0 = run(t.v0); if (b0.c > b.c) b = b0; }
      // a far jump from the prediction needs a clearly good match
      const jump = Math.hypot(b.x - px, b.y - py) / (R * sc);
      // the bar cannot move more than ~0.4 plate radii per frame beyond the prediction
      const jLim = 0.6 + this.lostN * 0.2 + 0.3 * (fk - 1) + 0.15 * Math.min(1, sp / R);
      if ((jump > jLim) || (this.lostN > 0 && b.c < 0.7)) b.c = Math.min(b.c, 0.3);
      // fast bar = motion blur: accept a weaker match as a guess
      const okC = b.c >= 0.5, guessC = b.c >= 0.32;
      if (okC || guessC) {
        const nv = [(b.x - this.pos[0]) / fk, (b.y - this.pos[1]) / fk];
        if (this.lostN > 0) { this.vel = [nv[0] / (this.lostN + 1), nv[1] / (this.lostN + 1)]; }
        else this.vel = [this.vel[0] * 0.3 + nv[0] * 0.7, this.vel[1] * 0.3 + nv[1] * 0.7];
        this.pos = [b.x, b.y]; this.lastGood = this.pos; this.lostN = 0; this.q = okC && b.frac > 0.8 ? 2 : 1; this.c = b.c; this.sc = this.sc * 0.5 + b.sc * 0.5;
        if (b.c > 0.6 && jump < 0.35 && b.frac > 0.98) { // adapt template slowly
          const raw = patch(g, w, h, t, b.x, b.y, b.sc);
          if (raw) { const old = t.v.slice(); setVals(t, raw); for (let i = 0; i < t.n; i++) t.v[i] = old[i] * 0.76 + t.v[i] * 0.2 + t.v0[i] * 0.04;
            if (++this.nAd % 8 === 0) { this.bank.push(t.v.slice()); if (this.bank.length > 6) this.bank.shift(); } }
        }
        return { x: b.x, y: b.y, q: this.q, c: b.c, sc: this.sc };
      }
      this.lostN++; this.q = 0; this.c = b.c;
      // keep coasting the prediction a few frames (gravity pulls it down)
      this.pos = [this.pos[0] + this.vel[0] * fk, this.pos[1] + this.vel[1] * fk];
      this.vel = [this.vel[0] * 0.9, this.vel[1] * 0.9 + 0.08 * R * fk];
      return { x: NaN, y: NaN, q: 0, c: b.c, px: this.pos[0], py: this.pos[1] };
    }
    // lost for a while: re-acquire every 3rd frame with the saved good templates,
    // first near where the bar was lost, then over the whole frame
    this.lostN++;
    if (this.lostN % 4 === 0) {
      const far = this.lostN > 30;
      const x0 = far ? 0 : Math.max(0, this.lastGood[0] - 3 * R), x1 = far ? w : Math.min(w, this.lastGood[0] + 3 * R);
      const y0 = far ? 0 : Math.max(0, this.lastGood[1] - 3 * R), y1 = far ? h : Math.min(h, this.lastGood[1] + 4 * R);
      // keep the work per frame bounded on big frames (small targets such as the sleeve end)
      const tpls = far ? [t.v0, this.bank[this.bank.length - 1]] : this.bank, scs = far ? [0.9, 1, 1.15] : [0.85, 1, 1.15, 1.3];
      const st = Math.max(2, Math.round(R / 5), Math.ceil(Math.sqrt((x1 - x0) * (y1 - y0) * tpls.length * scs.length / 6000)));
      let best = { c: -2 };
      for (const tv of tpls) for (const sc of scs) for (let y = y0; y < y1; y += st) for (let x = x0; x < x1; x += st) {
        const r = nccAt(g, w, h, t, tv, x, y, sc);
        if (r.c > best.c) best = { c: r.c, x, y, frac: r.frac, sc, tv };
      }
      if (best.c > 0.45) {
        const b = refine(g, w, h, t, best.tv, best);
        if (b.c > 0.7) { this.pos = [b.x, b.y]; this.vel = [0, 0]; this.lostN = 0; this.q = 2; this.c = b.c; this.sc = b.sc; t.v.set(best.tv); return { x: b.x, y: b.y, q: 2, c: b.c, sc: b.sc }; }
      }
    }
    this.q = 0;
    return { x: NaN, y: NaN, q: 0, c: -1 };
  };

  // ---------- kinematics ----------
  // velocity by local linear regression over good samples within +-half window (s)
  function slope(S, i, key, back, fwd) {
    let n = 0, st = 0, sv = 0, stt = 0, stv = 0; const t0 = S[i].t;
    for (let j = i - back; j <= i + fwd; j++) {
      const s = S[j]; if (!s || !s.q) continue;
      const dt = s.t - t0; n++; st += dt; sv += s[key]; stt += dt * dt; stv += dt * s[key];
    }
    if (n < 2) return NaN;
    const d = n * stt - st * st; return d > 1e-9 ? (n * stv - st * sv) / d : NaN;
  }

  // ---------- session: samples + rep detection ----------
  // Units: px in full-res video coords; cm via cmPerPx; heights from floor, up positive.
  function Session(cfg) {
    this.cfg = cfg; this.S = []; this.reps = []; this.state = 'idle'; this.rep = null;
    this.rest = null; this.events = [];
  }
  Session.prototype.setScale = function (Rpx, plateMm, y, cosYaw) {
    if (cosYaw) this.cosYaw = cosYaw;
    this.Rpx = Rpx; this.cm = (plateMm / 20) / Rpx; // cm per px
    // camera turned away from side-on squeezes sideways movement by cos(angle): undo it
    this.cmX = this.cm / (this.cosYaw || 1);
    if (this.floorY == null || y + Rpx > this.floorY) this.floorY = y + Rpx;
  };
  Session.prototype.add = function (t, x, y, q, frameH, est) { // est: position read from the other end of the bar
    const S = this.S, i = S.length, s = { t, x, y, q, h: NaN, vy: NaN, vx: NaN, cvy: NaN, cvx: NaN };
    if (est) s.est = true;
    if (q) s.h = (this.floorY - y) * this.cm;
    S.push(s);
    if (q) {
      // live speed: regression over this + 2 previous samples (3 frames)
      s.vy = -slope(S, i, 'y', 2, 0) * this.cm / 100; s.vx = slope(S, i, 'x', 2, 0) * this.cmX / 100;
    }
    this.frameH = frameH;
    this._detect(i);
    s.rep = (this.state === 'up' || this.state === 'drop') && this.rep ? this.rep.n : 0;
    return s;
  };
  Session.prototype.still = function (i) {
    const S = this.S, t1 = S[i].t; let j = i, mx = 0, my = 0, n = 0;
    while (j >= 0 && t1 - S[j].t <= 0.35) { if (!S[j].q) return false; mx += S[j].x; my += S[j].y; n++; j--; }
    if (j < 0 || n < 4) return false;
    mx /= n; my /= n; let d = 0;
    for (let k = j + 1; k <= i; k++) d = Math.max(d, Math.hypot(S[k].x - mx, S[k].y - my));
    return d * this.cm < 1.5;
  };
  Session.prototype._detect = function (i) {
    const S = this.S, s = S[i], st = this.state;
    const isStill = s.q && this.still(i);
    if (this.hole != null && s.q && Math.abs(s.h - this.hole) > 15) this.hole = null; // out of the squat
    if (isStill) {
      // floor = lowest rest position + plate radius
      if (s.y + this.Rpx > this.floorY + this.Rpx * 0.25 || (this.floorEst && s.h < this.Rpx * this.cm + 20)) { this.floorY = s.y + this.Rpx; this.floorEst = false; this._rescaleH(); }
      // a bar resting on the shoulders or overhead is not the start of a clean or snatch (a jerk starts there)
      if ((st === 'idle' || st === 'recover' || st === 'armed') && s.h < this._bodyH() * 0.68 && this.hole == null) { this.state = 'armed'; this.rest = { i, x: s.x, h: s.h, t: s.t }; }
    }
    // Filmed from the hang on: the first rest was taken for the floor, but then the bar dips below it, which
    // it cannot do on the floor. The bar hangs at about half the lifter's height: heights are estimates then.
    if (this.cfg.hang && this.state === 'armed' && s.q && !this.reps.length && !this.floorEst && s.h < this.Rpx * this.cm - 4 && this.rest.h < this.Rpx * this.cm + 2) {
      this.floorY = S[this.rest.i].y + this._bodyH() * 0.5 / this.cm; this.floorEst = true; this._rescaleH();
    }
    // Touch and go: the bar only touches the floor between reps and never lies still. The lowest point after
    // coming down is the start of the next rep.
    const w = this.low, floorH = this.Rpx * this.cm + 10;
    if (w && s.q && this.state !== 'up' && this.state !== 'drop') {
      if (s.h > w.stand) w.stand = s.h;
      if (s.h > w.hi) { w.hi = w.lo = s.h; w.i = i; } else if (s.h <= w.lo) { w.lo = s.h; w.i = i; }
      if (w.hi - w.lo > 25 && w.lo < floorH && s.h > w.lo + 1) { const m = S[w.i]; this.state = 'armed'; this.rest = { i: w.i, x: m.x, h: m.h, t: m.t }; w.hi = w.lo; }
      // the same at the hang: stood up with the bar, let it down to the thighs and straight into the next lift.
      // A front squat looks alike but is slower; _finish drops it.
      else if (this.cfg.hang && w.stand > this._bodyH() * 0.68 && w.hi - w.lo > 25 && w.lo > floorH && w.lo < this._bodyH() * 0.58 && s.h > w.lo + 1) { const m = S[w.i]; this.state = 'armed'; this.rest = { i: w.i, x: m.x, h: m.h, t: m.t }; w.hi = w.lo; w.stand = 0; }
    }
    // hang lifts start from the hips or thighs: lifting the bar off the floor to get there is not a rep
    const fromFloor = this.rest && this.rest.h < this.Rpx * this.cm + 15;
    if (this.state === 'armed' && s.q && s.vy > 0.4 && s.h > this.rest.h + 3 && !(this.cfg.hang && fromFloor)) {
      let lift = this.rest.i;
      for (let k = this.rest.i; k <= i; k++) if (S[k].q && Math.abs(S[k].h - this.rest.h) > 1.5) { lift = k; break; }
      this.rep = { n: this.reps.length + 1, restIdx: this.rest.i, liftIdx: lift, x0: this.rest.x, h0: this.rest.h, maxH: s.h, maxIdx: i, peakOut: false, belowN: 0, t0: S[lift].t };
      this.state = 'up'; this.events.push({ type: 'start', rep: this.rep });
      for (let k = lift; k < i; k++) S[k].rep = this.rep.n;
      return;
    }
    const r = this.rep;
    if (this.state === 'up') {
      if (s.q) {
        if (s.h > r.maxH) { r.maxH = s.h; r.maxIdx = i; }
        // one jittery frame is not the top: the bar has to stay 4 cm under its highest point for 2 frames
        if (s.h < r.maxH - 4) { if (++r.belowN >= 2) { this.state = 'drop'; r.minH = s.h; r.minIdx = i; r.fallN = 0; } } else r.belowN = 0;
      } else {
        const last = this._lastGood(i);
        if (last && last.y < this.frameH * 0.15 && last.vy > 0) r.peakOut = true;
      }
      if (s.t - r.t0 > 5) { this.state = 'idle'; this.rep = null; }
      return;
    }
    if (this.state === 'drop' && s.q) {
      if (s.h < r.minH) { r.minH = s.h; r.minIdx = i; }
      if (s.vy > -0.1 && i - r.minIdx >= 1) { this._finish(r.minIdx); }
      else if (s.t - r.t0 > 6) this._finish(r.minIdx);
    }
  };
  Session.prototype._lastGood = function (i) { for (let j = i; j >= 0; j--) if (this.S[j].q) return this.S[j]; return null; };
  Session.prototype._rescaleH = function () {
    const S = this.S, H = i => S[i].h; for (const s of S) if (s.q) s.h = (this.floorY - s.y) * this.cm;
    if (this.rest) this.rest.h = H(this.rest.i);
    if (this.low) { this.low.hi = this.low.lo = H(this.low.i); }
    if (this.rep) { this.rep.h0 = H(this.rep.restIdx); this.rep.maxH = H(this.rep.maxIdx); if (this.rep.minIdx != null) this.rep.minH = H(this.rep.minIdx); }
    for (const r of this.reps) { r.h0 = H(r.restIdx); Object.assign(r, this.metrics(r)); }
  };
  Session.prototype._bodyH = function () { return this.cfg.bodyH || 175; };
  // another plate size in px (ring adjusted) or mm: the floor stays under the plate where the bar lay
  Session.prototype.resize = function (Rpx, plateMm) {
    this.floorY += Rpx - this.Rpx; this.Rpx = Rpx; this.cm = (plateMm / 20) / Rpx; this.cmX = this.cm / (this.cosYaw || 1); this._rescaleH();
  };
  Session.prototype._finish = function (catchIdx) {
    const r = this.rep; r.catchIdx = catchIdx; this.state = 'recover'; this.rep = null;
    this.hole = this.S[catchIdx].h > this.Rpx * this.cm + 15 ? this.S[catchIdx].h : null; // resting in the squat is not a new start
    this.low = { hi: r.maxH, lo: this.S[catchIdx].h, i: catchIdx, stand: this.S[catchIdx].h };
    if (!r.peakOut && r.maxH - r.h0 < 20) { for (const s of this.S) if (s.rep === r.n) s.rep = 0; return; } // too small to be a lift
    // a pull to the hips (deadlift up to the hang start) never reaches the shoulders: not a rep. The
    // standing position it ended in is the start of the next lift (e.g. the dip of a hang clean).
    const top = this._bodyH() * 0.6;
    // standing up from the squat after a pause, or a front squat: starts above the floor and is slow
    if (r.h0 > this.Rpx * this.cm + 15) {
      this.smooth(r.liftIdx, r.maxIdx); let v = 0; for (let i = r.liftIdx; i <= r.maxIdx; i++) if (this.S[i].cvy > v) v = this.S[i].cvy;
      if (v < 1) { for (const s of this.S) if (s.rep === r.n) s.rep = 0; this.low.stand = r.maxH; return; }
    }
    if (!r.peakOut && r.maxH < top) {
      for (const s of this.S) if (s.rep === r.n) s.rep = 0;
      const m = this.S[r.maxIdx]; this.state = 'armed'; this.rest = { i: r.maxIdx, x: m.x, h: m.h, t: m.t }; return;
    }
    for (let k = catchIdx + 1; k < this.S.length; k++) this.S[k].rep = 0;
    Object.assign(r, this.metrics(r));
    this.reps.push(r); this.events.push({ type: 'rep', rep: r });
  };
  // centered kinematics (5 frames) used for metrics and results
  Session.prototype.smooth = function (a, b) {
    const S = this.S;
    for (let i = Math.max(0, a); i <= Math.min(S.length - 1, b); i++) {
      const s = S[i]; if (!s.q) { s.cvy = s.cvx = NaN; continue; }
      s.cvy = -slope(S, i, 'y', 2, 2) * this.cm / 100; s.cvx = slope(S, i, 'x', 2, 2) * this.cmX / 100;
    }
  };
  Session.prototype.metrics = function (r) {
    const S = this.S, cm = this.cmX, a = r.liftIdx, c = r.catchIdx, g = this.cfg;
    this.smooth(a - 3, c + 3);
    let pv = -1, pvIdx = a;
    for (let i = a; i <= r.maxIdx; i++) if (S[i].q && S[i].cvy > pv) { pv = S[i].cvy; pvIdx = i; }
    // direction toward the lifter: from settings, else from first-pull drift
    let dir = g.face === 'left' ? 1 : g.face === 'right' ? -1 : 0; // the way the lifter faces along image x: standing left of the bar = facing right
    // Without that the direction is only a guess (a camera that is not quite side-on or level tilts the path),
    // so nothing is said about toward or away: the drift is the largest distance either way.
    const dirSure = dir !== 0;
    if (!dir) {
      let sum = 0, n = 0; const hLim = r.h0 + 0.35 * (r.maxH - r.h0);
      for (let i = a; i <= pvIdx; i++) if (S[i].q && S[i].h < hLim) { sum += S[i].x - r.x0; n++; }
      dir = n && Math.abs(sum / n) * cm > 0.3 ? -Math.sign(sum / n) : (this.lastDir || 1);
      // toward lifter means "back"; back = -dir*(x-x0) ... keep convention: back(i) = -dir*(x-x0)
    }
    this.lastDir = dir;
    const back = i => -dir * (S[i].x - r.x0) * cm; // + = toward lifter
    let mb = a, mbV = 0;
    for (let i = a; i <= pvIdx; i++) if (S[i].q && back(i) > mbV) { mbV = back(i); mb = i; }
    let fwdMax = -Infinity, fwdIdx = mb, dx2 = 0, minBack2 = Infinity;
    for (let i = mb; i <= r.maxIdx; i++) if (S[i].q) {
      const f = -back(i); if (f > fwdMax) { fwdMax = f; fwdIdx = i; }
      dx2 = Math.max(dx2, back(mb) - back(i)); minBack2 = Math.min(minBack2, back(i));
    }
    let dx3 = 0, dx3Idx = c; for (let i = fwdIdx; i <= c; i++) if (S[i].q && back(i) - back(fwdIdx) > dx3) { dx3 = back(i) - back(fwdIdx); dx3Idx = i; }
    let dev = 0, devIdx = a; for (let i = a; i <= c; i++) if (S[i].q) { const d = dirSure ? -back(i) : Math.abs(back(i)); if (d > dev) { dev = d; devIdx = i; } }
    const hang = r.h0 > (g.bodyH || 175) * 0.33;
    // the path types compare with a start line on the floor, so they do not fit a lift from the hang
    const type = !dirSure || hang ? null : fwdMax > 1 ? 1 : minBack2 < 1.5 ? 2 : 3;
    // Receiving the bar: it falls faster and faster until the lifter takes its weight. That is where the
    // falling speed peaks; the lowest point comes later, at the bottom of the squat.
    let recvIdx = c; { let m = -1; for (let i = r.maxIdx + 1; i <= c; i++) { if (!S[i].q || S[i].cvy !== S[i].cvy) continue; if (m < 0 || S[i].cvy < S[m].cvy) m = i; else if (S[m].cvy < -0.3 && S[i].cvy > S[m].cvy * 0.85) break; } if (m >= 0) recvIdx = m; }
    // Phases from height and vertical speed only: sideways movement is not reliable when the camera is not
    // side-on. v = speed over neighbouring frames (gaps skipped).
    const H = g.bodyH || 175, val = i => S[i].q && S[i].cvy === S[i].cvy, V = i => S[i].cvy;
    let fp = a;
    if (hang) { for (let i = a; i <= pvIdx; i++) if (val(i) && (!val(fp) || S[i].h <= S[fp].h)) fp = i; } // lowest point of the dip
    else {
      // end of the first pull: the bar slows for a moment as the knees go back under it, around knee height;
      // without such a dip: where it passes the knees (~0.31 of body height)
      let top = -1, dip = -1;
      for (let i = a; i < pvIdx; i++) if (val(i) && S[i].h > H * 0.2 && S[i].h < H * 0.45) { if (top < 0 || V(i) > V(top)) { if (dip >= 0 && V(i) > V(top) + 0.05) break; top = i; dip = -1; } else if (V(i) < V(top) - 0.03) dip = i; }
      if (top >= 0 && dip >= 0) fp = top;
      else { fp = pvIdx; for (let i = a; i < pvIdx; i++) if (val(i) && S[i].h >= H * 0.31) { fp = i; break; } }
    }
    // hip/thigh contact: the hardest push of the second pull, bar between lower and upper thigh
    let hipIdx = null, best = 0;
    for (let i = fp + 1; i < pvIdx; i++) if (val(i - 1) && val(i + 1) && val(i) && S[i].h > H * 0.36 && S[i].h < H * 0.6) {
      const acc = (V(i + 1) - V(i - 1)) / (S[i + 1].t - S[i - 1].t); if (acc > best) { best = acc; hipIdx = i; }
    }
    const out = {
      yaw: Math.round(Math.acos(Math.min(1, this.cosYaw || 1)) * 180 / Math.PI), dir, dirSure, recvIdx, peakV: pv, peakVIdx: pvIdx, mbIdx: mb, fpIdx: fp, hang, hipIdx, dx1: dirSure && !hang ? mbV : null, dx2: dirSure ? dx2 : null, dx3: dirSure ? dx3 : null, type, dev, devIdx, fwdIdx, dx3Idx,
      maxDevCol: dev <= g.green ? 'g' : dev <= g.amber ? 'a' : 'r',
      maxH: r.peakOut ? NaN : Math.max(...S.slice(a, c + 1).filter(s => s.q).map(s => s.h)),
      maxEst: !!S[r.maxIdx].est || !!this.floorEst,
      catchH: r.peakOut ? NaN : S[c].h,
      recvH: r.peakOut ? NaN : S[recvIdx].h,
      turnover: r.peakOut ? NaN : S[r.maxIdx].t - S[pvIdx].t,
    };
    out.drop = out.maxH - out.recvH;
    return out;
  };
  Session.prototype.phaseAt = function (i) {
    for (let k = this.reps.length - 1; k >= 0; k--) {
      const r = this.reps[k]; if (i < r.restIdx) continue;
      if (i < r.liftIdx) return 'Set-up';
      if (i < r.fpIdx) return r.hang ? 'Dip' : 'First pull';
      if (i < r.peakVIdx) return 'Second pull';
      if (i < r.maxIdx) return 'Turnover';
      if (i < r.recvIdx) return 'Pull under';
      if (i <= r.catchIdx) return 'Catch';
      return 'Recovery';
    }
    return 'Set-up';
  };

  // ---------- plate tracker: optical flow on the plate, checked against its round edge ----------
  // Works on a small cut-out around the plate (get(x, y, w, h) returns that part of the frame as grey,
  // scaled so the plate radius is ~40 px). Each frame:
  // 1) small corner points on the plate (logo, collar, hub, rings) are followed with pyramidal
  //    Lucas-Kanade and checked by following them back again,
  // 2) shift + spin + size are fitted to the points that agree. Points on the wall behind agree with
  //    each other too, so the runner-up motion and the plain prediction are kept as candidates,
  // 3) every candidate is judged on the plate's round edge, its look from hub to rim (the same however
  //    it spins) and how well it continues the movement; the winner's centre is corrected by the edge.
  // Only the part of the plate that is in the picture is used, so it keeps going while the plate is half
  // out of the frame, also with its centre outside. When nothing fits, the plate is lost and circles of
  // the known size are searched around the place it should be.
  let seed = 12345; const rnd = () => ((seed = (seed * 1103515245 + 12345) & 0x7fffffff) / 0x7fffffff);
  const LV = 4, WIN = 5, NP = 121, PB = 14, RAYS = 48; // pyramid levels, half window, window pixels, look bins, edge rays
  const _I = new Float32Array(NP), _GX = new Float32Array(NP), _GY = new Float32Array(NP), _B = new Float32Array(169);
  const RC = Float32Array.from({ length: RAYS }, (_, k) => Math.cos(k / RAYS * 2 * Math.PI)), RS = Float32Array.from({ length: RAYS }, (_, k) => Math.sin(k / RAYS * 2 * Math.PI));

  function pyramid(P, g, w, h, ox, oy) { // reuses P's buffers
    P = P || { l: [] }; P.ox = ox; P.oy = oy;
    for (let l = 0; l < LV; l++) {
      const W = w >> l, H = h >> l, n = W * H; let L = P.l[l];
      if (!L) L = P.l[l] = { g: null, w: 0, h: 0 };
      if (!L.g || L.g.length < n) L.g = new Float32Array(n);
      L.w = W; L.h = H; const o = L.g;
      if (l === 0) { o.set(n === g.length ? g : g.subarray(0, n)); continue; }
      const p = P.l[l - 1], a = p.g, pw = p.w;
      for (let y = 0, k = 0; y < H; y++) for (let x = 0, i = 2 * y * pw; x < W; x++, i += 2, k++) o[k] = (a[i] + a[i + 1] + a[i + pw] + a[i + pw + 1]) * 0.25;
    }
    return P;
  }
  // (2r+1)^2 bilinear samples around (x, y); false when it does not fit in the picture
  function sample(L, x, y, r, out) {
    const x0 = Math.floor(x) - r, y0 = Math.floor(y) - r, n = 2 * r + 1, w = L.w, g = L.g;
    if (!(x0 >= 0 && y0 >= 0 && x0 + n < w && y0 + n < L.h)) return false;
    const fx = x - Math.floor(x), fy = y - Math.floor(y), a = (1 - fx) * (1 - fy), b = fx * (1 - fy), c = (1 - fx) * fy, d = fx * fy;
    for (let v = 0, k = 0; v < n; v++) for (let u = 0, i = (y0 + v) * w + x0; u < n; u++, i++, k++) out[k] = a * g[i] + b * g[i + 1] + c * g[i + w] + d * g[i + w + 1];
    return true;
  }
  // follow one point (frame coords) from pyramid A to B, first guess (gx, gy); result in _p
  const _p = [0, 0];
  function follow(A, B, px, py, gx, gy, top) {
    let dx = gx / (1 << top), dy = gy / (1 << top), seen = false;
    for (let l = top; l >= 0; l--) {
      const s = 1 / (1 << l), a = A.l[l], b = B.l[l], x = (px - A.ox) * s, y = (py - A.oy) * s, qx = (px - B.ox) * s, qy = (py - B.oy) * s;
      let ok = sample(a, x, y, WIN + 1, _B);
      if (ok) {
        let m = 0, gxx = 0, gxy = 0, gyy = 0;
        for (let v = 0, k = 0; v < 11; v++) for (let u = 0, i = (v + 1) * 13 + 1; u < 11; u++, i++, k++) {
          const X = (_B[i + 1] - _B[i - 1]) * 0.5, Y = (_B[i + 13] - _B[i - 13]) * 0.5; _I[k] = _B[i]; m += _B[i]; _GX[k] = X; _GY[k] = Y; gxx += X * X; gxy += X * Y; gyy += Y * Y;
        }
        m /= NP; const det = gxx * gyy - gxy * gxy;
        if (det < 15 * NP) { if (l === 0) return false; ok = false; }
        else for (let it = 0; it < 10; it++) {
          if (!sample(b, qx + dx, qy + dy, WIN, _B)) { ok = false; break; }
          let mb = 0; for (let k = 0; k < NP; k++) mb += _B[k]; mb = m - mb / NP; // brightness may change (glare, shade)
          let bx = 0, by = 0; for (let k = 0; k < NP; k++) { const e = _I[k] - _B[k] - mb; bx += e * _GX[k]; by += e * _GY[k]; }
          const ux = (gyy * bx - gxy * by) / det, uy = (gxx * by - gxy * bx) / det; dx += ux; dy += uy;
          if (!(Math.abs(dx) < 60 && Math.abs(dy) < 60)) return false;
          if (ux * ux + uy * uy < 0.0009) break;
        }
      }
      // near the edge of the picture the coarse levels do not fit: go on with the finer ones
      if (!ok && l === 0) return false; if (ok) seen = true;
      if (l > 0) { dx *= 2; dy *= 2; }
    }
    _p[0] = px + dx; _p[1] = py + dy; return seen;
  }
  // corner points inside the plate, the best one per small cell so they are spread out
  function features(P, cx, cy, rx, ry, have, max) {
    const L = P.l[0], g = L.g, w = L.w, h = L.h, X = cx - P.ox, Y = cy - P.oy, cell = Math.max(4, rx * 0.17), C = new Map(), key = (x, y) => Math.floor((x - X) / cell + 50) * 100 + Math.floor((y - Y) / cell + 50);
    const taken = new Set(have.map(p => key(p[0] - P.ox, p[1] - P.oy)));
    for (let y = Math.max(7, Math.round(Y - ry)); y < Math.min(h - 7, Y + ry); y += 2) for (let x = Math.max(7, Math.round(X - rx)); x < Math.min(w - 7, X + rx); x += 2) {
      if (((x - X) / rx) ** 2 + ((y - Y) / ry) ** 2 > 0.77) continue; // 0.88 of the radius: nothing from behind the plate
      const k = key(x, y); if (taken.has(k)) continue;
      let a = 0, b = 0, c = 0;
      for (let v = -2; v <= 2; v++) for (let u = -2, i = (y + v) * w + x - 2; u <= 2; u++, i++) { const dx = g[i + 1] - g[i - 1], dy = g[i + w] - g[i - w]; a += dx * dx; b += dx * dy; c += dy * dy; }
      const e = (a + c) / 2 - Math.sqrt(((a - c) / 2) ** 2 + b * b), o = C.get(k); if (e > 150 && (!o || e > o[2])) C.set(k, [x + P.ox, y + P.oy, e]);
    }
    return [...C.values()].sort((p, q) => q[2] - p[2]).slice(0, max).map(p => [p[0], p[1]]);
  }
  // similarity q = s*R*p + t from point pairs: the two best supported motions
  function motions(P, Q) {
    const out = []; let idx = P.map((_, i) => i);
    const solve = I => { let ax = 0, ay = 0, bx = 0, by = 0; const m = I.length; for (const i of I) { ax += P[i][0]; ay += P[i][1]; bx += Q[i][0]; by += Q[i][1]; } ax /= m; ay /= m; bx /= m; by /= m;
      let a = 0, b = 0, d = 0; for (const i of I) { const x = P[i][0] - ax, y = P[i][1] - ay, u = Q[i][0] - bx, v = Q[i][1] - by; a += x * u + y * v; b += x * v - y * u; d += x * x + y * y; }
      if (d < 9) return null; const A = a / d, B = b / d, s = Math.hypot(A, B); return s < 0.8 || s > 1.25 ? null : { A, B, tx: bx - (A * ax - B * ay), ty: by - (B * ax + A * ay), s }; };
    for (let round = 0; round < 2 && idx.length >= 4; round++) {
      let best = null;
      for (let it = 0; it < 50; it++) {
        const i = idx[rnd() * idx.length | 0], j = idx[rnd() * idx.length | 0]; if (i === j) continue; const T = solve([i, j]); if (!T) continue;
        const inl = idx.filter(k => (T.A * P[k][0] - T.B * P[k][1] + T.tx - Q[k][0]) ** 2 + (T.B * P[k][0] + T.A * P[k][1] + T.ty - Q[k][1]) ** 2 < 1.7);
        if (!best || inl.length > best.length) best = inl;
      }
      if (!best || best.length < 4) break; const T = solve(best); if (!T) break;
      T.inl = best; T.share = best.length / P.length; out.push(T); const S = new Set(best); idx = idx.filter(k => !S.has(k));
    }
    return out;
  }
  // Fit the plate's outline near an expected oval: edges along rays, the ones that agree on a small
  // shift and size change. Returns {x, y, rx, ry, sup (share of visible rays that agree), vis}.
  function rim(P, cx, cy, rx, ry, wide) {
    const L = P.l[0], g = L.g, w = L.w, h = L.h, X = cx - P.ox, Y = cy - P.oy, R = (rx + ry) / 2, span = Math.max(4, Math.round(R * (wide || 0.2))), E = [];
    let vis = 0;
    for (let k = 0; k < RAYS; k++) {
      const c = RC[k], s = RS[k], r0 = 1 / Math.hypot(c / rx, s / ry), ex = X + c * r0, ey = Y + s * r0;
      if (ex < 2 || ey < 2 || ex > w - 4 || ey > h - 4) { E.push(null); continue; } vis++;
      let d1 = 0, d2 = 0; const e = [], buf = [];
      for (let j = -span - 2; j <= span + 2; j++) {
        const x = X + c * (r0 + j), y = Y + s * (r0 + j), x0 = x | 0, y0 = y | 0;
        if (x < 1 || y < 1 || x0 >= w - 2 || y0 >= h - 2) { buf.push(NaN); continue; }
        const fx = x - x0, fy = y - y0, i = y0 * w + x0;
        buf.push((g[i] * (1 - fx) + g[i + 1] * fx) * (1 - fy) + (g[i + w] * (1 - fx) + g[i + w + 1] * fx) * fy);
      }
      const n = buf.length; // steepness of brightness along the ray; its peaks are edges
      for (let j = 2; j < n + 1; j++) {
        const d = j < n - 2 ? Math.abs(buf[j + 1] - buf[j - 1] + 0.5 * (buf[j + 2] - buf[j - 2])) || 0 : 0;
        if (d2 > 9 && d2 >= d1 && d2 > d) { const q = d1 - 2 * d2 + d; e.push([j - 1 - span - 2 + (q ? 0.5 * (d1 - d) / q : 0), d2]); }
        d1 = d2; d2 = d;
      }
      E.push(e);
    }
    if (vis < RAYS * 0.2) return null;
    // least squares for shift (dx, dy) and size (sx, sy) with a pull towards "no change"
    let dx = 0, dy = 0, sx = 0, sy = 0, n = 0;
    for (let it = 0; it < 5; it++) {
      const gate = R * [0.2, 0.14, 0.1, 0.07, 0.055][it], M = [[3, 0, 0, 0, 0], [0, 3, 0, 0, 0], [0, 0, 12, 0, 0], [0, 0, 0, 12, 0]]; n = 0;
      for (let k = 0; k < RAYS; k++) {
        const e = E[k]; if (!e) continue; const c = RC[k], s = RS[k], q = dx * c + dy * s + sx * c * c + sy * s * s;
        let b = null, bd = gate; for (const o of e) { const d = Math.abs(o[0] - q) * (o[1] > 25 ? 1 : 1.3); if (d < bd) { bd = d; b = o; } }
        if (!b) continue; n++; const f = [c, s, c * c, s * s], wt = Math.min(1, b[1] / 30);
        for (let i = 0; i < 4; i++) { for (let j = 0; j < 4; j++) M[i][j] += wt * f[i] * f[j]; M[i][4] += wt * f[i] * b[0]; }
      }
      if (n < 6) return { x: cx, y: cy, rx, ry, sup: n / vis, vis: vis / RAYS };
      for (let c = 0; c < 4; c++) for (let r = 0; r < 4; r++) if (r !== c) { const f = M[r][c] / M[c][c]; for (let k = c; k < 5; k++) M[r][k] -= f * M[c][k]; }
      dx = M[0][4] / M[0][0]; dy = M[1][4] / M[1][1]; sx = M[2][4] / M[2][2]; sy = M[3][4] / M[3][3];
    }
    return { x: cx + dx, y: cy + dy, rx: rx + sx, ry: ry + sy, sup: n / vis, vis: vis / RAYS };
  }
  // the plate's look: mean brightness in rings from the hub to just outside the rim
  function look(P, cx, cy, rx, ry) {
    const L = P.l[0], g = L.g, w = L.w, h = L.h, X = cx - P.ox, Y = cy - P.oy, o = new Float32Array(PB); let seen = 0;
    for (let b = 0; b < PB; b++) {
      const f = (b + 0.7) / PB * 1.0; let s = 0, n = 0;
      for (let k = 0; k < RAYS; k += 2) { const x = Math.round(X + RC[k] * rx * f), y = Math.round(Y + RS[k] * ry * f); if (x < 0 || y < 0 || x >= w || y >= h) continue; s += g[y * w + x]; n++; }
      if (n >= 4) { o[b] = s / n; seen++; } else o[b] = NaN;
    }
    return seen >= 5 ? o : null;
  }
  // 0..1: how alike two looks are, brightness level and shape together
  function alike(a, b) {
    if (!a || !b) return 0; let d = 0, m = 0, n = 0; for (let i = 0; i < PB; i++) if (a[i] === a[i] && b[i] === b[i]) { m += a[i] - b[i]; n++; } if (n < 5) return 0; m /= n;
    for (let i = 0; i < PB; i++) if (a[i] === a[i] && b[i] === b[i]) d += Math.abs(a[i] - b[i] - m);
    return Math.exp(-(d / n) / 18 - Math.abs(m) / 60);
  }
  // circles of about the known size: every edge votes for the centres it could belong to
  // side: 1 = only circles darker inside than outside, -1 = only brighter, 0 = both
  function circlesNear(P, rx, ry, max, side) {
    const l = 1, L = P.l[l], g = L.g, w = L.w, h = L.h, R = (rx + ry) / 4, M = Math.ceil(R * 1.0), W = w + 2 * M, H = h + 2 * M, acc = new Float32Array(W * H), out = [];
    for (let y = 1; y < h - 1; y++) for (let x = 1; x < w - 1; x++) {
      const i = y * w + x, X = g[i + 1] - g[i - 1], Y = g[i + w] - g[i - w], m = Math.hypot(X, Y); if (m < 14) continue;
      const v = Math.min(m, 50) / 50 + 0.5;
      for (const s of side ? [-side] : [-1, 1]) for (let r = R * 0.88; r <= R * 1.13; r += 1) { const a = Math.round(x + s * X / m * r) + M, b = Math.round(y + s * Y / m * r) + M; if (a > 1 && b > 1 && a < W - 2 && b < H - 2) acc[b * W + a] += v; }
    }
    const sm = new Float32Array(W * H);
    for (let y = 1; y < H - 1; y++) for (let x = 1; x < W - 1; x++) { const i = y * W + x; sm[i] = acc[i] * 2 + acc[i - 1] + acc[i + 1] + acc[i - W] + acc[i + W] + acc[i - W - 1] + acc[i - W + 1] + acc[i + W - 1] + acc[i + W + 1]; }
    for (let q = 0; q < max; q++) {
      let b = 0, bi = -1; for (let i = 0; i < sm.length; i++) if (sm[i] > b) { b = sm[i]; bi = i; } if (bi < 0) break;
      const x = bi % W, y = (bi / W) | 0; out.push([(x - M) * 2 + 0.5 + P.ox, (y - M) * 2 + 0.5 + P.oy]);
      const z = Math.ceil(R * 0.3); for (let yy = Math.max(0, y - z); yy <= Math.min(H - 1, y + z); yy++) sm.fill(0, yy * W + Math.max(0, x - z), yy * W + Math.min(W - 1, x + z) + 1);
    }
    return out;
  }

  // slide the plate's picture from view K over B at quarter size: the best places [x, y, match 0..1]
  function slide(K, B, max) {
    const l = 2, A = K.P.l[l], D = B.l[l], R = (K.r[0] + K.r[1]) / 8, cx = (K.c[0] - K.P.ox) / 4 - 0.375, cy = (K.c[1] - K.P.oy) / 4 - 0.375, ix = Math.round(cx), iy = Math.round(cy), rr = Math.floor(R * 0.9), off = [], val = [];
    for (let y = -rr; y <= rr; y++) for (let x = -rr; x <= rr; x++) if (x * x + y * y <= rr * rr) { const X = ix + x, Y = iy + y; if (X >= 0 && Y >= 0 && X < A.w && Y < A.h) { off.push(x, y); val.push(A.g[Y * A.w + X]); } }
    const n = val.length, M = Math.round(rr * 0.6), out = []; if (n < 60) return out;
    for (let y = -M; y < D.h + M; y++) for (let x = -M; x < D.w + M; x++) {
      let m = 0, a = 0, b = 0, aa = 0, bb = 0, ab = 0;
      for (let k = 0; k < n; k++) { const X = x + off[2 * k], Y = y + off[2 * k + 1]; if (X < 0 || Y < 0 || X >= D.w || Y >= D.h) continue; const p = val[k], q = D.g[Y * D.w + X]; m++; a += p; b += q; aa += p * p; bb += q * q; ab += p * q; }
      if (m < n * 0.4) continue; const va = aa - a * a / m, vb = bb - b * b / m; if (va < 1 || vb < 1) continue;
      const c = (ab - a * b / m) / Math.sqrt(va * vb) - 0.15 * (1 - m / n); if (c > 0.35) out.push([x, y, c]);
    }
    out.sort((p, q) => q[2] - p[2]); const res = [];
    for (const p of out) { if (res.every(q => Math.hypot(q[0] - p[0], q[1] - p[1]) > R * 0.35)) res.push(p); if (res.length >= max) break; }
    return res.map(p => [(p[0] + cx - ix + 0.375) * 4 + B.ox, (p[1] + cy - iy + 0.375) * 4 + B.oy, p[2]]);
  }

  function Plate() { this.ok = false; this.P = null; this.Q = null; this.pts = []; this.n = 0; }
  // get(x, y, w, h) -> grey Float32Array of that part of the frame; W, H = whole frame (work px)
  Plate.prototype.cut = function (get, cx, cy, half) {
    const a = 8, W = this.W, H = this.H; let x0 = Math.max(0, Math.floor((cx - half) / a) * a), y0 = Math.max(0, Math.floor((cy - half) / a) * a);
    const x1 = Math.min(W, Math.ceil((cx + half) / a) * a), y1 = Math.min(H, Math.ceil((cy + half) / a) * a);
    x0 = Math.min(x0, Math.max(0, x1 - 32)); y0 = Math.min(y0, Math.max(0, y1 - 32)); const w = Math.max(16, x1 - x0), h = Math.max(16, y1 - y0);
    const P = pyramid(this.Q, get(x0, y0, w, h), w, h, x0, y0); this.Q = this.P; this.P = P; return P;
  };
  Plate.prototype.init = function (get, W, H, cx, cy, rx, ry, t) {
    this.W = W; this.H = H; this.R0 = [rx, ry || rx]; this.c = [cx, cy]; this.r = [rx, ry || rx]; this.v = [0, 0]; this.t = t; this.lost = 0; this.lt = t; this.lg = [cx, cy];
    const P = this.cut(get, cx, cy, Math.max(...this.r) * 1.7); const m = rim(P, cx, cy, this.r[0], this.r[1]);
    if (m && m.sup > 0.6 && Math.hypot(m.x - cx, m.y - cy) < rx * 0.12) this.c = [m.x, m.y];
    this.look = look(P, this.c[0], this.c[1], this.r[0], this.r[1]); this.look0 = this.look && this.look.slice();
    this.pts = features(P, this.c[0], this.c[1], this.r[0], this.r[1], [], 45); this.ok = true; this.views = [this.view()]; return true;
  };
  Plate.prototype.judge = function (P, x, y, rx, ry, pred, dt, flow) {
    const R = (rx + ry) / 2, m = rim(P, x, y, rx, ry); if (!m) return null;
    const lk = look(P, m.x, m.y, m.rx, m.ry), al = Math.max(alike(lk, this.look), 0.9 * alike(lk, this.look0));
    // how far from where it was heading, against what a bar can do in this time (about 15 m/s2)
    const off = Math.hypot(m.x - pred[0], m.y - pred[1]) / R / (0.25 + 1.5 * dt + 35 * dt * dt);
    return { m, lk, al, off, flow, sc: m.sup + 0.9 * al + (flow ? 0.6 * Math.min(1, flow.inl.length / 14) * Math.min(1, flow.share * 1.6) : 0) - 0.45 * Math.min(2, off) };
  };
  // one new frame at time t. Returns {x, y, q}: 2 = sure, 1 = partly seen or weak, 0 = lost
  Plate.prototype.step = function (get, t) {
    const dt = Math.max(0.005, Math.min(0.5, t - this.t)), [rx, ry] = this.r, R = (rx + ry) / 2; this.t = t; this.n++;
    if (this.lost) return this.find(get, t);
    const pred = [this.c[0] + this.v[0] * dt, this.c[1] + this.v[1] * dt], A = this.P;
    const B = this.cut(get, pred[0], pred[1], R * (1.45 + Math.min(1.6, 0.25 + 30 * dt * dt + 0.5 * Math.hypot(this.v[0], this.v[1]) * dt / R)));
    const gx = pred[0] - this.c[0], gy = pred[1] - this.c[1], Pp = [], Pq = [];
    for (const p of this.pts) {
      if (!follow(A, B, p[0], p[1], gx, gy, LV - 1)) continue; const qx = _p[0], qy = _p[1];
      if (!follow(B, A, qx, qy, p[0] - qx, p[1] - qy, 1) || Math.hypot(_p[0] - p[0], _p[1] - p[1]) > 0.8) continue;
      Pp.push(p); Pq.push([qx, qy]);
    }
    const cs = []; const add = (x, y, f, s) => { const j = this.judge(B, x, y, rx * s, ry * s, pred, dt, f); if (j) { j.x = x; j.y = y; cs.push(j); } };
    for (const T of motions(Pp, Pq)) add(T.A * this.c[0] - T.B * this.c[1] + T.tx, T.B * this.c[0] + T.A * this.c[1] + T.ty, T, Math.max(0.94, Math.min(1.06, T.s)));
    if (!cs.length || cs[0].sc < 1.7) add(pred[0], pred[1], null, 1);
    let b = null; for (const c of cs) if (!b || c.sc > b.sc) b = c;
    if (!b || b.sc < 1.15 || b.m.sup < 0.4) { // not convincing: look for the circle around here at once
      const alt = this.relocate(B, [{ P: A, pts: this.pts, c: this.c, r: this.r }], pred, dt); if (alt && (alt.flow || alt.m.sup >= 0.6) && (!b || alt.sc > b.sc + 0.1)) b = alt;
    }
    // weak edge (glare, half out of the picture): fine as long as many points agree and still look like the plate
    const strong = b && b.flow && b.flow.inl.length >= 8 && b.flow.share > 0.6 && b.al > (Math.hypot(b.x - this.c[0], b.y - this.c[1]) > 1 ? 0.3 : 0.42);
    if (!b || b.m.vis < 0.33 || !(strong ? b.sc >= 0.8 : b.sc >= 0.95 && b.m.sup >= 0.45)) {
      this.P = A; this.Q = B; return this.lose(t, pred, this.view()); // keep the last good view
    }
    return this.take(B, b, t, dt, b.Pq || Pq);
  };
  Plate.prototype.take = function (B, b, t, dt, Pq) {
    const m = b.m, R = (this.r[0] + this.r[1]) / 2;
    // points give smooth motion, the edge stops slow drift: mix by how clear the edge is
    const g = b.flow ? Math.max(0, Math.min(0.5, (m.sup - 0.45) * 1.2)) * (m.vis < 0.6 ? 0.5 : 1) : 1;
    const x = b.x + (m.x - b.x) * g, y = b.y + (m.y - b.y) * g, k = m.sup > 0.6 && m.vis > 0.6 ? 0.15 : 0, lim = (v, r0) => Math.max(r0 * 0.75, Math.min(r0 * 1.3, v));
    this.r = [lim(this.r[0] + (m.rx - this.r[0]) * k, this.R0[0]), lim(this.r[1] + (m.ry - this.r[1]) * k, this.R0[1])];
    const nv = [(x - this.c[0]) / dt, (y - this.c[1]) / dt], a = this.lost ? 1 : 0.75; this.v = [this.v[0] * (1 - a) + nv[0] * a, this.v[1] * (1 - a) + nv[1] * a];
    this.c = [x, y]; this.lt = t; this.lg = this.c; this.lost = 0;
    const u = b.flow && b.flow.inl.length >= 12 && b.flow.share > 0.6 ? 0.3 : m.sup > 0.55 ? 0.15 : 0; // glare and shade change the look
    if (u && b.lk && this.look) for (let i = 0; i < PB; i++) if (b.lk[i] === b.lk[i]) this.look[i] = this.look[i] === this.look[i] ? this.look[i] * (1 - u) + b.lk[i] * u : b.lk[i];
    let pts = b.flow ? b.flow.inl.map(i => Pq[i]) : [];
    pts = pts.filter(p => ((p[0] - x) / this.r[0]) ** 2 + ((p[1] - y) / this.r[1]) ** 2 < 0.85);
    if (pts.length < 28) pts = pts.concat(features(B, x, y, this.r[0], this.r[1], pts, 45 - pts.length));
    this.pts = pts; this.vis = m.vis; this.sup = m.sup;
    // remember how the plate looked at different heights, to find it again after losing it
    if (m.sup > 0.65 && m.vis > 0.9 && pts.length >= 15 && this.views.every(k => Math.abs(k.c[1] - y) > R)) { this.views.push(this.view()); if (this.views.length > 6) this.views.splice(1, 1); }
    return { x, y, q: m.sup >= 0.5 && m.vis >= 0.6 ? 2 : 1, c: Math.min(1, b.sc / 2.2), sc: b.sc, sup: m.sup, vis: m.vis, n: b.flow ? b.flow.inl.length : 0 };
  };
  // Look for the plate anywhere in this cut-out. K = an earlier good view {P, pts, c, r}: its picture is
  // slid over the new one at quarter size, and the best places are confirmed by following its points there.
  // Without a K-match, circles of the right size are tried.
  Plate.prototype.relocate = function (B, Ks, pred, dt) {
    let b = null; const best = j => { if (j && (!b || j.sc > b.sc)) b = j; };
    for (const K of Ks) for (const [x, y, c] of slide(K, B, 3)) {
      const Pp = [], Pq = [];
      for (const p of K.pts) { if (!follow(K.P, B, p[0], p[1], x - K.c[0], y - K.c[1], 2)) continue; const qx = _p[0], qy = _p[1]; if (!follow(B, K.P, qx, qy, p[0] - qx, p[1] - qy, 1) || Math.hypot(_p[0] - p[0], _p[1] - p[1]) > 0.8) continue; Pp.push(p); Pq.push([qx, qy]); }
      const T = motions(Pp, Pq)[0]; if (!T || T.inl.length < 6 || T.inl.length < K.pts.length * 0.25) continue;
      const nx = T.A * K.c[0] - T.B * K.c[1] + T.tx, ny = T.B * K.c[0] + T.A * K.c[1] + T.ty; if (Math.hypot(nx - x, ny - y) > this.r[0] * 0.5) continue;
      const j = this.judge(B, nx, ny, this.r[0], this.r[1], pred, dt, T); if (j) { j.x = nx; j.y = ny; j.Pq = Pq; j.pic = c; j.sc += 0.3 * c; best(j); }
    }
    if (!b || b.sc < 1.2) for (const [x, y] of circlesNear(B, this.r[0], this.r[1], 5)) { const j = this.judge(B, x, y, this.r[0], this.r[1], pred, dt, null); if (j) { j.x = x; j.y = y; best(j); } }
    return b;
  };
  Plate.prototype.view = function () { // a copy of the current good view
    const P = { ox: this.P.ox, oy: this.P.oy, l: this.P.l.map(L => ({ w: L.w, h: L.h, g: L.g.slice(0, L.w * L.h) })) };
    return { P, pts: this.pts.slice(), c: this.c.slice(), r: this.r.slice() };
  };
  Plate.prototype.lose = function (t, pred, K) { this.lost = 1; this.last = K; this.pts = []; return { x: NaN, y: NaN, q: 0, c: 0, px: pred[0], py: pred[1] }; };
  // the video was taken back: start again from where the plate was locked
  Plate.prototype.home = function (t) { this.lost = 1; this.last = this.views[0]; this.pts = []; this.v = [0, 0]; this.lg = this.views[0].c.slice(); this.c = this.lg.slice(); this.r = this.R0.slice(); this.lt = this.t = t; this.look = this.look0 && this.look0.slice(); };
  Plate.prototype.find = function (get, t) {
    this.lost++; const gone = t - this.lt, R = (this.r[0] + this.r[1]) / 2, d = Math.min(gone, 0.15);
    const pred = [this.lg[0] + this.v[0] * d * 0.5, this.lg[1] + this.v[1] * d], miss = { x: NaN, y: NaN, q: 0, c: 0, px: pred[0], py: pred[1] };
    if (gone > 0.5 && this.lost % (gone > 2 ? 10 : 3)) return miss; // out for longer: look now and then, to save battery
    // a different older view each time, besides the last one
    const Ks = [this.last]; this.turn = ((this.turn || 0) + 1) % this.views.length; if (this.views[this.turn] !== this.last) Ks.push(this.views[this.turn]);
    const B = this.cut(get, pred[0], pred[1], R * Math.min(gone > 2 ? 9 : 4.5, 2.4 + gone * 6)), b = this.relocate(B, Ks, pred, Math.min(0.35, gone));
    if (!b || (!(b.flow && gone > 2) && Math.abs(b.m.x - this.lg[0]) > R * (0.5 + 2 * Math.min(1, gone)))) return miss;
    if (b.flow ? b.sc < 1.2 || b.m.sup < 0.4 : b.m.sup < 0.7 || b.al < 0.5 || b.sc < 1.3) return miss;
    if (gone > 0.15) { this.v = [0, 0]; this.c = [b.x, b.y]; }
    return this.take(B, b, t, Math.max(0.02, gone), b.Pq || []);
  };
  // ---------- find the plate by itself ----------
  // g: grey picture of the whole frame (long side ~640). Circles are searched in size bands (in one wide
  // search the many small round things outvote a big plate) and each is judged on what makes a bumper
  // plate: a round edge nearly all the way, even rubber inside it, rings or a hub around the same centre,
  // and a different look right outside. Of the good ones the biggest is the near plate.
  // Made for the start of a lift: circles high up in the picture count less.
  // Returns the candidates, best first: {cx, cy, r, sc, sup, even, edge, hub}. sc >= 0.5 is a safe find.
  function findPlate(g, w, h, opt) {
    opt = opt || {}; const mn = Math.min(w, h), out = plates(g, w, h, opt.rMin), ov = ovals(g, w, h, Math.max(opt.rMin || 0, mn * 0.12));
    // an oval drawn loosely around a round plate counts less than that plate
    for (const o of ov) if (out.some(c => c.sc > o.sc && c.r < o.r && Math.hypot(c.cx - o.cx, c.cy - o.cy) < c.r * 0.7)) o.rank -= 0.15;
    out.push(...ov);
    out.sort((p, q) => q.rank - p.rank);
    const first = (b, sc) => { b.sc = sc; out.splice(out.indexOf(b), 1); out.unshift(b); };
    // a ring inside a plate (raised edge, thick rim seen at an angle): the plate around it, of the same shape, is meant
    let a = out[0], b = a && out.filter(o => o.r > a.r * 1.1 && o.r < a.r * 1.5 && Math.hypot(o.cx - a.cx, o.cy - a.cy) < a.r * 0.4 && o.sup >= 0.8 && o.edge > a.edge && o.sc > a.sc - 0.2 && Math.abs(o.rx / o.r - a.rx / a.r) < 0.15).sort((p, q) => q.sc - p.sc)[0];
    if (b) first(b, Math.max(b.sc, a.sc));
    // A big plate turned away from the camera scores lower than the round, small one on the far end:
    // take the bigger one when it can be the other end of the same bar.
    a = out[0]; b = a && !opt.rMin && nearEnd(a, out.filter(o => o.sc > a.sc - 0.3 || o.sc >= 0.6)); if (b) first(b, b.sc + 0.15);
    return out;
  }
  // the picture made wider, so that ovals become round
  function ovals(g, w, h, rMin) {
    const F = 1.35, W = Math.round(w * F), G = new Float32Array(W * h);
    for (let x = 0; x < W; x++) { const u = Math.max(0, Math.min(w - 1.001, (x + 0.5) / F - 0.5)), i = u | 0, t = u - i; for (let y = 0; y < h; y++) G[y * W + x] = g[y * w + i] * (1 - t) + g[y * w + i + 1] * t; }
    return plates(G, W, h, rMin, Math.min(w, h)).map(o => Object.assign(o, { cx: o.cx / F, rx: o.rx / F }));
  }
  // From the candidates the near end of the bar whose far end is a, or null. Both ends are at the same real
  // height, so for a camera between the floor and head height the bigger one is lower by a limited amount;
  // and they are no further apart than a bar is long (plates taken as 450 mm).
  function nearEnd(a, C) {
    let b = null;
    for (const o of C) {
      const dr = o.r - a.r, dx = Math.abs(o.cx - a.cx), dy = o.cy - a.cy;
      if (o.sc < 0.4 || o.sup < 0.75 || o.even < 0.35 || o.r < a.r * 1.25 || o.r > a.r * 3 || dx < o.rx || dy < -dr * 1.2 || dy > dr * 5) continue;
      if (dx * 225 * (1 / o.r + 1 / a.r) / 2 > 1380 * 1.1) continue;
      if (!b || o.sc > b.sc) b = o;
    }
    return b;
  }
  function plates(g, w, h, rMin, short) {
    const mn = short || Math.min(w, h), P = pyramid(null, g, w, h, 0, 0), out = [];
    const nz = []; for (let i = 3; i < w * h - 3; i += 97) nz.push(Math.abs(g[i] - g[i + 3])); nz.sort((a, b) => a - b); const noise = nz[nz.length * 0.3 | 0]; // grain of the picture
    for (let r0 = rMin || mn * 0.07; r0 < mn * 0.36; r0 *= 1.18) { // each band covers 0.88-1.13 x r0
      const r = r0; let l = 0; while (r / (1 << l) > 26 && l < 2) l++; // search where the plate is ~13-26 px
      const V = { ox: 0, oy: 0, l: P.l.slice(l) }; if (V.l.length < 2) continue;
      const q0 = r / (1 << l);
      for (const [x, y] of circlesNear(V, q0, q0, 12, 1).concat(circlesNear(V, q0, q0, 6, -1))) {
        const f = 1 << l, W = { ox: 0, oy: 0, l: P.l.slice(Math.max(0, l - 1)) }, e = 1 << Math.max(0, l - 1);
        const m0 = rim(W, x * f / e, y * f / e, r / e, r / e, 0.25); if (!m0 || m0.sup < 0.5) continue;
        const m = rim(W, m0.x, m0.y, m0.rx, m0.ry, 0.12) || m0, cx = m.x * e, cy = m.y * e, rx = m.rx * e, ry = m.ry * e;
        if (m.vis < 0.7 || m.sup < 0.6 || rx / ry > 1.12 || rx / ry < 0.6 || out.some(o => Math.hypot(o.cx - cx, o.cy - cy) < ry * 0.15 && Math.abs(o.r / ry - 1) < 0.1)) continue;
        const z = r > 80 ? 2 : r > 36 ? 1 : 0, u = 1 / (1 << z), q = plateLook(P.l[z], cx * u, cy * u, rx * u, ry * u, noise * u); if (q.even < 0.2) continue; out.push(Object.assign({ cx, cy, r: ry, rx, sup: m.sup }, q, { sc: m.sup * 0.6 + q.even * 0.7 + q.edge * 0.9 + q.hub * 0.15 - 1.0 - Math.max(0, 0.4 - cy / h) }));
      }
    }
    // near plate = the biggest of the good ones (its own inner rings score well too)
    for (const o of out) o.rank = o.sc + 0.25 * Math.log(o.r / (mn * 0.12));
    out.sort((a, b) => b.rank - a.rank);
    return out;
  }
  function plateLook(L, cx, cy, rx, ry, noise) {
    const { g, w, h } = L, N = 48, at = (f, k) => { const x = Math.round(cx + Math.cos(k / N * 6.2832) * rx * f), y = Math.round(cy + Math.sin(k / N * 6.2832) * ry * f); return x < 0 || y < 0 || x >= w || y >= h ? NaN : g[y * w + x]; };
    // rubber: along each ring the brightness changes little from one spot to the next (glare changes it
    // slowly; letters and the sleeve are only a small part, so the median counts)
    let ev = 0, n = 0; const inner = [];
    for (const f of [0.6, 0.68, 0.76, 0.84, 0.9]) { const v = []; for (let k = 0; k < N; k++) { const q = Math.abs(at(f, k) - at(f, k + 2)); if (q === q) v.push(q); } if (v.length < 12) continue; v.sort((a, b) => a - b); ev += v[v.length * 0.6 | 0]; n++; }
    const even = n ? Math.exp(-Math.max(0, ev / n - noise) / 9) : 0;
    // edge: just inside against just outside, per direction
    let ed = 0, m = 0; for (let k = 0; k < N; k++) { const a = at(0.9, k), b = at(1.1, k); if (a === a && b === b) { ed += Math.min(1, Math.abs(a - b) / 30); m++; } }
    // hub: something with another brightness in the middle
    const c = []; for (const f of [0.05, 0.1, 0.16, 0.22]) for (let k = 0; k < N; k += 3) { const q = at(f, k); if (q === q) c.push(q); } for (let k = 0; k < N; k++) { const q = at(0.72, k); if (q === q) inner.push(q); }
    const med = median(inner); let far = 0; for (const q of c) if (Math.abs(q - med) > 18) far++;
    return { even, edge: m ? ed / m : 0, hub: Math.min(1, far / (c.length || 1) * 2) };
  }

  // ---------- both ends of the bar ----------
  // near = the plate that is tracked, far = the plate on the other end (found at lock-on, may be null).
  // Both are followed from the moment the bar moves. When the near end goes out of the picture, the bar's
  // movement is read from the far end: it looks smaller there by the ratio of the plate sizes. A far
  // "plate" that does not move with the bar is something else and is dropped.
  // near, far: {p: Plate, k: its px per video px, get}. step returns the near plate's place in video px.
  function Ends(near, far) { this.n = near; this.f = far; this.c0 = near.p.c.map(v => v / near.k); if (far) { this.f0 = far.p.c.map(v => v / far.k); this.g0 = this.gain = near.p.r[1] / near.k / (far.p.r[1] / far.k); } this.on = false; this.ref = null; this.sure = 0; this.bad = 0; this.nap = 0; if (!far) this.g0 = 1; }
  Ends.prototype.step = function (t) {
    if (t < this.n.p.t - 0.05) { this.n.p.home(t); if (this.f) this.f.p.home(t); this.on = false; this.ref = null; this.sure = 0; }
    const n = this.n, p = n.p, r = p.step(n.get, t), kn = n.k; if (r.q) { r.x /= kn; r.y /= kn; } else { r.px /= kn; r.py /= kn; }
    const f = this.f; if (!f) return r;
    const Rf = f.p.r[1] / f.k, want = r.q ? [this.f0[0] + (r.x - this.c0[0]) / this.gain, this.f0[1] + (r.y - this.c0[1]) / this.gain] : null;
    if (!this.on) { // asleep while the bar rests where it was locked
      if (want && Math.hypot(r.x - this.c0[0], r.y - this.c0[1]) * kn < p.r[1] * 0.08) return r;
      this.on = true; f.p.t = t - 0.03;
    }
    if (f.p.lost && want) { const q = f.p; q.lg = want.map(v => v * f.k); q.v = [0, 0]; q.lt = t - 0.05; } // look for it where the bar's movement puts it
    // while the near plate is clearly seen, every third frame of the far one is enough
    if (this.on && r.q === 2 && r.vis > 0.9 && !f.p.lost && ++this.nap % 3) return r;
    const s = f.p.step(f.get, t); if (!s.q) return r;
    s.x /= f.k; s.y /= f.k;
    if (r.q && r.vis > 0.45) {
      // moved with the bar? (bars tilt and turn a little, so some difference is fine)
      const moved = Math.hypot(r.x - this.c0[0], r.y - this.c0[1]) / this.gain, d = Math.hypot(s.x - want[0], s.y - want[1]);
      if (d > Rf * 0.5 + moved * 0.25) { if (++this.bad > 6) this.f = null; f.p.lost = f.p.lost || 1; f.p.last = f.p.last || f.p.views[0]; return r; }
      this.bad = 0; if (moved > Rf * 0.6) this.sure++;
      // the size ratio is only roughly right: the two paths themselves give it better
      if (r.vis > 0.7 && Math.abs(s.y - this.f0[1]) > Rf) { const g = (r.y - this.c0[1]) / (s.y - this.f0[1]); if (g > this.g0 * 0.75 && g < this.g0 * 1.5) this.gain += (g - this.gain) * 0.2; }
      this.ref = [r.x, r.y, s.x, s.y]; r.fx = s.x; r.fy = s.y; return r;
    }
    if (r.q || !this.ref || this.sure < 3) return r;
    const a = this.ref, x = a[0] + (s.x - a[2]) * this.gain, y = a[1] + (s.y - a[3]) * this.gain;
    p.lg = [x * kn, y * kn]; p.lt = Math.max(p.lt, t - 0.1); p.v = f.p.v.map(v => v / f.k * this.gain * kn); // the near plate is looked for there
    return { x, y, q: 1, c: 0.5, far: true, vis: 0, fx: s.x, fy: s.y };
  };
  return { toGray, Plate, Ends, findPlate, nearEnd, measurePlate, findCircles, snapEllipse, Tracker, Session, RW, median, nccAt };
})();
if (typeof module !== 'undefined') module.exports = LG;
