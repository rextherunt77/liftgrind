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
  Session.prototype.add = function (t, x, y, q, frameH) {
    const S = this.S, i = S.length, s = { t, x, y, q, h: NaN, vy: NaN, vx: NaN };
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
    if (isStill) {
      // floor = lowest rest position + plate radius
      if (s.y + this.Rpx > this.floorY + this.Rpx * 0.25) { this.floorY = s.y + this.Rpx; this._rescaleH(); }
      if (st === 'idle' || st === 'recover' || st === 'armed') { this.state = 'armed'; this.rest = { i, x: s.x, h: s.h, t: s.t }; }
    }
    // hang lifts start from the hips or thighs: lifting the bar off the floor to get there is not a rep
    const fromFloor = this.rest && this.rest.h < this.Rpx * this.cm + 15;
    if (this.state === 'armed' && s.q && s.vy > 0.4 && s.h > this.rest.h + 3 && !(this.cfg.hang && fromFloor)) {
      let lift = this.rest.i;
      for (let k = this.rest.i; k <= i; k++) if (S[k].q && Math.abs(S[k].h - this.rest.h) > 1.5) { lift = k; break; }
      this.rep = { n: this.reps.length + 1, restIdx: this.rest.i, liftIdx: lift, x0: this.rest.x, h0: this.rest.h, maxH: s.h, maxIdx: i, peakOut: false, t0: S[lift].t };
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
  Session.prototype._rescaleH = function () { for (const s of this.S) if (s.q) s.h = (this.floorY - s.y) * this.cm; for (const r of this.reps) Object.assign(r, this.metrics(r)); };
  Session.prototype._finish = function (catchIdx) {
    const r = this.rep; r.catchIdx = catchIdx; this.state = 'recover'; this.rep = null;
    if (!r.peakOut && r.maxH - r.h0 < 20) { for (const s of this.S) if (s.rep === r.n) s.rep = 0; return; } // too small to be a lift
    // a pull to the hips (deadlift up to the hang start) never reaches the shoulders: not a rep. The
    // standing position it ended in is the start of the next lift (e.g. the dip of a hang clean).
    const top = (this.cfg.bodyH || 175) * 0.6;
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
    let dir = g.face === 'left' ? -1 : g.face === 'right' ? 1 : 0; // lifter on the left of bar => toward lifter is -x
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
    let dx3 = 0; for (let i = fwdIdx; i <= c; i++) if (S[i].q) dx3 = Math.max(dx3, back(i) - back(fwdIdx));
    let dev = 0, devIdx = a; for (let i = a; i <= c; i++) if (S[i].q) { const d = Math.abs(S[i].x - r.x0) * cm; if (d > dev) { dev = d; devIdx = i; } }
    const type = fwdMax > 1 ? 1 : minBack2 < 1.5 ? 2 : 3;
    // hip/thigh contact: the bar gets bumped away from the lifter, so forward horizontal speed peaks
    let hipIdx = pvIdx, hv = -Infinity;
    for (let i = Math.min(mb, a + ((pvIdx - a) >> 1)); i <= pvIdx; i++) if (S[i].q && dir * S[i].cvx > hv) { hv = dir * S[i].cvx; hipIdx = i; }
    const out = {
      dir, peakV: pv, peakVIdx: pvIdx, mbIdx: mb, hipIdx, dx1: mbV, dx2, dx3, type, dev, devIdx,
      maxDevCol: dev <= g.green ? 'g' : dev <= g.amber ? 'a' : 'r',
      maxH: r.peakOut ? NaN : Math.max(...S.slice(a, c + 1).filter(s => s.q).map(s => s.h)),
      catchH: r.peakOut ? NaN : S[c].h,
      turnover: r.peakOut ? NaN : S[r.maxIdx].t - S[pvIdx].t,
    };
    out.drop = out.maxH - out.catchH;
    return out;
  };
  Session.prototype.phaseAt = function (i) {
    for (let k = this.reps.length - 1; k >= 0; k--) {
      const r = this.reps[k]; if (i < r.restIdx) continue;
      if (i < r.liftIdx) return 'Set-up';
      if (i < r.mbIdx) return 'First pull';
      if (i < r.peakVIdx) return 'Second pull';
      if (i < r.maxIdx) return 'Turnover';
      if (i <= r.catchIdx) return 'Catch';
      return 'Recovery';
    }
    return 'Set-up';
  };

  // ---------- optical flow plate tracker (pyramidal Lucas-Kanade) ----------
  // Many small corner points on the plate (logo, sleeve, collar, rim) are followed from frame to frame
  // through an image pyramid, so a fast bar (50+ px per frame) is still found. Each point is checked by
  // tracking it back again; the plate's move (shift + spin + size) is fitted to the points that agree,
  // and the plate centre is moved with it. A spinning plate is fine: the fit includes rotation.
  let seed = 12345; const rnd = () => ((seed = (seed * 1103515245 + 12345) & 0x7fffffff) / 0x7fffffff);
  function pyr(g, w, h, L) { const P = [{ g, w, h }]; for (let l = 1; l < L; l++) { const p = P[l - 1], w2 = p.w >> 1, h2 = p.h >> 1, o = new Float32Array(w2 * h2);
    for (let y = 0; y < h2; y++) for (let x = 0; x < w2; x++) { const i = 2 * y * p.w + 2 * x; o[y * w2 + x] = (p.g[i] + p.g[i + 1] + p.g[i + p.w] + p.g[i + p.w + 1]) * 0.25; } P.push({ g: o, w: w2, h: h2 }); } return P; }
  function grad(p) { const { g, w, h } = p, gx = new Float32Array(w * h), gy = new Float32Array(w * h);
    for (let y = 1; y < h - 1; y++) for (let x = 1; x < w - 1; x++) { const i = y * w + x; gx[i] = (g[i + 1] - g[i - 1]) * 0.5; gy[i] = (g[i + w] - g[i - w]) * 0.5; } p.gx = gx; p.gy = gy; }
  function bilF(a, w, h, x, y) { const x0 = Math.floor(x), y0 = Math.floor(y); if (x0 < 0 || y0 < 0 || x0 >= w - 1 || y0 >= h - 1) return NaN; const fx = x - x0, fy = y - y0, i = y0 * w + x0;
    return a[i] * (1 - fx) * (1 - fy) + a[i + 1] * fx * (1 - fy) + a[i + w] * (1 - fx) * fy + a[i + w + 1] * fx * fy; }
  // track points pts (level-0 coords) from pyramid A to B; guess = initial displacement per point
  function lk(A, B, pts, guess, win = 5, iters = 12) {
    const L = A.length, out = [];
    for (let k = 0; k < pts.length; k++) {
      let [px, py] = pts[k]; let dx = guess ? guess[k][0] / (1 << (L - 1)) : 0, dy = guess ? guess[k][1] / (1 << (L - 1)) : 0, ok = true;
      for (let l = L - 1; l >= 0; l--) {
        const a = A[l], b = B[l], s = 1 / (1 << l), x = px * s, y = py * s;
        let gxx = 0, gxy = 0, gyy = 0; const n = (2 * win + 1) ** 2, IA = new Float32Array(n), GX = new Float32Array(n), GY = new Float32Array(n); let j = 0;
        for (let v = -win; v <= win; v++) for (let u = -win; u <= win; u++, j++) { const ix = bilF(a.g, a.w, a.h, x + u, y + v), gx = bilF(a.gx, a.w, a.h, x + u, y + v), gy = bilF(a.gy, a.w, a.h, x + u, y + v);
          if (ix !== ix) { ok = false; break; } IA[j] = ix; GX[j] = gx; GY[j] = gy; gxx += gx * gx; gxy += gx * gy; gyy += gy * gy; }
        if (!ok) break;
        const det = gxx * gyy - gxy * gxy; if (det < 1e-3 * n * n) { ok = false; break; }
        for (let it = 0; it < iters; it++) { let bx = 0, by = 0; j = 0;
          for (let v = -win; v <= win; v++) for (let u = -win; u <= win; u++, j++) { const ib = bilF(b.g, b.w, b.h, x + u + dx, y + v + dy); if (ib !== ib) { ok = false; break; } const e = IA[j] - ib; bx += e * GX[j]; by += e * GY[j]; }
          if (!ok) break; const ux = (gyy * bx - gxy * by) / det, uy = (gxx * by - gxy * bx) / det; dx += ux; dy += uy; if (ux * ux + uy * uy < 0.0009) break; }
        if (!ok) break; if (l > 0) { dx *= 2; dy *= 2; }
      }
      out.push(ok ? [px + dx, py + dy] : null);
    }
    return out;
  }
  // good features (min eigenvalue) inside a disc
  function corners(p, cx, cy, r, max, minD) {
    const { w, h, gx, gy } = p, C = [];
    for (let y = Math.max(3, Math.round(cy - r)); y < Math.min(h - 3, cy + r); y++) for (let x = Math.max(3, Math.round(cx - r)); x < Math.min(w - 3, cx + r); x++) {
      if ((x - cx) ** 2 + (y - cy) ** 2 > r * r) continue; let a = 0, b = 0, c = 0;
      for (let v = -2; v <= 2; v++) for (let u = -2; u <= 2; u++) { const i = (y + v) * w + x + u; a += gx[i] * gx[i]; b += gx[i] * gy[i]; c += gy[i] * gy[i]; }
      const e = (a + c) / 2 - Math.sqrt(((a - c) / 2) ** 2 + b * b); C.push([x, y, e]);
    }
    C.sort((p, q) => q[2] - p[2]); const th = C.length ? C[0][2] * 0.03 : 0, out = [];
    for (const q of C) { if (q[2] < th || out.length >= max) break; if (out.every(o => (o[0] - q[0]) ** 2 + (o[1] - q[1]) ** 2 >= minD * minD)) out.push([q[0], q[1]]); }
    return out;
  }
  // similarity from point pairs with RANSAC: q = s*R*p + t
  function simFit(P, Q) {
    const n = P.length; if (n < 3) return null; let best = null;
    const solve = (idx) => { let mpx = 0, mpy = 0, mqx = 0, mqy = 0; for (const i of idx) { mpx += P[i][0]; mpy += P[i][1]; mqx += Q[i][0]; mqy += Q[i][1]; } const m = idx.length; mpx /= m; mpy /= m; mqx /= m; mqy /= m;
      let a = 0, b = 0, d = 0; for (const i of idx) { const x = P[i][0] - mpx, y = P[i][1] - mpy, u = Q[i][0] - mqx, v = Q[i][1] - mqy; a += x * u + y * v; b += x * v - y * u; d += x * x + y * y; }
      if (d < 1e-6) return null; const A = a / d, B = b / d; return { A, B, tx: mqx - (A * mpx - B * mpy), ty: mqy - (B * mpx + A * mpy) }; };
    const ap = (T, p) => [T.A * p[0] - T.B * p[1] + T.tx, T.B * p[0] + T.A * p[1] + T.ty];
    for (let it = 0; it < 60; it++) { const i = rnd() * n | 0; let j = rnd() * n | 0; if (j === i) j = (j + 1) % n; const T = solve([i, j]); if (!T) continue;
      const inl = []; for (let k = 0; k < n; k++) { const q = ap(T, P[k]); if ((q[0] - Q[k][0]) ** 2 + (q[1] - Q[k][1]) ** 2 < 2.25) inl.push(k); }
      if (!best || inl.length > best.length) best = inl; }
    if (!best || best.length < 3) return null; const T = solve(best); T.inl = best; T.ap = ap; return T;
  }

  function Flow() { this.P = null; this.pts = []; this.c = null; this.R = 0; this.vel = [0, 0]; this.ok = false; }
  Flow.prototype.make = function (g, w, h) { const P = pyr(Float32Array.from(g), w, h, 4); P.forEach(grad); return P; }; // a copy: the caller may reuse its buffer
  Flow.prototype.init = function (g, w, h, cx, cy, R) {
    this.P = this.make(g, w, h); this.c = [cx, cy]; this.R = R; this.vel = [0, 0];
    this.pts = corners(this.P[0], cx, cy, R * 1.05, 80, Math.max(2, R * 0.12)); this.ok = this.pts.length >= 8; return this.ok;
  };
  // returns {x, y, q, n}: q 2 = found, 0 = lost (too few points agree, or the plate left the picture)
  Flow.prototype.step = function (g, w, h) {
    const B = this.make(g, w, h), A = this.P; this.P = B;
    if (!this.ok || !A || A[0].w !== w) { this.ok = false; return { x: NaN, y: NaN, q: 0, n: 0 }; }
    const pts = this.pts, fw = lk(A, B, pts, pts.map(() => this.vel)), bk = lk(B, A, fw.map(p => p || [0, 0]), null), P = [], Q = [];
    for (let k = 0; k < pts.length; k++) if (fw[k] && bk[k] && Math.hypot(bk[k][0] - pts[k][0], bk[k][1] - pts[k][1]) <= 1) { P.push(pts[k]); Q.push(fw[k]); }
    const T = simFit(P, Q), sc = T ? Math.hypot(T.A, T.B) : 1;
    if (!T || T.inl.length < Math.max(5, P.length * 0.4) || sc < 0.8 || sc > 1.25) { this.ok = false; return { x: NaN, y: NaN, q: 0, n: T ? T.inl.length : 0 }; }
    const nc = T.ap(T, this.c);
    if (nc[0] < this.R * 0.3 || nc[1] < this.R * 0.3 || nc[0] > w - this.R * 0.3 || nc[1] > h - this.R * 0.3) { this.ok = false; return { x: NaN, y: NaN, q: 0, n: 0 }; }
    this.vel = [nc[0] - this.c[0], nc[1] - this.c[1]]; this.c = nc; this.R *= sc; this.pts = T.inl.map(k => Q[k]);
    // top up the points from the plate as it is now
    if (this.pts.length < 30) for (const p of corners(B[0], nc[0], nc[1], this.R * 1.05, 80, Math.max(2, this.R * 0.12))) if (this.pts.length < 80 && this.pts.every(o => Math.hypot(o[0] - p[0], o[1] - p[1]) > this.R * 0.1)) this.pts.push(p);
    return { x: nc[0], y: nc[1], q: 2, n: T.inl.length };
  };
  return { toGray, Flow, measurePlate, findCircles, snapEllipse, Tracker, Session, RW, median, nccAt };
})();
if (typeof module !== 'undefined') module.exports = LG;
