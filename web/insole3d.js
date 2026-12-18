// insole3d.js — plantilla 3D en WebGL puro (sin librerías). Port de python/insole3d.py.
//   - Capa inferior fija con la marca de cada sensor.
//   - Capa superior: se desplaza en el plano con el cortante (vector por sensor, en mm de dibujo),
//     baja con la compresión y se colorea con el % de carga. Entre capas, "espuma" translúcida
//     y una línea de cada sensor a su imán; flechas del cortante sobre la superficie.
//   - Los valores por sensor se interpolan con el mismo núcleo gaussiano que el mapa 2D.
//   - Ratón: arrastrar = girar, Ctrl+rueda (o pellizcar) = zoom. resetView() vuelve a la isométrica.

const SLAB = 5, GAP = 24, TOP = 4, KZ = 6;        // mm de dibujo (KZ: por mm de compresión)
const NV = 90, NU = 26;                            // resolución de la malla (largo x ancho)
const CMAP = [[0, "#3a4658"], [0.25, "#7b3fbf"], [0.6, "#f0642c"], [1, "#ffe45c"]];
const LIGHT = (() => { const l = [0.45, -0.55, 0.7], n = Math.hypot(...l); return l.map(v => v / n); })();
const FOV = 12;                                    // grados (casi ortográfica, como el visor Python)

const hex = (c, a = 1) => { const n = parseInt(c.slice(1), 16); return [(n >> 16 & 255) / 255, (n >> 8 & 255) / 255, (n & 255) / 255, a]; };
const CM = CMAP.map(([t, c]) => [t, hex(c)]);
function cmap(t) {
  t = Math.min(1, Math.max(0, t));
  for (let i = 1; i < CM.length; i++) if (t <= CM[i][0]) {
    const [t0, a] = CM[i - 1], [t1, b] = CM[i], u = (t - t0) / (t1 - t0);
    return a.map((v, k) => v + (b[k] - v) * u);
  }
  return CM.at(-1)[1];
}
function interp(x, xp, fp) {                        // como np.interp
  if (x <= xp[0]) return fp[0];
  for (let i = 0; i < xp.length - 1; i++)
    if (x < xp[i + 1]) return fp[i] + (fp[i + 1] - fp[i]) * (x - xp[i]) / (xp[i + 1] - xp[i] || 1);
  return fp.at(-1);
}

// ---------- matrices 4x4 (column-major, como las espera WebGL)
function mul(a, b) {
  const o = new Float32Array(16);
  for (let c = 0; c < 4; c++) for (let r = 0; r < 4; r++) {
    let s = 0;
    for (let k = 0; k < 4; k++) s += a[k * 4 + r] * b[c * 4 + k];
    o[c * 4 + r] = s;
  }
  return o;
}
function frustum(fovxDeg, aspect, near, far) {     // fov horizontal, como pyqtgraph
  const r = near * Math.tan(fovxDeg * Math.PI / 360), t = r / aspect;
  return new Float32Array([near / r, 0, 0, 0, 0, near / t, 0, 0, 0, 0, -(far + near) / (far - near), -1, 0, 0, -2 * far * near / (far - near), 0]);
}
function lookAt(eye, c, up) {
  const sub = (a, b) => a.map((v, i) => v - b[i]), nrm = a => { const n = Math.hypot(...a); return a.map(v => v / n); };
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const f = nrm(sub(c, eye)), s = nrm(cross(f, up)), u = cross(s, f);
  return new Float32Array([s[0], u[0], -f[0], 0, s[1], u[1], -f[1], 0, s[2], u[2], -f[2], 0, -dot(s, eye), -dot(u, eye), dot(f, eye), 1]);
}

const VS = `attribute vec3 p; attribute vec4 c; uniform mat4 m; uniform float ps; varying vec4 vc;
void main(){ gl_Position = m * vec4(p, 1.0); gl_PointSize = ps; vc = c; }`;
const FS = `precision mediump float; varying vec4 vc; uniform float rnd;
void main(){ if (rnd > 0.5 && length(gl_PointCoord - 0.5) > 0.5) discard; gl_FragColor = vc; }`;

export class Insole3D {
  // outline: contorno [u, v] normalizado (talón v=0); pts: [{ x, y, color }] en mm, ya espejados si es pie izq
  constructor(canvas, { W, L, sigma, scalePct = 100, mirror = false, outline, pts }) {
    const gl = canvas.getContext("webgl", { antialias: true, premultipliedAlpha: false });
    if (!gl) throw new Error("este navegador no tiene WebGL");
    this.canvas = canvas; this.gl = gl; this.mirror = mirror; this.scalePct = scalePct;
    const n = this.n = pts.length, cx = W / 2, cy = L / 2, fx = x => mirror ? W - x : x;
    this.pos = pts.map(p => [p.x - cx, p.y - cy]);
    this.colors = pts.map(p => hex(p.color || "#ffffff"));

    // malla estructurada (fila i: talón -> punta; columna j: un borde -> el otro)
    const P = outline.map(([u, v]) => [u * W, v * L]), m = P.length;
    let i0 = 0, i1 = 0;
    P.forEach(([, y], i) => { if (y < P[i0][1]) i0 = i; if (y > P[i1][1]) i1 = i; });
    const chain = s => { const o = [], k = ((s * (i1 - i0)) % m + m) % m; for (let q = 0; q <= k; q++) o.push(P[((i0 + s * q) % m + m) % m]); return o; };
    const a = chain(1), b = chain(-1);
    const ay = a.map(p => p[1]), ax = a.map(p => p[0]), by = b.map(p => p[1]), bx = b.map(p => p[0]);
    const N = NV * NU;
    this.rx = new Float32Array(N); this.ry = new Float32Array(N);
    for (let i = 0; i < NV; i++) {
      const v = 0.5 - 0.5 * Math.cos(Math.PI * i / (NV - 1));   // más filas cerca de talón y punta
      const y = a[0][1] + v * (a.at(-1)[1] - a[0][1]);
      const xa = interp(y, ay, ax), xb = interp(y, by, bx);
      for (let j = 0; j < NU; j++) {
        this.rx[i * NU + j] = fx(xa + (j / (NU - 1)) * (xb - xa)) - cx;
        this.ry[i * NU + j] = y - cy;
      }
    }
    const ring = [];
    for (let i = 0; i < NV; i++) ring.push(i * NU);
    for (let j = 1; j < NU; j++) ring.push((NV - 1) * NU + j);
    for (let i = NV - 2; i >= 0; i--) ring.push(i * NU + NU - 1);
    for (let j = NU - 2; j > 0; j--) ring.push(j);
    this.ring = ring;
    const f = [];
    for (let i = 0; i < NV - 1; i++) for (let j = 0; j < NU - 1; j++) {
      const q = [i * NU + j, i * NU + j + 1, (i + 1) * NU + j + 1, (i + 1) * NU + j];
      f.push(q[0], q[1], q[2], q[0], q[2], q[3]);
    }
    this.faces = f;
    // núcleo gaussiano normalizado (malla x sensores) y evaluado en los propios sensores
    const g = (x, y, k) => Math.exp(-((x - this.pos[k][0]) ** 2 + (y - this.pos[k][1]) ** 2) / (2 * sigma ** 2));
    const kernel = (x, y) => { const w = this.pos.map((_, k) => g(x, y, k)), s = Math.max(1, w.reduce((u, v) => u + v, 0)); return w.map(v => v / s); };
    this.kern = Array.from({ length: N }, (_, q) => kernel(this.rx[q], this.ry[q]));
    this.kernPts = this.pos.map(([x, y]) => kernel(x, y));

    // WebGL
    const sh = (type, src) => { const s = gl.createShader(type); gl.shaderSource(s, src); gl.compileShader(s); return s; };
    const prog = gl.createProgram();
    gl.attachShader(prog, sh(gl.VERTEX_SHADER, VS)); gl.attachShader(prog, sh(gl.FRAGMENT_SHADER, FS));
    gl.linkProgram(prog); gl.useProgram(prog);
    this.loc = { p: gl.getAttribLocation(prog, "p"), c: gl.getAttribLocation(prog, "c"),
                 m: gl.getUniformLocation(prog, "m"), ps: gl.getUniformLocation(prog, "ps"), rnd: gl.getUniformLocation(prog, "rnd") };
    gl.enableVertexAttribArray(this.loc.p); gl.enableVertexAttribArray(this.loc.c);
    this.items = {};
    this.buildStatic();
    this.setState(Array.from({ length: n }, () => [0, 0]), Array(n).fill(0), Array(n).fill(0));

    this.resetView();
    this.controls();
    const loop = () => { if (this.canvas.clientWidth) this.draw(); this.raf = requestAnimationFrame(loop); };
    loop();
  }

  // ---------- buffers: cada "item" es un conjunto de vértices (pos + color) y opcionalmente índices
  set(name, mode, pos, col, idx) {
    const gl = this.gl, it = this.items[name] ??= { pb: gl.createBuffer(), cb: gl.createBuffer(), ib: gl.createBuffer() };
    it.mode = mode;
    gl.bindBuffer(gl.ARRAY_BUFFER, it.pb); gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(pos), gl.DYNAMIC_DRAW);
    gl.bindBuffer(gl.ARRAY_BUFFER, it.cb); gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(col), gl.DYNAMIC_DRAW);
    if (idx) { gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, it.ib); gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, new Uint16Array(idx), gl.DYNAMIC_DRAW); }
    it.count = idx ? idx.length : pos.length / 3; it.indexed = !!idx;
  }
  setLines(name, mode, pts, color) {               // color: uno [r,g,b,a] o uno por punto
    const col = [];
    pts.forEach((_, k) => col.push(...(Array.isArray(color[0]) ? color[k] : color)));
    this.set(name, mode, pts.flat(), col);
  }

  // Prisma entre zLo y zHi sobre la malla (x, y): cara superior con color por vértice, paredes sombreadas
  slab(x, y, zLo, zHi, topCol, sideCol) {
    const N = NV * NU, pos = [], col = [], idx = [...this.faces];
    for (let q = 0; q < N; q++) { pos.push(x[q], y[q], zHi[q]); col.push(...topCol(q)); }
    const r = this.ring, m = r.length, sign = this.mirror ? -1 : 1;
    for (let k = 0; k < m; k++) {
      const a = r[k], b = r[(k + 1) % m], base = N + 4 * k;
      pos.push(x[a], y[a], zLo[a], x[b], y[b], zLo[b], x[b], y[b], zHi[b], x[a], y[a], zHi[a]);
      const nx = y[b] - y[a], ny = -(x[b] - x[a]), nn = Math.hypot(nx, ny) + 1e-9;
      const lit = 0.55 + 0.6 * Math.min(1, Math.max(-0.6, sign * (nx * LIGHT[0] + ny * LIGHT[1]) / nn));
      const c = [sideCol[0] * lit, sideCol[1] * lit, sideCol[2] * lit, sideCol[3]];
      for (let t = 0; t < 4; t++) col.push(...c);
      idx.push(base, base + 1, base + 2, base, base + 2, base + 3);
    }
    return [pos, col, idx];
  }

  buildStatic() {
    const N = NV * NU, z0 = new Float32Array(N), zs = new Float32Array(N).fill(SLAB);
    const top = hex("#2b4954");
    const [p, c, i] = this.slab(this.rx, this.ry, z0, zs, () => top, hex("#2f5a68"));
    this.set("bottom", "TRIANGLES", p, c, i);
    const ringAt = z => [...this.ring, this.ring[0]].map(q => [this.rx[q], this.ry[q], z]);
    this.setLines("outline", "LINE_STRIP", ringAt(SLAB + 0.05), hex("#3f5966"));
    this.setLines("rest", "LINE_STRIP", ringAt(SLAB + GAP + TOP + 0.2), [1, 1, 1, 0.35]);
    const sp = [], sc = [], si = [], s = 4;
    this.pos.forEach(([x, y], k) => {
      const b = sp.length / 3;
      sp.push(x - s, y - s, SLAB + 0.1, x + s, y - s, SLAB + 0.1, x + s, y + s, SLAB + 0.1, x - s, y + s, SLAB + 0.1);
      for (let t = 0; t < 4; t++) sc.push(...this.colors[k]);
      si.push(b, b + 1, b + 2, b, b + 2, b + 3);
    });
    this.set("marks", "TRIANGLES", sp, sc, si);
  }

  // shear: [[dx, dy]] por sensor [mm de dibujo, ejes del dibujo]; comp: compresión [mm]; pct: % de carga
  setState(shear, comp, pct) {
    const fin = v => Number.isFinite(v) ? v : 0;
    shear = shear.map(([a, b]) => [fin(a), fin(b)]); comp = comp.map(fin); pct = pct.map(fin);
    const N = NV * NU, x = new Float32Array(N), y = new Float32Array(N), zLo = new Float32Array(N), zHi = new Float32Array(N), pc = new Float32Array(N);
    for (let q = 0; q < N; q++) {
      const w = this.kern[q];
      let sx = 0, sy = 0, c = 0, p = 0;
      for (let k = 0; k < this.n; k++) { sx += w[k] * shear[k][0]; sy += w[k] * shear[k][1]; c += w[k] * comp[k]; p += w[k] * pct[k]; }
      x[q] = this.rx[q] + sx; y[q] = this.ry[q] + sy; zLo[q] = SLAB + GAP - KZ * c; zHi[q] = zLo[q] + TOP; pc[q] = p;
    }
    // sombra en la capa inferior (se corre con el cortante)
    const shp = [], shc = [];
    for (let q = 0; q < N; q++) { shp.push(x[q], y[q], SLAB + 0.15); shc.push(0, 0, 0, 0.35); }
    this.set("shadow", "TRIANGLES", shp, shc, this.faces);
    // espuma: paredes translúcidas del borde inferior al superior, y algunos "hilos"
    const r = this.ring, m = r.length, fp = [], fc = [], fi = [], wires = [];
    for (let k = 0; k < m; k++) {
      const a = r[k], b = r[(k + 1) % m], base = 4 * k;
      fp.push(this.rx[a], this.ry[a], SLAB, this.rx[b], this.ry[b], SLAB, x[b], y[b], zLo[b], x[a], y[a], zLo[a]);
      for (let t = 0; t < 4; t++) fc.push(0.35, 0.63, 0.9, 0.06);
      fi.push(base, base + 1, base + 2, base, base + 2, base + 3);
      if (k % 5 === 0) wires.push([this.rx[a], this.ry[a], SLAB], [x[a], y[a], zLo[a]]);
    }
    this.set("foam", "TRIANGLES", fp, fc, fi);
    this.setLines("wires", "LINES", wires, [0.55, 0.75, 0.95, 0.35]);
    // capa superior (translúcida: deja ver sensor -> imán)
    const [tp, tc, ti] = this.slab(x, y, zLo, zHi, q => { const c = cmap(pc[q] / this.scalePct); return [c[0], c[1], c[2], 0.88]; }, hex("#4a5870", 0.88));
    this.set("top", "TRIANGLES", tp, tc, ti);
    this.setLines("edge", "LINE_STRIP", [...r, r[0]].map(q => [x[q], y[q], zHi[q] + 0.1]), hex("#cfd8e3"));
    const grid = [];
    const seg = list => { for (let t = 0; t < list.length - 1; t++) grid.push(list[t], list[t + 1]); };
    for (let i = 0; i < NV; i += 9) seg(Array.from({ length: NU }, (_, j) => { const q = i * NU + j; return [x[q], y[q], zHi[q] + 0.15]; }));
    for (let j = 0; j < NU; j += 5) seg(Array.from({ length: NV }, (_, i) => { const q = i * NU + j; return [x[q], y[q], zHi[q] + 0.15]; }));
    this.setLines("grid", "LINES", grid, [1, 1, 1, 0.22]);
    // sensor -> imán, y flechas de cortante (x3.5) sobre la superficie
    const pil = [], pilc = [], arr = [], arrc = [], heads = [], headc = [];
    this.pos.forEach(([px, py], k) => {
      let dx = 0, dy = 0, cs = 0;
      for (let s = 0; s < this.n; s++) { const w = this.kernPts[k][s]; dx += w * shear[s][0]; dy += w * shear[s][1]; cs += w * comp[s]; }
      const z = SLAB + GAP - KZ * cs, col = this.colors[k];
      pil.push([px, py, SLAB], [px + dx, py + dy, z]); pilc.push([...col.slice(0, 3), 0.9], [...col.slice(0, 3), 0.9]);
      const a1 = [px + 3.5 * dx, py + 3.5 * dy, z + TOP + 0.4];
      arr.push([px + dx, py + dy, z + TOP + 0.4], a1); arrc.push(col, col);
      if (Math.hypot(dx, dy) > 0.5) { heads.push(a1); headc.push(col); }
    });
    this.setLines("pillars", "LINES", pil, pilc);
    this.setLines("arrows", "LINES", arr, arrc);
    this.setLines("heads", "POINTS", heads, headc.length ? headc : [1, 1, 1, 1]);
  }

  // ---------- cámara
  resetView() { this.elev = 35.26; this.azim = this.mirror ? -135 : -45; this.zoom = 1; }
  controls() {
    const c = this.canvas, ptrs = new Map();
    let pinch0 = 0, zoom0 = 1;
    c.addEventListener("pointerdown", e => { c.setPointerCapture(e.pointerId); ptrs.set(e.pointerId, [e.clientX, e.clientY]);
      if (ptrs.size === 2) { const [p, q] = [...ptrs.values()]; pinch0 = Math.hypot(p[0] - q[0], p[1] - q[1]); zoom0 = this.zoom; } });
    c.addEventListener("pointermove", e => {
      const prev = ptrs.get(e.pointerId);
      if (!prev) return;
      ptrs.set(e.pointerId, [e.clientX, e.clientY]);
      if (ptrs.size === 1) {
        this.azim -= (e.clientX - prev[0]) * 0.4;
        this.elev = Math.min(89, Math.max(-89, this.elev + (e.clientY - prev[1]) * 0.4));
      } else if (ptrs.size === 2 && pinch0) {
        const [p, q] = [...ptrs.values()];
        this.zoom = Math.min(6, Math.max(0.3, zoom0 * Math.hypot(p[0] - q[0], p[1] - q[1]) / pinch0));
      }
    });
    const up = e => { ptrs.delete(e.pointerId); pinch0 = 0; };
    c.addEventListener("pointerup", up); c.addEventListener("pointercancel", up);
    // Ctrl+rueda (el pellizco del touchpad llega así): la rueda sola sigue desplazando la página
    c.addEventListener("wheel", e => { if (!e.ctrlKey) return; e.preventDefault(); this.zoom = Math.min(6, Math.max(0.3, this.zoom * Math.exp(-e.deltaY * 0.002))); }, { passive: false });
  }

  draw() {
    const gl = this.gl, c = this.canvas, dpr = devicePixelRatio || 1;
    const w = Math.round(c.clientWidth * dpr), h = Math.round(c.clientHeight * dpr);
    if (c.width !== w || c.height !== h) { c.width = w; c.height = h; }
    gl.viewport(0, 0, w, h);
    gl.clearColor(0, 0, 0, 0); gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.enable(gl.DEPTH_TEST); gl.enable(gl.BLEND); gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);

    // distancia para que quepa la plantilla (radio ~ media diagonal) en el lado más corto
    const aspect = w / h, R = 160, fovx = FOV * Math.PI / 180, fovy = 2 * Math.atan(Math.tan(fovx / 2) / aspect);
    const dist = R / Math.tan(Math.min(fovx, fovy) / 2) / this.zoom;
    const el = this.elev * Math.PI / 180, az = this.azim * Math.PI / 180, ctr = [0, 0, (SLAB + GAP) / 2];
    const eye = [ctr[0] + dist * Math.cos(el) * Math.cos(az), ctr[1] + dist * Math.cos(el) * Math.sin(az), ctr[2] + dist * Math.sin(el)];
    gl.uniformMatrix4fv(this.loc.m, false, mul(frustum(FOV, aspect, dist / 10, dist * 3), lookAt(eye, ctr, [0, 0, 1])));
    gl.uniform1f(this.loc.ps, 8 * dpr);

    // mismo orden que el visor Python (opacos primero; la capa superior translúcida casi al final)
    for (const name of ["bottom", "outline", "marks", "shadow", "foam", "wires", "pillars", "top", "grid", "edge", "rest", "arrows", "heads"]) {
      const it = this.items[name];
      if (!it || !it.count) continue;
      gl.uniform1f(this.loc.rnd, it.mode === "POINTS" ? 1 : 0);
      gl.bindBuffer(gl.ARRAY_BUFFER, it.pb); gl.vertexAttribPointer(this.loc.p, 3, gl.FLOAT, false, 0, 0);
      gl.bindBuffer(gl.ARRAY_BUFFER, it.cb); gl.vertexAttribPointer(this.loc.c, 4, gl.FLOAT, false, 0, 0);
      if (it.indexed) { gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, it.ib); gl.drawElements(gl[it.mode], it.count, gl.UNSIGNED_SHORT, 0); }
      else gl.drawArrays(gl[it.mode], 0, it.count);
    }
  }
}
