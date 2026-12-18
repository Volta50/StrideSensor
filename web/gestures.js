// gestures.js — gestos con el pie: detecta cuándo empieza uno, lo recorta, lo graba y lo clasifica
// con una red neuronal pequeña (MLP) escrita aquí mismo, sin librerías.
//
// Entrada: Bz [mT] de los 5 sensores en cada línea D (feed). Se trabaja con ΔBz = Bz - reposo.
// Un gesto = ventana de 1.8 s que empieza 0.3 s antes de que algún sensor suba más de `umbral`.

export const PTS = 90;              // puntos por sensor en la ventana guardada (cada 20 ms)
const DT = 0.02, PRE = 0.3, WIN = PTS * DT;
const SHIFT = 5, STEP = 3;          // aumento de datos: desplazar ±5 puntos; entrada = 1 de cada 3 puntos
const NIN_PTS = Math.floor((PTS - 2 * SHIFT) / STEP);   // 26 puntos por sensor
const SCALE = 3;                    // mT -> entrada de la red

// ---------------------------------------------------------------- red neuronal (MLP 1 capa oculta)
export class MLP {
  constructor(nIn, nHid, nOut) {
    const he = n => () => (Math.random() * 2 - 1) * Math.sqrt(6 / n);
    this.nIn = nIn; this.nHid = nHid; this.nOut = nOut;
    this.W1 = Array.from({ length: nHid * nIn }, he(nIn)); this.b1 = Array(nHid).fill(0);
    this.W2 = Array.from({ length: nOut * nHid }, he(nHid)); this.b2 = Array(nOut).fill(0);
  }
  forward(x) {
    const { nIn, nHid, nOut, W1, b1, W2, b2 } = this, h = new Array(nHid), o = new Array(nOut);
    for (let j = 0; j < nHid; j++) { let s = b1[j]; for (let i = 0; i < nIn; i++) s += W1[j * nIn + i] * x[i]; h[j] = s > 0 ? s : 0; }
    let mx = -Infinity;
    for (let k = 0; k < nOut; k++) { let s = b2[k]; for (let j = 0; j < nHid; j++) s += W2[k * nHid + j] * h[j]; o[k] = s; mx = Math.max(mx, s); }
    let sum = 0; for (let k = 0; k < nOut; k++) { o[k] = Math.exp(o[k] - mx); sum += o[k]; }
    return { h, p: o.map(v => v / sum) };
  }
  // entrenamiento por mini-lotes con Adam y entropía cruzada
  train(X, Y, { epochs = 150, lr = 0.005, batch = 32, l2 = 1e-4, onEpoch } = {}) {
    const P = [this.W1, this.b1, this.W2, this.b2], M = P.map(a => a.map(() => 0)), V = P.map(a => a.map(() => 0));
    let t = 0, loss = 0;
    const idx = X.map((_, i) => i);
    for (let ep = 0; ep < epochs; ep++) {
      for (let i = idx.length - 1; i > 0; i--) { const j = Math.floor(Math.random() * (i + 1)); [idx[i], idx[j]] = [idx[j], idx[i]]; }
      loss = 0;
      for (let s = 0; s < idx.length; s += batch) {
        const G = P.map(a => new Array(a.length).fill(0)), B = idx.slice(s, s + batch);
        for (const n of B) {
          const x = X[n], { h, p } = this.forward(x);
          loss -= Math.log(p[Y[n]] + 1e-9);
          const d2 = p.slice(); d2[Y[n]] -= 1;
          const d1 = new Array(this.nHid).fill(0);
          for (let k = 0; k < this.nOut; k++) {
            G[3][k] += d2[k];
            for (let j = 0; j < this.nHid; j++) { G[2][k * this.nHid + j] += d2[k] * h[j]; d1[j] += d2[k] * this.W2[k * this.nHid + j]; }
          }
          for (let j = 0; j < this.nHid; j++) {
            if (h[j] <= 0) continue;
            G[1][j] += d1[j];
            for (let i = 0; i < this.nIn; i++) G[0][j * this.nIn + i] += d1[j] * x[i];
          }
        }
        t++;
        P.forEach((a, q) => {
          for (let i = 0; i < a.length; i++) {
            const g = G[q][i] / B.length + (q % 2 === 0 ? l2 * a[i] : 0);
            M[q][i] = 0.9 * M[q][i] + 0.1 * g; V[q][i] = 0.999 * V[q][i] + 0.001 * g * g;
            a[i] -= lr * (M[q][i] / (1 - 0.9 ** t)) / (Math.sqrt(V[q][i] / (1 - 0.999 ** t)) + 1e-8);
          }
        });
      }
      onEpoch?.(ep, loss / idx.length);
    }
    return loss / idx.length;
  }
  toJSON() { return { nIn: this.nIn, nHid: this.nHid, nOut: this.nOut, W1: this.W1, b1: this.b1, W2: this.W2, b2: this.b2 }; }
  static from(o) { const m = new MLP(o.nIn, o.nHid, o.nOut); Object.assign(m, o); return m; }
}

// ventana guardada (5 sensores × PTS, en mT de ΔBz) -> vector de entrada de la red
export function features(win, shift = 0, gain = 1) {
  const x = [];
  for (const s of win) for (let k = 0; k < NIN_PTS; k++) x.push(gain * s[SHIFT + shift + k * STEP] / SCALE);
  return x;
}

// ---------------------------------------------------------------- motor: segmenta, graba, detecta
export class GestureEngine {
  constructor({ nSens = 5, onEvent = () => {} } = {}) {
    this.nSens = nSens; this.onEvent = onEvent;
    this.umbral = 0.35;            // mT sobre el reposo para decir "empezó un gesto"
    this.confianza = 0.8;          // mínimo para aceptar una predicción
    this.escuchaS = 4;             // segundos esperando un gesto tras el de activación
    this.data = {};                // nombre -> [ventanas]
    this.actions = {};             // nombre -> URL
    this.activacion = "";          // nombre del gesto que inicia la lectura ("" = siempre escuchando)
    this.model = null; this.classes = [];
    this.mode = "off";             // off | rec | detect
    this.recName = ""; this.recLeft = 0;
    this.listenUntil = 0;
    this.reset();
  }
  reset() {
    this.hist = [];                // { t, z[] } últimos ~3 s
    this.base = null; this.seg = null; this.quietSince = null; this.busy = true;   // al arrancar: esperar el reposo
  }
  // fase actual, para la interfaz: idle (esperando gesto) · capture (grabando ventana, prog 0–1) · settle (volver al reposo)
  get phase() {
    const t = this.hist.at(-1)?.t ?? 0;
    if (this.seg) return { name: "capture", prog: Math.min(1, (t - this.seg.t0) / WIN) };
    if (this.busy) return { name: "settle" };
    return { name: "idle" };
  }
  rebase() { if (this.hist.length) this.base = this.hist.at(-1).z.slice(); }

  // --- datos en vivo
  feed(t, z) {
    const prev = this.hist.at(-1)?.z;
    z = z.map((v, i) => v ?? prev?.[i] ?? 0);              // sensor con error: repetir el último valor
    this.hist.push({ t, z });
    while (this.hist.length && this.hist[0].t < t - 3) this.hist.shift();
    if (!this.base) this.base = z.slice();
    const d = z.map((v, i) => v - this.base[i]), act = Math.max(...d.map(Math.abs));
    this.level = d;

    if (this.seg) {                                        // grabando una ventana
      if (t >= this.seg.t0 + WIN) { const win = this.cut(this.seg.t0); this.seg = null; this.busy = true; this.quietSince = null; this.onWindow(win); }
      return;
    }
    // señal quieta 0.6 s (sin importar el nivel) = nuevo reposo: corrige un reposo mal tomado,
    // la deriva del imán o un cambio de postura
    const H = this.hist.filter(h => h.t > t - 0.6), still = t - this.hist[0].t > 0.6 &&
      z.every((_, i) => { let lo = Infinity, hi = -Infinity; for (const h of H) { lo = Math.min(lo, h.z[i]); hi = Math.max(hi, h.z[i]); } return hi - lo < Math.max(0.12, this.umbral * 0.4); });
    // Pisar sube Bz: si la señal quieta está por debajo del reposo, el reposo estaba mal (corregir rápido);
    // si está por encima, es un sensor mantenido pisado: NO tomarlo como reposo (solo deriva muy lenta)
    if (still) this.base = this.base.map((b, i) => b + (z[i] < b + this.umbral * 0.5 ? 0.1 : 0.00005) * (z[i] - b));
    if (this.busy) {                                       // esperar a que el pie vuelva al reposo (soltar)
      if (act < this.umbral * 0.5) { this.quietSince ??= t; if (t - this.quietSince > 0.25) this.busy = false; }
      else this.quietSince = null;
      return;
    }
    if (act > this.umbral && !(still && act < this.umbral * 0.5)) { if (this.mode !== "off") this.seg = { t0: t - PRE }; return; }
  }

  // ΔBz remuestreado cada 20 ms desde t0 (interpolación lineal)
  cut(t0) {
    const H = this.hist, out = Array.from({ length: this.nSens }, () => new Array(PTS));
    let j = 0;
    for (let k = 0; k < PTS; k++) {
      const t = t0 + k * DT;
      while (j < H.length - 2 && H[j + 1].t < t) j++;
      const a = H[j], b = H[Math.min(j + 1, H.length - 1)], u = b.t > a.t ? Math.min(1, Math.max(0, (t - a.t) / (b.t - a.t))) : 0;
      for (let i = 0; i < this.nSens; i++) out[i][k] = +((a.z[i] + u * (b.z[i] - a.z[i])) - this.base[i]).toFixed(4);
    }
    return out;
  }

  onWindow(win) {
    if (this.mode === "rec") {
      (this.data[this.recName] ??= []).push(win);
      this.recLeft--;
      this.onEvent({ type: "sample", name: this.recName, left: this.recLeft, win });
      if (this.recLeft <= 0) { this.mode = "off"; this.onEvent({ type: "recDone", name: this.recName }); }
      return;
    }
    if (this.mode !== "detect" || !this.model) return;
    const r = this.predict(win), now = this.hist.at(-1).t;
    const listening = !this.activacion || now < this.listenUntil;
    const ok = r.p >= this.confianza;
    this.onEvent({ type: "pred", ...r, ok, listening, win });
    if (!ok) return;
    if (this.activacion && r.name === this.activacion) {
      this.listenUntil = now + this.escuchaS;
      this.onEvent({ type: "listen", until: this.listenUntil });
    } else if (listening) {
      this.listenUntil = 0;
      this.onEvent({ type: "action", name: r.name, url: this.actions[r.name] || "" });
    }
  }

  // --- grabación y entrenamiento
  record(name, n = 20) { this.mode = "rec"; this.recName = name; this.recLeft = n; this.seg = null; this.busy = true; this.quietSince = null; }   // empieza esperando el reposo
  stop() { this.mode = "off"; this.seg = null; }
  detect() { if (this.model) { this.mode = "detect"; this.listenUntil = 0; this.seg = null; this.busy = true; } return !!this.model; }

  dataset(aug = 12) {
    const classes = Object.keys(this.data).filter(k => this.data[k].length), X = [], Y = [];
    classes.forEach((c, y) => this.data[c].forEach(win => {
      X.push(features(win)); Y.push(y);
      for (let a = 0; a < aug; a++) {                       // copias: desplazadas, más fuertes/suaves y con ruido
        const g = 0.8 + 0.4 * Math.random(), sh = Math.round((Math.random() * 2 - 1) * SHIFT);
        X.push(features(win, sh, g).map(v => v + (Math.random() - 0.5) * 0.03)); Y.push(y);
      }
    }));
    return { X, Y, classes };
  }
  train(opts = {}) {
    const { X, Y, classes } = this.dataset();
    if (classes.length < 2) throw new Error("hacen falta al menos 2 gestos grabados");
    const m = new MLP(X[0].length, 32, classes.length), loss = m.train(X, Y, opts);
    let ok = 0; X.forEach((x, n) => { const p = m.forward(x).p; if (p.indexOf(Math.max(...p)) === Y[n]) ok++; });
    this.model = m; this.classes = classes;
    return { loss, acc: ok / X.length, n: X.length, classes };
  }
  predict(win) {
    const p = this.model.forward(features(win)).p, k = p.indexOf(Math.max(...p));
    return { name: this.classes[k], p: p[k], all: Object.fromEntries(this.classes.map((c, i) => [c, p[i]])) };
  }

  // --- guardar / cargar (localStorage o archivo JSON)
  toJSON() {
    return { v: 1, pts: PTS, dt: DT, data: this.data, actions: this.actions, activacion: this.activacion,
             umbral: this.umbral, confianza: this.confianza, model: this.model?.toJSON() ?? null, classes: this.classes };
  }
  load(o) {
    if (!o || o.v !== 1) return;
    this.data = o.data || {}; this.actions = o.actions || {}; this.activacion = o.activacion || "";
    this.umbral = o.umbral ?? this.umbral; this.confianza = o.confianza ?? this.confianza;
    this.model = o.model ? MLP.from(o.model) : null; this.classes = o.classes || [];
  }
}
