// pie.js — mapa de carga del pie (eje Z) con animación de crecimiento. Port de python/viewer_pie.py
// y, con set3D(true), la plantilla 3D con cortante (insole3d.js, como el botón 3D de python/viewer_grid.py).
// Talón y mediopié pueden ser diferenciales (dos imanes por sensor, clave "diferencial"): en el mapa
// salen como dos puntos, medial y lateral (diferencial.js).
import { Insole3D } from "./insole3d.js";
import * as dif from "./diferencial.js";
const OUTLINE = [[.50,0],[.70,.02],[.82,.08],[.86,.18],[.84,.32],[.86,.46],[.92,.58],[.98,.68],[.97,.78],
  [.90,.85],[.78,.90],[.64,.94],[.50,.97],[.38,1],[.24,1],[.12,.96],[.05,.87],[.02,.74],[.10,.60],
  [.20,.48],[.22,.36],[.18,.20],[.22,.08],[.34,.02]];
const GRID = 2, TRAIL_S = 2;
const STOPS = [[0,[12,16,26]],[.2,[42,40,170]],[.45,[135,62,235]],[.7,[240,70,170]],[1,[255,232,150]]];

// Se usa si no se encuentra pie_config.json (mismos sensores que python/pie_config.json; posiciones aproximadas).
// id = "<bus>:<addr>" como lo informa la ESP32 en la línea S: el mapeo no depende del orden de detección.
const DEMO = { largo_mm: 270, ancho_mm: 105, sigma_mm: 25, umbral_mm: 0.05, umbral_total_mm: 0.3, pie: "der",
  calibracion: { coef: [19.04, -5.1], z_min_mT: 1, z_max_mT: 52, fuente: "demo del simulador" },
  puntos: [{ id: "1:0C", nombre: "Talón", color: "#ff5fa2", x: 50, y: 35, eje_x: "-x", eje_y: "-y", diferencial: difDemo() },
           { id: "1:0F", nombre: "Mediopié", color: "#3ddc84", x: 58, y: 110, diferencial: difDemo() },
           { id: "0:0D", nombre: "Metatarso izq", color: "#ff9f1c", x: 35, y: 185 },
           { id: "0:0E", nombre: "Metatarso der", color: "#22d3ee", x: 82, y: 175 },
           { id: "0:0C", nombre: "Hallux", color: "#a970ff", x: 32, y: 245 }] };
function difDemo() { return { separacion_mm: 20, signo_bx: 1, flexion_max_mm: 3, b_reposo_mT: null, b_max_medial_mT: null, b_max_lateral_mT: null }; }
const FOOT_AXES = { "+x": [1, 0], "-x": [-1, 0], "+y": [0, 1], "-y": [0, -1] };
const FALLBACK = ["#e6194b", "#3cb44b", "#4363d8", "#f58231", "#911eb4"];   // sensores que no están en el config
// "1:c" / "1:0C" -> "1:0C"
export const sensorId = s => { const [b, a] = String(s).split(":"); return `${+b}:${parseInt(a, 16).toString(16).toUpperCase().padStart(2, "0")}`; };

function cmap(t) {
  for (let i = 1; i < STOPS.length; i++) if (t <= STOPS[i][0]) {
    const [t0, a] = STOPS[i - 1], [t1, b] = STOPS[i], u = (t - t0) / (t1 - t0);
    return a.map((v, k) => v + (b[k] - v) * u);
  }
  return STOPS.at(-1)[1];
}
function inside(x, y, poly) {
  let c = false;
  for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
    const [x1, y1] = poly[i], [x2, y2] = poly[j];
    if ((y1 > y) !== (y2 > y) && x < x1 + (y - y1) * (x2 - x1) / (y2 - y1 + 1e-12)) c = !c;
  }
  return c;
}
// Bz [mT] -> distancia imán-sensor [mm]: d = poly(|Bz|^(-1/3)); fuera del rango calibrado se recorta
const dist = (bz, cal) => {
  const a = Math.min(Math.max(Math.abs(bz), cal.z_min_mT), cal.z_max_mT);
  return cal.coef.reduce((s, c) => s * a ** (-1 / 3) + c, 0) + (cal.offset_mm ?? 0);
};

export async function initPie({ canvas, canvas3d, shearInput, status, note, scaleInput, trailBox }) {
  let cfg;
  // web/pie_config.json si existe; si no, el del visor Python (servir desde la raíz del repo)
  for (const url of ["pie_config.json", "../python/pie_config.json"]) {
    try { const r = await fetch(url, { cache: "no-store" }); if (r.ok) { cfg = await r.json(); note("config del pie: " + url); break; } } catch {}
  }
  if (!cfg) { cfg = DEMO; note("no encontré pie_config.json: uso calibración de demostración (5 sensores)"); }
  note("sensores: " + cfg.puntos.map(p => `${p.nombre}=${p.id}`).join(", "));
  note("calibración Bz→d: " + (cfg.calibracion.fuente || "sin descripción"));

  const W = cfg.ancho_mm, L = cfg.largo_mm, fx = x => cfg.pie === "izq" ? W - x : x;
  // idx = posición del sensor en la línea D (undefined si no está conectado); la fija setSensors()
  const pts = cfg.puntos.map(p => ({ ...p, id: sensorId(p.id), color: p.color || "#fff", x: fx(p.x), idx: undefined,
                                     cal: p.calibracion || cfg.calibracion,
                                     ex: FOOT_AXES[p.eje_x ?? "+x"], ey: FOOT_AXES[p.eje_y ?? "+y"] }));
  // puntos del mapa: uno por sensor, dos (medial, lateral) por sensor diferencial; src = su sensor en pts
  const mpts = dif.mapPoints(cfg.puntos).map(q => ({ ...q, x: fx(q.x), color: q.color || "#fff", src: pts[q.row] }));
  const n = mpts.length;
  pts.filter(p => dif.isDif(p)).forEach(p => {
    note(`${p.nombre}: diferencial ` + (dif.calibrated(p.diferencial) ? "calibrado" : "SIN CALIBRAR (Reposo / Máx. medial / Máx. lateral)"));
    dif.check(p.diferencial).forEach(w => note(`  AVISO ${p.nombre}: ${w}`));
  });
  let ids = [];
  // nombre y color del i-ésimo sensor detectado
  const label = i => { const p = pts.find(q => q.idx === i); return p ? { name: p.nombre, color: p.color } : { name: `S${i + 1}`, color: FALLBACK[i % FALLBACK.length] }; };
  function setSensors(list) {
    ids = list.map(sensorId);
    pts.forEach(p => { const i = ids.indexOf(p.id); p.idx = i < 0 ? undefined : i; });
    const miss = pts.filter(p => p.idx === undefined);
    if (miss.length) note("AVISO: no se detectó " + miss.map(p => `${p.nombre} (${p.id})`).join(", "));
  }
  const nx = Math.floor(W / GRID) + 1, ny = Math.floor(L / GRID) + 1;
  const poly = OUTLINE.map(([u, v]) => [fx(u * W), v * L]);
  canvas.style.setProperty("--ar", W / L);

  const mask = new Uint8Array(nx * ny), px = new Float32Array(nx * ny), py = new Float32Array(nx * ny);
  for (let iy = 0; iy < ny; iy++) for (let ix = 0; ix < nx; ix++) {
    const j = (ny - 1 - iy) * nx + ix;                    // y=0 (talón) abajo
    px[j] = ix * GRID; py[j] = iy * GRID; mask[j] = inside(px[j], py[j], poly);
  }
  const off = document.createElement("canvas"); off.width = nx; off.height = ny;
  const octx = off.getContext("2d");

  // acc/recent/lastB guardan { x, y, z } en mT; b0 = campo en la tara, por punto (para el cortante)
  let acc = [], recent = [], lastB = [], state = [], base = null, b0 = null, trail = [], cop = null, flex = [];
  let insole = null, view3d = false;
  const tgt = Array(n).fill(0), inten = Array(n).fill(0), pctT = Array(n).fill(0), pctS = Array(n).fill(0);

  // b = { x, y, z } en mT, o null si la lectura falló
  function feed(i, b, st) {
    state[i] = st;
    if (b === null) return;
    (acc[i] ??= []).push(b);
    const r = (recent[i] ??= []); r.push(b); if (r.length > 150) r.shift();
  }
  const mean = list => ["x", "y", "z"].reduce((o, k) => (o[k] = list.reduce((s, b) => s + b[k], 0) / list.length, o), {});
  function reset() { acc = []; recent = []; lastB = []; state = []; base = null; b0 = null; trail = []; cop = null; flex = []; tgt.fill(0); pctT.fill(0); }
  function tare() {
    b0 = pts.map(p => { const r = recent[p.idx]; return r?.length ? mean(r) : null; });
    base = b0.map((b, k) => b && !dif.isDif(pts[k]) ? dist(b.z, pts[k].cal) : NaN);
    trail = [];
    note("tara (d sin carga): " + pts.map((p, k) => `${p.nombre}=` + (dif.isDif(p) ? "diferencial" : `${base[k].toFixed(2)} mm`)).join(", "));
  }
  // calibración diferencial: guarda la media de las últimas 150 muestras del sensor como la pose dada
  const difSensors = () => pts.flatMap((p, row) => dif.isDif(p) ? [{ row, idx: p.idx, nombre: p.nombre, id: p.id }] : []);
  function capture(row, pose) {
    const p = pts[row], r = recent[p.idx];
    if (!r?.length) return note(`${p.nombre}: sin datos del sensor`);
    const b = mean(r);
    dif.capture(p, pose, [b.x, b.y, b.z]).forEach(note);
    return true;
  }
  const calibText = () => dif.snippet(pts);
  // texto de flexión de un sensor detectado (índice de la línea D), o null si no es diferencial
  function flexText(i) {
    const k = pts.findIndex(p => p.idx === i);
    if (k < 0 || !dif.isDif(pts[k])) return null;
    if (!dif.calibrated(pts[k].diferencial)) return "sin calibrar";
    const a = flex[k];
    return a && a.every(Number.isFinite) ? `flexión M ${(100 * a[0]).toFixed(0)}% · L ${(100 * a[1]).toFixed(0)}%` : "pulsa Tara";
  }

  // cada 33 ms: calcula la carga objetivo de cada sensor
  function update() {
    const bz = pts.map(p => {
      const i = p.idx, a = acc[i];
      if (i === undefined) return undefined;
      if (a?.length) { lastB[i] = mean(a); acc[i] = []; }
      return lastB[i]?.z;
    });
    const full = +scaleInput.value || 3;                  // compresión [mm] que cuenta como 100 %
    let msg, loads = mpts.map(() => 0); cop = null; tgt.fill(0); pctT.fill(0); flex = [];
    if (!base) msg = "Pulsa Tara con el pie sin carga";
    else {
      // carga por sensor [mm]: [c] o, si es diferencial, [c_medial, c_lateral]
      const per = pts.map((p, r) => {
        const out = dif.isDif(p) ? [0, 0] : [0], i = p.idx;
        if (i === undefined || state[i] !== "ok" || bz[r] === undefined) return out;
        if (dif.isDif(p)) {
          const b = lastB[i], ref = b0[r];
          if (!ref) return out;
          const a = flex[r] = dif.unmix([b.x - ref.x, b.y - ref.y, b.z - ref.z], p.diferencial);
          const fmax = p.diferencial.flexion_max_mm ?? 3;
          return a.map(v => v * fmax > cfg.umbral_mm ? v * fmax : 0);   // NaN (sin calibrar) -> 0
        }
        if (!Number.isFinite(base[r])) return out;
        const c = base[r] - dist(bz[r], p.cal);
        return [c > cfg.umbral_mm ? c : 0];
      });
      loads = per.flat();                                 // mismo orden que mpts
      const total = loads.reduce((a, b) => a + b, 0);
      if (total < cfg.umbral_total_mm) msg = `Sin carga (compresión total ${total.toFixed(2)} mm)`;
      else {
        loads.forEach((l, r) => { tgt[r] = Math.min(1, l / full); pctT[r] = 100 * l / total; });
        cop = [0, 1].map(k => mpts.reduce((s, p, r) => s + pctT[r] * (k ? p.y : p.x), 0) / 100);
        trail.push([performance.now(), cop]);
        msg = `Compresión total ${total.toFixed(2)} mm · COP x=${cop[0].toFixed(0)} mm, y=${cop[1].toFixed(0)} mm`;
      }
    }
    const now = performance.now();
    while (trail.length && now - trail[0][0] > TRAIL_S * 1000) trail.shift();
    status.textContent = msg;
    if (view3d) insole.setState(shear(), loads, pctT);
  }

  // Desplazamiento de la capa superior en cada sensor [mm de dibujo], en ejes del dibujo (como viewer_grid.py):
  // ΔB = B − B(tara) en ejes del sensor, × signo de Bz (polaridad del imán), rotado a ejes del pie con
  // eje_x / eje_y y × la sensibilidad del slider (mm por mT, sin calibrar). Uno por punto del mapa;
  // los diferenciales no dan cortante (su Bx es la señal medial/lateral).
  function shear() {
    const k = +shearInput.value || 0;
    return mpts.map(q => {
      const p = q.src, i = p.idx, b = lastB[i], ref = b0?.[q.row];
      if (dif.isDif(p) || i === undefined || state[i] !== "ok" || !b || !ref) return [0, 0];
      const sg = Math.sign(ref.z) || 1, dx = (b.x - ref.x) * sg, dy = (b.y - ref.y) * sg;
      const v = [dx * p.ex[0] + dy * p.ey[0], dx * p.ex[1] + dy * p.ey[1]];
      if (cfg.pie === "izq") v[0] = -v[0];               // el dibujo del pie izquierdo está espejado en x
      return [k * v[0], k * v[1]];
    });
  }

  // Cambia entre el mapa 2D y la plantilla 3D. Devuelve false si no hay WebGL.
  function set3D(on) {
    if (on && !insole) {
      try {
        insole = new Insole3D(canvas3d, { W, L, sigma: cfg.sigma_mm, scalePct: cfg.escala_max_pct ?? 100,
                                          mirror: cfg.pie === "izq", outline: OUTLINE, pts: mpts });
      } catch (e) { note("vista 3D no disponible: " + e.message); return false; }
    }
    view3d = on;
    return true;
  }

  // cada fotograma: suaviza (sube rápido, baja lento) y dibuja
  let tPrev = performance.now();
  function frame(ts) {
    const dt = Math.min(100, ts - tPrev); tPrev = ts;
    for (let r = 0; r < n; r++) {
      inten[r] += (tgt[r] - inten[r]) * (1 - Math.exp(-dt / (tgt[r] > inten[r] ? 90 : 280)));
      pctS[r] += (pctT[r] - pctS[r]) * (1 - Math.exp(-dt / 150));
    }
    render();
    requestAnimationFrame(frame);
  }

  function render() {
    const cw = canvas.clientWidth, ch = canvas.clientHeight;
    if (!cw) return;                                      // vista oculta
    const dpr = devicePixelRatio || 1;
    if (canvas.width !== Math.round(cw * dpr)) { canvas.width = Math.round(cw * dpr); canvas.height = Math.round(ch * dpr); }

    // campo de presión: cada sensor es una mancha que crece (radio) y se enciende (color) con su compresión
    const act = [];
    mpts.forEach((p, k) => { if (inten[k] > 0.01) act.push([p.x, p.y, inten[k], 2 * (cfg.sigma_mm * (0.4 + 0.9 * inten[k])) ** 2]); });
    const img = octx.createImageData(nx, ny), d = img.data;
    for (let j = 0; j < nx * ny; j++) {
      if (!mask[j]) continue;
      let v = 0;
      for (const [x, y, I, s2] of act) v += I * Math.exp(-((px[j] - x) ** 2 + (py[j] - y) ** 2) / s2);
      const [r, g, b] = cmap(Math.min(1, v));
      d[j * 4] = r; d[j * 4 + 1] = g; d[j * 4 + 2] = b; d[j * 4 + 3] = 255;
    }
    octx.putImageData(img, 0, 0);
    const g = canvas.getContext("2d"); g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, cw, ch);
    g.imageSmoothingEnabled = true; g.drawImage(off, 0, 0, cw, ch);
    const X = x => (x + GRID / 2) / (nx * GRID) * cw, Y = y => ch - (y + GRID / 2) / (ny * GRID) * ch;

    g.strokeStyle = "#8fa2b0"; g.lineWidth = 2; g.beginPath();
    poly.forEach(([x, y], i) => i ? g.lineTo(X(x), Y(y)) : g.moveTo(X(x), Y(y))); g.closePath(); g.stroke();

    g.font = "600 12px system-ui"; g.textAlign = "center";
    mpts.forEach((p, k) => {
      const st = p.src.idx === undefined ? "na" : state[p.src.idx], I = inten[k];
      // anillo del color del sensor; rojo/ámbar si hay error/saturación, tenue si no está conectado
      g.strokeStyle = st === "err" ? "#ff4d5e" : st === "sat" ? "#ffb020" : p.color;
      g.globalAlpha = st === "na" ? 0.25 : 0.55 + 0.45 * I;
      g.lineWidth = 3; g.beginPath(); g.arc(X(p.x), Y(p.y), 6 + 10 * I, 0, 7); g.stroke();
      // diferenciales: "M"/"L" en cada imán y el nombre del sensor una vez, centrado entre los dos
      g.fillStyle = p.color; g.fillText(p.lado ? p.lado[0].toUpperCase() : p.nombre, X(p.x), Y(p.y) - 26);
      g.fillText(pctS[k].toFixed(0) + "%", X(p.x), Y(p.y) - 40);
      if (p.lado === "medial") { const o = mpts[k + 1]; g.fillText(p.src.nombre, (X(p.x) + X(o.x)) / 2, Y(p.y) - 56); }
      g.globalAlpha = 1;
    });
    if (trailBox.checked && trail.length > 1) {
      g.strokeStyle = "#19f0c0"; g.lineWidth = 2; g.beginPath();
      trail.forEach(([, c], i) => i ? g.lineTo(X(c[0]), Y(c[1])) : g.moveTo(X(c[0]), Y(c[1]))); g.stroke();
    }
    if (cop) {                                            // cruz del centro de presión
      g.strokeStyle = "#19f0c0"; g.lineWidth = 3; g.beginPath();
      g.moveTo(X(cop[0]) - 9, Y(cop[1])); g.lineTo(X(cop[0]) + 9, Y(cop[1]));
      g.moveTo(X(cop[0]), Y(cop[1]) - 9); g.lineTo(X(cop[0]), Y(cop[1]) + 9); g.stroke();
    }
  }

  setInterval(update, 33);
  requestAnimationFrame(frame);
  return { feed, reset, tare, setSensors, label, set3D, resetView: () => insole?.resetView(),
           difSensors, capture, calibText, flexText };
}
