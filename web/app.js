// app.js — une todo: fuente de datos (simulador, ESP32 por USB o por WiFi) -> protocolo -> pantalla.
import { parseLine, toMilliTesla, signed, SENS_XY, SENS_Z, LIMIT } from "./protocol.js";
import { Simulator } from "./simulator.js";
import { initPie, sensorId } from "./pie.js";
import { RateMeter } from "./rate.js";
import { initGestos } from "./gestos-ui.js";

const WINDOW = 10;                       // segundos visibles
const $ = s => document.querySelector(s);
const css = getComputedStyle(document.documentElement);
const color = n => css.getPropertyValue(n).trim();

let cfg = { gain: 0, res: 2, osr: 0, filt: 2 };
let pie = null, gestos = null;
let ids = [], labels = [];               // por sensor detectado: "bus:addr" y { name, color } (de pie_config.json)
let nSens = 0, t0 = null, tPrev = 0, tWrap = 0, frames = [], last = [], lastErr = [], source = null;
const rate = new RateMeter();   // Fs real, con el reloj de la ESP
let wPrev = null, dRecv = 0;      // última línea W y líneas D recibidas desde entonces
// grabación en CSV (mismo formato que python/registro.py; ver "Grabación en CSV" en el README principal)
let rec = null;                   // { lines, rows, t0, start, name }

// "Metatarso izq" -> "metatarso_izq" (sin tildes ni espacios), único en "used"
function colName(name, used) {
  let s = name.normalize("NFKD").replace(/[^\x00-\x7f]/g, "").toLowerCase().replace(/[^a-z0-9]+/g, "_").replace(/^_+|_+$/g, "") || "s";
  const base = s; for (let k = 2; used.has(s); k++) s = `${base}_${k}`;
  used.add(s); return s;
}
const stamp = (d = new Date()) => d.getFullYear() + [d.getMonth() + 1, d.getDate()].map(v => String(v).padStart(2, "0")).join("")
  + "_" + [d.getHours(), d.getMinutes(), d.getSeconds()].map(v => String(v).padStart(2, "0")).join("");
function recStart() {
  if (!nSens) return note("no se puede grabar: todavía no hay sensores (línea S)");
  const used = new Set(), cols = ids.map((_, i) => colName(labels[i].name, used)), d = new Date();
  rec = { rows: 0, t0: null, start: performance.now(), name: `captura_${stamp(d)}.csv`, lines: [
    `# StrideSensor — captura iniciada ${d.toISOString().slice(0, 10)} ${d.toTimeString().slice(0, 8)}`,
    `# config gain=${cfg.gain} res=${cfg.res} osr=${cfg.osr} filt=${cfg.filt}`,
    "# sensores " + cols.map((c, i) => `${c}=${sensorId(ids[i])}`).join(" "),
    "t_s,t_us," + cols.map(c => `${c}_bx_mT,${c}_by_mT,${c}_bz_mT,${c}_estado`).join(",")] };
  note(`grabando (${rec.name}); se descarga al detener`); recButton();
}
function recStop(reason) {
  if (!rec) return;
  const r = rec; rec = null;
  const a = document.createElement("a");
  a.href = URL.createObjectURL(new Blob([r.lines.join("\n") + "\n"], { type: "text/csv" }));
  a.download = r.name; a.click(); setTimeout(() => URL.revokeObjectURL(a.href), 5000);
  note(`grabación detenida${reason ? " sola: " + reason : ""}: ${r.rows} filas en ${r.name}`); recButton();
}
function recComment(text) { if (rec) rec.lines.push(`# ${rec.t0 !== null ? `t_s=${rec.tLast.toFixed(6)} ` : ""}${text}`); }
function recButton() {
  $("#rec").setAttribute("aria-pressed", !!rec);
  $("#rec").textContent = rec ? `■ Detener (${((performance.now() - rec.start) / 1000).toFixed(0)} s · ${rec.rows} filas)` : "● Grabar CSV";
}

// ---------- registro de mensajes
function note(text) {
  const el = $("#log");
  el.textContent += `${new Date().toTimeString().slice(0, 8)}  ${text}\n`;
  el.textContent = el.textContent.split("\n").slice(-300).join("\n");
  el.scrollTop = el.scrollHeight;
}

// ---------- una línea del protocolo (viene igual del simulador y de la ESP real)
function onLine(raw) {
  if (raw.includes("\uFFFD")) return;                       // ruido del arranque de la ESP
  const m = parseLine(raw);
  if (!m) return;
  if (m.type === "msg") return note(m.text);
  if (m.type === "bad") return note("línea no válida: " + m.line);
  if (m.type === "wifi") return onWifiStats(m);

  if (m.type === "sensors") {
    recStop("cambiaron los sensores (línea S)");
    nSens = m.sensors.length; frames = []; t0 = null;
    last = Array(nSens).fill(null); lastErr = Array(nSens).fill(0);
    ids = m.sensors.map(s => `${s.bus}:${s.addr}`);
    pie?.setSensors(ids); pie?.reset();
    labels = ids.map((_, i) => pie?.label(i) ?? { name: `S${i + 1}`, color: "#ccc" });
    buildCards(); gestos?.reset();
    note(`${nSens} sensor(es): ` + ids.map((id, i) => `${labels[i].name}=bus${id.replace(":", " 0x")}`).join(", "));
  } else if (m.type === "config") {
    cfg = m; recComment(`config gain=${m.gain} res=${m.res} osr=${m.osr} filt=${m.filt}`); syncForm(); pie?.reset(); note(`config: gain=${m.gain} res=${m.res} osr=${m.osr} filt=${m.filt}`);
  } else if (m.type === "data") {
    if (m.sensors.length !== nSens) return;
    if (t0 !== null && m.tUs < tPrev) tWrap += 2 ** 32;    // micros() de 32 bits da la vuelta cada ~71 min
    tPrev = m.tUs;
    const tUs = m.tUs + tWrap;
    rate.add(tUs); dRecv++;
    if (t0 === null) t0 = tUs;
    const t = (tUs - t0) / 1e6;
    const row = rec ? [] : null;
    const v = m.sensors.map((s, i) => {
      const err = s.sm < 0 || (s.sm & 0x10) ? "SM" : s.rm < 0 || (s.rm & 0x10) ? "RM" : null;
      if (err) {
        row?.push(",,,ERR");
        last[i] = { state: "err" }; pie?.feed(i, null, "err");
        if (performance.now() - lastErr[i] > 1000) { lastErr[i] = performance.now(); note(`${labels[i].name} ERR ${err} (sm=${s.sm} rm=${s.rm})`); }
        return null;
      }
      const b = toMilliTesla(s.raw, cfg);
      const sat = ["x", "y", "z"].some(k => Math.abs(signed(s.raw[k], cfg.res)) >= 0.98 * LIMIT[cfg.res]);
      last[i] = { ...b, state: sat ? "sat" : "ok" }; pie?.feed(i, b, sat ? "sat" : "ok");
      row?.push(`${b.x.toFixed(4)},${b.y.toFixed(4)},${b.z.toFixed(4)},${sat ? "SAT" : "OK"}`);
      return b;
    });
    if (rec) {
      rec.t0 ??= tUs; rec.tLast = (tUs - rec.t0) / 1e6; rec.rows++;
      rec.lines.push(`${rec.tLast.toFixed(6)},${m.tUs},${row.join(",")}`);
    }
    frames.push({ t, v });
    gestos?.feed(t, v.map(b => b?.z ?? null));
    while (frames.length && frames[0].t < t - WINDOW - 1) frames.shift();
  }
}

// ---------- estadísticas del enlace WiFi (línea W, una por segundo)
// "mide" = líneas D que produjo la ESP; "llegan" = las que recibió esta página; "descarta" = las que la ESP
// no pudo mandar porque el WiFi no daba abasto. Los contadores son acumulados: se usan diferencias.
function onWifiStats(w) {
  const p = wPrev; wPrev = w;
  const recv = dRecv; dRecv = 0;
  if (!p || w.ms <= p.ms || w.made < p.made) return;          // primera línea o reconexión
  const s = (w.ms - p.ms) / 1000, made = w.made - p.made, drop = w.drop - p.drop;
  $("#wifiStats").hidden = false;
  $("#wifiStats").textContent = `WiFi (${w.chip}): la ESP mide ${(made / s).toFixed(1)} Hz · llegan ${(recv / s).toFixed(1)} Hz`
    + ` · descartadas ${made ? (100 * drop / made).toFixed(1) : "0.0"} %`
    + ` · ${((w.bytes - p.bytes) / s / 1024).toFixed(1)} kB/s · señal ${w.rssi ? w.rssi + " dBm" : "—"}`;
}

// ---------- fuentes de datos
// USB: Web Serial (Chrome/Edge, página servida desde localhost). Mismo protocolo que python/viewer.py.
function serialSource() {
  if (!("serial" in navigator)) {
    setStatus(false, "Sin Web Serial");
    note("este navegador no tiene Web Serial: usa Chrome o Edge y abre la página desde http://localhost");
    return null;
  }
  let port = null, reader = null, alive = true, got = false, reopen = false, watchdog = null;
  const enc = new TextEncoder(), sleep = ms => new Promise(r => setTimeout(r, ms));
  // Si tras abrir no llega NINGUNA línea válida (el firmware siempre habla al menos cada 2 s; un CP2102
  // recién enchufado puede entregar basura con el baud equivocado): 1) reabrir el
  // puerto (CP2102 que se traba si se abre justo al enchufar), 2) reiniciar la ESP por RTS -> EN
  // (ESP que no arrancó al darle corriente), 3) avisar. Igual que Reader en python/viewer.py.
  async function recover(step) {
    try {
      if (step === 1) { note("ninguna línea válida tras abrir el puerto (nada o basura): reabriendo"); reopen = true; await reader?.cancel(); }
      else if (step === 2) {
        note("sigue sin datos: reiniciando la ESP por RTS -> EN (como pulsar EN)");
        await port.setSignals({ dataTerminalReady: false, requestToSend: true }); await sleep(120);
        await port.setSignals({ requestToSend: false }); setTimeout(() => send("cfg"), 1500);
      } else note("ERR la ESP no responde ni tras reiniciarla: revisar cable USB, alimentación y firmware (o pulsar EN)");
    } catch (e) { note("recuperación: " + e.message); }
  }
  (async () => {
    try {
      port = await navigator.serial.requestPort();
      await port.open({ baudRate: 921600 });
      setStatus(true, "ESP32 (USB)");
      await send("cfg");
      let step = 0;
      watchdog = setInterval(() => { if (got || !alive || step >= 3) return clearInterval(watchdog); recover(++step); }, 3000);
      let buf = "";
      while (alive && port.readable) {
        reader = port.readable.pipeThrough(new TextDecoderStream()).getReader();
        try {
          for (;;) {
            const { value, done } = await reader.read();
            if (done) break;
            buf += value;
            const lines = buf.split(/\r?\n/); buf = lines.pop();
            // basta con bytes: un CP2102 recién enchufado puede entregar basura (baud equivocado)
            if (!got && lines.some(l => /^([DSCW],|#)/.test(l))) {
              got = true; if (step) note(step === 1 ? "llegan datos: recuperado al reabrir el puerto" : "llegan datos: recuperado tras reiniciar la ESP");
            }
            lines.forEach(onLine);
          }
        } catch (e) { if (alive) note("lectura serial: " + e.message); }
        finally { reader.releaseLock(); }
        if (reopen && alive) { reopen = false; await port.close(); await port.open({ baudRate: 921600 }); await send("cfg"); }
      }
    } catch (e) { note("puerto serie: " + e.message); }
    if (alive) setStatus(false, "Sin conexión");
  })();
  async function send(c) {
    if (!port?.writable) return;
    const w = port.writable.getWriter();
    try { await w.write(enc.encode(c + "\n")); } finally { w.releaseLock(); }
  }
  return {
    send,
    stop: async () => { alive = false; clearInterval(watchdog); try { await reader?.cancel(); } catch {} try { await port?.close(); } catch {} },
  };
}

// WiFi: WebSocket en ws://<host>/ws (firmware/StrideSensorWiFi o StrideSensorC3WiFi)
function wsSource() {
  const host = location.hostname && !["localhost", "127.0.0.1"].includes(location.hostname) ? location.host : "192.168.4.1";
  const ws = new WebSocket(`ws://${host}/ws`);
  ws.onopen = () => { setStatus(true, `ESP32 (${host})`); ws.send("cfg"); };
  ws.onclose = () => setStatus(false, "Sin conexión");
  ws.onerror = () => note(`no se pudo conectar a ws://${host}/ws`);
  ws.onmessage = e => String(e.data).split("\n").forEach(onLine);
  return { send: c => ws.readyState === 1 && ws.send(c), stop: () => ws.close() };
}

function setMode(mode) {
  recStop("cambió la fuente de datos");
  source?.stop();
  nSens = 0; ids = []; labels = []; frames = []; t0 = null; tWrap = 0; rate.reset(); wPrev = null; dRecv = 0; $("#wifiStats").hidden = true; buildCards(); pie?.reset();
  for (const [id, m] of [["#mSim", "sim"], ["#mUsb", "usb"], ["#mWifi", "wifi"]]) $(id).setAttribute("aria-pressed", mode === m);
  if (mode === "sim") {
    const sim = new Simulator(onLine); sim.start(); source = sim; setStatus(true, "Simulador");
  } else if (mode === "usb") { setStatus(false, "Elige el puerto…"); source = serialSource(); }
  else { setStatus(false, "Conectando…"); source = wsSource(); }
}
function setStatus(on, text) { $("#dot").classList.toggle("on", on); $("#statusText").textContent = text; }

// ---------- tarjetas de sensores
function buildCards() {
  $("#cards").innerHTML = Array.from({ length: nSens }, (_, i) => `
    <div class="card" style="--c:${labels[i].color}">
      <b>${labels[i].name}</b><span class="name">bus${ids[i].replace(":", " 0x")}</span>
      <div class="bz" id="bz${i}">–<small> mT</small></div>
      <span class="chip na" id="st${i}">sin datos</span>
    </div>`).join("");
  for (const d of pie?.difSensors() ?? []) {
    if (d.idx === undefined || d.idx >= nSens) continue;
    const controls = document.createElement("details");
    controls.innerHTML = '<summary>Calibrar mín. / máx.</summary><div class="wrap"></div><small role="status"></small>';
    for (const button of document.querySelectorAll("#difBox [data-pose]")) {
      const b = button.cloneNode(true);
      b.onclick = async () => {
        const ok = await capturePose(d, b.dataset.pose);
        controls.querySelector("small").textContent = ok ? `${b.textContent}: guardado` : "Sin captura: consulta Mensajes";
      };
      controls.querySelector(".wrap").append(b);
    }
    $("#st" + d.idx).parentElement.append(controls);
  }
}
function updateCards() {
  last.forEach((l, i) => {
    if (!l) return;
    const chip = $("#st" + i);
    chip.className = "chip " + (l.state === "ok" ? "" : l.state);
    chip.textContent = { ok: "OK", sat: "Saturado", err: "Error de lectura" }[l.state];
    if (l.state !== "err") {
      const mag = Math.hypot(l.x, l.y, l.z);
      const fl = pie?.flexText(i);                          // sensores diferenciales: flexión medial / lateral
      $("#bz" + i).innerHTML = `${l.z.toFixed(2)}<small> mT · ${fl ?? "|B| " + mag.toFixed(2)}</small>`;
    }
  });
}

// ---------- configuración
const allowed = (o, f) => !((o === 0 && f < 2) || (o === 1 && f === 0));
const tconvMs = (o, f) => { const ax = 67 + 64 * 2 ** o * (2 + 2 ** f); return (220 + 360 + 3 * ax + 259 + 100) / 1000; };
const FIELDS = [["GAIN_SEL", "gain", 8], ["RES", "res", 4], ["OSR", "osr", 4], ["DIG_FILT", "filt", 8]];
$("#form").innerHTML = FIELDS.map(([n, k, c]) => `<label>${n}<select id="f_${k}">${
  Array.from({ length: c }, (_, i) => `<option>${i}</option>`).join("")}</select></label>`).join("");
const sel = () => Object.fromEntries(FIELDS.map(([, k]) => [k, +$("#f_" + k).value]));
function syncForm() { FIELDS.forEach(([, k]) => $("#f_" + k).value = cfg[k]); preview(); }
function preview() {
  const { gain, res, osr, filt } = sel();
  const sxy = SENS_XY[gain] * 2 ** res, sz = SENS_Z[gain] * 2 ** res, ok = allowed(osr, filt);
  $("#preview").innerHTML = `XY ${sxy.toFixed(3)} µT/LSB, ±${(sxy * LIMIT[res] / 1000).toFixed(1)} mT<br>
    Z ${sz.toFixed(3)} µT/LSB, ±${(sz * LIMIT[res] / 1000).toFixed(1)} mT<br>
    Conversión ≈ ${tconvMs(osr, filt).toFixed(2)} ms` + (ok ? "" : `<br><span class="bad">Combinación OSR/FILT no permitida</span>`);
  $("#apply").disabled = !ok;
}
FIELDS.forEach(([, k]) => $("#f_" + k).addEventListener("change", preview));
$("#apply").onclick = () => { const s = sel(); source?.send(`set ${s.gain} ${s.res} ${s.osr} ${s.filt}`); };

// ---------- comandos y log
$("#cmd").addEventListener("keydown", e => {
  if (e.key !== "Enter") return;
  const c = e.target.value.trim(); if (c) { note("> " + c); source?.send(c); } e.target.value = "";
});
$("#copy").onclick = () => navigator.clipboard?.writeText($("#log").textContent);
$("#rec").onclick = () => rec ? recStop() : recStart();
setInterval(() => rec && recButton(), 1000);
$("#mSim").onclick = () => setMode("sim");
$("#mUsb").onclick = () => setMode("usb");
$("#mWifi").onclick = () => setMode("wifi");

// ---------- gráficas (canvas propio, sin librerías)
function draw() {
  const now = frames.length ? frames.at(-1).t : 0;
  ["x", "y", "z"].forEach((ax, k) => {
    const cv = $("#c" + k), dpr = devicePixelRatio || 1, w = cv.clientWidth, h = cv.clientHeight;
    if (cv.width !== Math.round(w * dpr)) { cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr); }
    const g = cv.getContext("2d"); g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, w, h); g.shadowBlur = 0;
    let m = 1;
    for (const f of frames) for (const v of f.v) if (v) m = Math.max(m, Math.abs(v[ax]));
    m *= 1.15;
    const L = 40, X = t => L + (t - (now - WINDOW)) / WINDOW * (w - L - 4), Y = v => h / 2 - v / m * (h / 2 - 8);
    g.font = "11px system-ui"; g.textAlign = "right"; g.textBaseline = "middle"; g.lineWidth = 1;
    for (const v of [-m, -m / 2, 0, m / 2, m]) {
      g.strokeStyle = color("--line"); g.beginPath(); g.moveTo(L, Y(v)); g.lineTo(w, Y(v)); g.stroke();
      g.fillStyle = color("--muted"); g.fillText(v.toFixed(m < 10 ? 1 : 0), L - 5, Y(v));
    }
    const rng = (ax === "z" ? SENS_Z : SENS_XY)[cfg.gain] * 2 ** cfg.res * LIMIT[cfg.res] / 1000;
    if (rng < m) {                                          // línea del rango de la config
      g.setLineDash([5, 4]); g.strokeStyle = color("--muted");
      for (const s of [1, -1]) { g.beginPath(); g.moveTo(L, Y(s * rng)); g.lineTo(w, Y(s * rng)); g.stroke(); }
      g.setLineDash([]);
    }
    for (let i = 0; i < nSens; i++) {
      g.strokeStyle = labels[i].color; g.shadowColor = g.strokeStyle; g.shadowBlur = 6; g.lineWidth = 1.6; g.beginPath();
      let pen = false;
      for (const f of frames) {
        const v = f.v[i];
        if (!v || f.t < now - WINDOW) { pen = false; continue; }
        pen ? g.lineTo(X(f.t), Y(v[ax])) : g.moveTo(X(f.t), Y(v[ax])); pen = true;
      }
      g.stroke();
    }
  });
  requestAnimationFrame(draw);
}

setInterval(updateCards, 100);
setInterval(() => { $("#rate").textContent = nSens ? rate.text(true) : ""; $("#fs").textContent = nSens ? rate.text() : "Fs —"; }, 1000);
// ---------- vistas y tara
// scroll: la portada cambia con el avance (--p, --q, --r) y las secciones aparecen al llegar
const hero = $("#hero"), stage = $("#stage"), clamp = v => Math.max(0, Math.min(1, v));
function onScroll() {
  const p = clamp(-hero.getBoundingClientRect().top / (hero.offsetHeight - innerHeight));
  stage.style.setProperty("--p", p);
  stage.style.setProperty("--q", clamp(p * 2.2));
  stage.style.setProperty("--r", clamp((p - 0.3) * 2.5));
}
addEventListener("scroll", onScroll, { passive: true }); onScroll();
const io = new IntersectionObserver(es => es.forEach(e => e.isIntersecting && e.target.classList.add("in")), { threshold: 0.15 });
document.querySelectorAll(".reveal").forEach(el => io.observe(el));
$("#tare").onclick = async () => {
  recComment("tara");
  if (source instanceof Simulator) { source.rest = true; await new Promise(r => setTimeout(r, 1700)); pie.tare(); gestos?.reset(); source.rest = false; }
  else pie.tare();
};
pie = await initPie({ canvas: $("#pie"), canvas3d: $("#pie3d"), shearInput: $("#shear"), status: $("#pieStatus"), note,
                     scaleInput: $("#scale"), trailBox: $("#trail") });
// vista 3D: misma carga + cortante (ΔBx/ΔBy desde la tara)
$("#v3d").onclick = () => {
  const on = $("#v3d").getAttribute("aria-pressed") !== "true";
  if (!pie.set3D(on)) return;
  $("#v3d").setAttribute("aria-pressed", on);
  $("#v3d").textContent = on ? "Vista 2D" : "Vista 3D";
  stage.classList.toggle("v3d", on);
};
$("#iso").onclick = () => pie.resetView();
// calibración de los imanes diferenciales (talón / mediopié): en el simulador se fuerza la pose pedida
const difs = pie.difSensors();
async function capturePose(d, pose) {
  const sim = source;
  if (sim instanceof Simulator) {
    if (sim.hold) { note("Espera a que termine la captura en curso"); return false; }
    sim.hold = { id: d.id, pose };
    await new Promise(r => setTimeout(r, 1700));
    sim.hold = null;
    if (source !== sim) return false;
  }
  if (!pie.capture(d.row, pose)) return false;
  recComment(`calibración diferencial ${d.nombre}: ${pose}`);
  return true;
}
if (difs.length) {
  $("#difBox").hidden = false;
  $("#difSel").innerHTML = difs.map(d => `<option value="${d.row}">${d.nombre} (${d.id})</option>`).join("");
  document.querySelectorAll("#difBox [data-pose]").forEach(b => b.onclick = () =>
    capturePose(difs.find(d => d.row === +$("#difSel").value), b.dataset.pose));
  $("#difCopy").onclick = () => { const t = pie.calibText(); navigator.clipboard?.writeText(t); note("calibración copiada (pegar en pie_config.json):\n" + t); };
}
$("#shear").oninput = e => $("#shearVal").textContent = e.target.value + " mm/mT";
// Si la página la sirve la propia ESP (firmware *WiFi), conectarse a ella directamente.
const onEsp = await fetch("esp", { cache: "no-store" }).then(r => r.ok).catch(() => false);
gestos = initGestos({ getSource: () => source, getLabels: () => labels, note });
syncForm(); buildCards(); setMode(onEsp ? "wifi" : "sim"); draw();
