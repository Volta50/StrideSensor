// gestos-ui.js — sección "Gestos": control manual del simulador + grabar / entrenar / detectar / acción.
import { GestureEngine, PTS } from "./gestures.js";
import { Simulator, SIM_GESTURES, REST_BZ } from "./simulator.js";

const KEY = "stridesensor.gestos";
const $ = s => document.querySelector(s);
const esc = s => String(s).replace(/[&<>"']/g, c => `&#${c.charCodeAt(0)};`);

export function initGestos({ getSource, getLabels, note }) {
  const sim = () => { const s = getSource(); return s instanceof Simulator ? s : null; };
  const eng = new GestureEngine({ onEvent });
  try { eng.load(JSON.parse(localStorage.getItem(KEY))); } catch {}
  const save = () => localStorage.setItem(KEY, JSON.stringify(eng.toJSON()));
  const names = () => Array.from({ length: 5 }, (_, i) => getLabels()[i]?.name ?? `S${i + 1}`);
  const colors = () => Array.from({ length: 5 }, (_, i) => getLabels()[i]?.color ?? "#ccc");
  let lastWin = null;

  // ---------------------------------------------------------------- simulador manual
  function buildSliders() {
    const s = sim();
    $("#gsSliders").innerHTML = names().map((n, i) => `
      <label class="gs"><span><b style="color:${colors()[i]}">${i + 1}</b> ${esc(n)} <output id="gsv${i}">—</output></span>
      <input type="range" id="gs${i}" min="0" max="5" step="0.05" value="${(s?.manual[i] ?? REST_BZ).toFixed(2)}" aria-label="Bz de ${esc(n)} en mT"></label>`).join("");
    for (let i = 0; i < 5; i++) $("#gs" + i).oninput = e => { const s = sim(); if (s) { s.manual[i] = +e.target.value; setMode("manual"); } };
  }
  function setMode(m) {
    const s = sim(); if (!s) return;
    s.mode = m;
    $("#gsPaso").setAttribute("aria-pressed", m === "paso"); $("#gsManual").setAttribute("aria-pressed", m === "manual");
  }
  let userPaso = false;   // la pisada automática se leería como gestos: solo si el usuario la elige
  $("#gsPaso").onclick = () => { userPaso = true; setMode("paso"); };
  $("#gsManual").onclick = () => setMode("manual");
  $("#gsRest").onclick = () => { const s = sim(); if (!s) return; s.manual.fill(REST_BZ); buildSliders(); setMode("manual"); };
  $("#gsPress").oninput = e => { $("#gsPressV").textContent = (+e.target.value).toFixed(1) + " mT"; const s = sim(); if (s) s.pressBz = +e.target.value; };
  $("#gsNoise").oninput = e => { $("#gsNoiseV").textContent = (+e.target.value).toFixed(2) + " mT"; const s = sim(); if (s) s.noise = +e.target.value; };
  $("#gsDemo").innerHTML = Object.keys(SIM_GESTURES).map(n => `<button class="btn ghost" data-g="${esc(n)}">${esc(n)}</button>`).join("");
  $("#gsDemo").onclick = e => {
    const n = e.target.dataset?.g, s = sim(); if (!n || !s) return;
    setMode("manual"); s.playGesture(n, $("#gsVary").checked);
  };
  // teclas 1–5: mantener pulsada = pisar ese sensor
  const typing = () => ["INPUT", "SELECT", "TEXTAREA"].includes(document.activeElement?.tagName) && document.activeElement.type !== "range";
  addEventListener("keydown", e => {
    const i = +e.key - 1, s = sim();
    if (!s || typing() || !(i >= 0 && i < 5) || e.repeat) return;
    setMode("manual"); s.held[i] = true;
  });
  addEventListener("keyup", e => { const i = +e.key - 1, s = sim(); if (s && i >= 0 && i < 5) s.held[i] = false; });
  addEventListener("blur", () => sim()?.held.fill(false));

  // ---------------------------------------------------------------- gestos
  function renderList() {
    const rows = Object.keys(eng.data).map(n => `
      <tr><td><b>${esc(n)}</b></td><td>${eng.data[n].length}</td>
      <td><input data-url="${esc(n)}" value="${esc(eng.actions[n] || "")}" placeholder="https://www.youtube.com/watch?v=…" aria-label="Acción de ${esc(n)}"></td>
      <td><button class="btn ghost sm" data-more="${esc(n)}" title="Grabar 5 muestras más">+5</button>
          <button class="btn ghost sm" data-del="${esc(n)}" title="Borrar gesto">✕</button></td></tr>`).join("");
    $("#gList").innerHTML = rows || `<tr><td colspan="4" class="help">Aún no hay gestos. Escribe un nombre y pulsa «Grabar 20».</td></tr>`;
    const act = $("#gAct");
    act.innerHTML = `<option value="">(ninguno: siempre escuchando)</option>` +
      Object.keys(eng.data).map(n => `<option ${n === eng.activacion ? "selected" : ""}>${esc(n)}</option>`).join("");
    $("#gModel").textContent = eng.model ? `Modelo: ${eng.classes.join(" · ")}` : "Sin modelo entrenado";
    detectBtn();
  }
  $("#gList").addEventListener("change", e => { const n = e.target.dataset.url; if (n !== undefined) { eng.actions[n] = e.target.value.trim(); save(); } });
  $("#gList").onclick = e => {
    const d = e.target.dataset;
    if (d.del && confirm(`¿Borrar el gesto «${d.del}» y sus muestras?`)) { delete eng.data[d.del]; delete eng.actions[d.del]; save(); renderList(); }
    if (d.more) startRec(d.more, 5);
  };
  function startRec(name, n) {
    if (!name) return $("#gName").focus();
    if (sim()?.mode === "paso") { setMode("manual"); note("gestos: simulador en Manual para grabar"); }
    eng.record(name, n); detectBtn();
    status(`Grabando «${name}»: haz el gesto ${n} veces, volviendo al reposo entre cada una (faltan ${n})`, "rec");
  }
  $("#gRec").onclick = () => startRec($("#gName").value.trim(), 20);
  $("#gName").addEventListener("keydown", e => e.key === "Enter" && $("#gRec").click());
  $("#gStop").onclick = () => { eng.stop(); status("Grabación parada"); renderList(); arm(false); };
  $("#gRebase").onclick = () => { eng.rebase(); note("gestos: reposo = lectura actual"); };
  $("#gTrain").onclick = async () => {
    status("Entrenando…"); await new Promise(r => setTimeout(r, 30));
    try {
      const r = eng.train();
      save(); renderList(); arm(false);
      status(`Entrenado: ${r.classes.length} gestos, acierto ${(100 * r.acc).toFixed(1)} % en ${r.n} ejemplos. ${sleepMsg()}`);
      note(`gestos: modelo entrenado (${r.classes.join(", ")})`);
    } catch (e) { status(e.message, "bad"); }
  };
  $("#gAct").onchange = e => { eng.activacion = e.target.value; save(); arm(); };
  $("#gThr").oninput = e => { eng.umbral = +e.target.value; $("#gThrV").textContent = eng.umbral.toFixed(2) + " mT"; save(); };
  $("#gConf").oninput = e => { eng.confianza = +e.target.value; $("#gConfV").textContent = Math.round(eng.confianza * 100) + " %"; save(); };
  // La detección queda siempre encendida («dormida», esperando el gesto de activación) en cuanto hay
  // un modelo; solo se apaga mientras se graba o si el usuario pulsa «Pausar».
  let paused = false;
  const sleepMsg = () => eng.activacion ? `Dormido: haz «${eng.activacion}» para empezar la lectura` : "Escuchando gestos (sin gesto de activación)…";
  function arm(msg = true) {
    if (!eng.model || paused || eng.mode === "rec") return detectBtn();
    eng.detect(); detectBtn();
    if (msg) status(sleepMsg(), eng.activacion ? "" : "listen");
  }
  function detectBtn() {
    const b = $("#gDetect"); b.disabled = !eng.model;
    b.setAttribute("aria-pressed", paused);
    b.textContent = paused ? "Reanudar detección" : "Pausar detección";
  }
  $("#gDetect").onclick = () => {
    paused = !paused;
    if (paused) { if (eng.mode === "detect") eng.stop(); detectBtn(); status("Detección en pausa"); }
    else arm();
  };
  $("#gExport").onclick = () => {
    const a = document.createElement("a");
    a.href = URL.createObjectURL(new Blob([JSON.stringify(eng.toJSON())], { type: "application/json" }));
    a.download = "gestos_stridesensor.json"; a.click(); URL.revokeObjectURL(a.href);
  };
  $("#gImport").onchange = async e => {
    const f = e.target.files[0]; if (!f) return;
    try { eng.load(JSON.parse(await f.text())); save(); syncInputs(); renderList(); status(`Importado ${f.name}`); }
    catch (err) { status("Archivo no válido: " + err.message, "bad"); }
    e.target.value = "";
  };

  function status(text, cls = "") { const el = $("#gStatus"); el.textContent = text; el.className = "gstate " + cls; }

  // ---------------------------------------------------------------- eventos del motor
  function onEvent(e) {
    if (e.win) { lastWin = e.win; drawWin(); }
    if (e.type === "sample") {
      flash("ok");
      status(e.left > 0 ? `Grabando «${e.name}»: muestra ${eng.data[e.name].length} ok, faltan ${e.left}` : `«${e.name}» grabado`, "rec");
      renderList();
    } else if (e.type === "recDone") {
      status(`«${e.name}» listo con ${eng.data[e.name].length} muestras. Graba otro gesto o pulsa «Entrenar».`); save(); renderList(); arm(false);
    } else if (e.type === "pred") {
      flash(e.ok ? "ok" : "bad");
      $("#gPred").innerHTML = Object.entries(e.all).sort((a, b) => b[1] - a[1]).map(([n, p]) => `
        <div class="bar ${n === e.name && e.ok ? "on" : ""}"><span>${esc(n)}</span><i style="width:${(p * 100).toFixed(0)}%"></i><em>${(p * 100).toFixed(0)} %</em></div>`).join("");
      if (!e.ok) status(`No reconocido (mejor: «${e.name}» ${(e.p * 100).toFixed(0)} %)`, eng.activacion && !e.listening ? "" : "listen");
      else if (e.name === eng.activacion || !e.listening) status(eng.activacion && !e.listening ? `«${e.name}»: falta el gesto de activación` : "", "");
    } else if (e.type === "listen") {
      status(`¡Activado! Escuchando ${eng.escuchaS} s: haz el gesto…`, "listen");
      clearTimeout(onEvent.t);
      onEvent.t = setTimeout(() => eng.mode === "detect" && status(sleepMsg()), eng.escuchaS * 1000);
    } else if (e.type === "action") {
      clearTimeout(onEvent.t);
      status(`Gesto «${e.name}» → ${e.url ? "abriendo acción" : "sin acción asignada"}` + (eng.activacion ? ` · haz «${eng.activacion}» para otro` : ""), "done");
      note(`gesto «${e.name}» reconocido`);
      if (e.url) runAction(e.url);
    }
  }

  // acción: abrir el video. Los navegadores bloquean ventanas nuevas que no salen de un clic,
  // así que por defecto se reproduce aquí mismo; con «Pestaña nueva» se intenta abrir otra pestaña.
  function runAction(url) {
    if ($("#gTab").checked) { if (window.open(url, "_blank")) return; note("el navegador bloqueó la ventana: permite ventanas emergentes para esta página"); }
    const id = url.match(/(?:v=|youtu\.be\/|shorts\/|embed\/)([\w-]{11})/)?.[1];
    $("#gPlayer").innerHTML = id
      ? `<iframe src="https://www.youtube.com/embed/${id}?autoplay=1" title="Video" allow="autoplay; encrypted-media; picture-in-picture" allowfullscreen></iframe>`
      : `<a class="btn" href="${esc(url)}" target="_blank" rel="noopener">Abrir ${esc(url)}</a>`;
    $("#gPlayer").hidden = false;
  }

  // ---------------------------------------------------------------- dibujo: última ventana y nivel en vivo
  function drawWin() {
    const cv = $("#gWin"), dpr = devicePixelRatio || 1, w = cv.clientWidth, h = cv.clientHeight;
    if (!w) return;
    cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr);
    const g = cv.getContext("2d"); g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, w, h);
    if (!lastWin) return;
    const m = Math.max(1, ...lastWin.flat().map(Math.abs)) * 1.1, Y = v => h - 6 - (v + 0.3) / (m + 0.3) * (h - 12);
    g.strokeStyle = "rgba(255,255,255,.12)"; g.beginPath(); g.moveTo(0, Y(0)); g.lineTo(w, Y(0)); g.stroke();
    lastWin.forEach((s, i) => {
      g.strokeStyle = colors()[i]; g.lineWidth = 1.6; g.beginPath();
      s.forEach((v, k) => { const x = k / (PTS - 1) * w; k ? g.lineTo(x, Y(v)) : g.moveTo(x, Y(v)); }); g.stroke();
    });
    g.fillStyle = "#8896a3"; g.font = "11px system-ui"; g.fillText(`ΔBz última ventana (1.8 s) · máx ${m.toFixed(1)} mT`, 6, 13);
  }
  // ---------------------------------------------------------------- en vivo: fase y nivel por sensor
  function flash(cls) { const el = $("#gLive"); el.classList.remove("ok", "bad"); void el.offsetWidth; el.classList.add(cls); }
  function live() {
    const ph = eng.phase, lv = eng.level ?? [], u = eng.umbral, on = eng.mode !== "off";
    const txt = !on ? (eng.model ? "En pausa" : "Inactivo: graba 2 gestos y entrena")
      : ph.name === "capture" ? (eng.mode === "rec" ? "● GRABANDO gesto…" : "● LEYENDO gesto…")
      : ph.name === "settle" ? "Suelta todo: esperando el reposo…"
      : eng.mode === "rec" ? `Listo: haz el gesto (${eng.recLeft} restantes)`
      : eng.activacion && !(eng.hist.at(-1)?.t < eng.listenUntil) ? `😴 Dormido: esperando «${eng.activacion}»`
      : "👂 Escuchando: haz el gesto";
    $("#gPhase").textContent = txt;
    $("#gLive").dataset.phase = on ? ph.name : "off";
    $("#gProg").style.width = (ph.name === "capture" ? ph.prog * 100 : 0) + "%";
    const n = names(), c = colors(), max = Math.max(2, u * 2);
    $("#gMeters").innerHTML = n.map((nm, i) => {
      const d = lv[i] ?? 0, hit = Math.abs(d) > u;
      return `<div class="meter ${hit ? "hit" : ""}"><span style="color:${c[i]}">${esc(nm)}</span>
        <div><i style="width:${Math.min(100, Math.abs(d) / max * 100)}%;background:${c[i]}"></i><b style="left:${u / max * 100}%"></b></div>
        <em>${d >= 0 ? "+" : ""}${d.toFixed(2)}</em></div>`;
    }).join("");
  }
  setInterval(live, 60);

  setInterval(() => {
    const s = sim(), lv = eng.level;
    $("#gsBox").classList.toggle("off", !s);
    for (let i = 0; i < 5; i++) {
      const o = $("#gsv" + i); if (!o) continue;
      o.textContent = s ? `${s.cur[i].toFixed(2)} mT${lv ? ` · Δ ${lv[i] >= 0 ? "+" : ""}${lv[i].toFixed(2)}` : ""}` : "";
      const r = $("#gs" + i); if (s && document.activeElement !== r && s.mode === "manual") r.value = s.manual[i];
    }
    if (s) setMode(s.mode === "paso" && eng.mode !== "off" && !userPaso ? "manual" : s.mode);
  }, 100);

  function syncInputs() {
    $("#gThr").value = eng.umbral; $("#gThrV").textContent = eng.umbral.toFixed(2) + " mT";
    $("#gConf").value = eng.confianza; $("#gConfV").textContent = Math.round(eng.confianza * 100) + " %";
  }
  syncInputs(); renderList(); buildSliders(); status("Graba al menos 2 gestos y entrena"); arm();

  return {
    feed: (t, z) => eng.feed(t, z),
    reset: () => { eng.reset(); buildSliders(); },
    relabel: buildSliders,
  };
}
