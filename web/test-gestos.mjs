// Prueba del flujo completo con el simulador y un reloj falso: grabar 20 muestras por gesto,
// entrenar, y luego reconocer gestos nuevos (con gesto de activación).   node web/test-gestos.mjs
let clock = 0;
globalThis.performance = { now: () => clock };
const { Simulator, SIM_GESTURES } = await import("./simulator.js");
const { parseLine, toMilliTesla } = await import("./protocol.js");
const { GestureEngine } = await import("./gestures.js");

const events = [];
const eng = new GestureEngine({ onEvent: e => events.push(e) });
let cfg = { gain: 0, res: 2 };
const sim = new Simulator(line => {
  const m = parseLine(line);
  if (m.type === "config") cfg = m;
  if (m.type === "data") eng.feed(m.tUs / 1e6, m.sensors.map(s => s.sm < 0 || s.sm & 16 ? null : toMilliTesla(s.raw, cfg).z));
});
sim.mode = "manual"; sim.emitInfo();
const run = s => { for (let k = 0; k < s * 100; k++) { clock += 10; sim.tick(); } };
run(1);

const names = Object.keys(SIM_GESTURES);
for (const n of names) {
  eng.record(n, 20); run(0.5);
  for (let i = 0; i < 20; i++) { sim.playGesture(n); run(2.2 + Math.random() * 0.5); }
  console.log(`grabado ${n}: ${eng.data[n]?.length ?? 0} muestras`);
}
const r = eng.train();
console.log(`entrenado: acc ${(100 * r.acc).toFixed(1)} % en ${r.n} ejemplos, loss ${r.loss.toFixed(3)}`);

eng.activacion = "pisoton"; eng.actions["tap punta x2"] = "https://www.youtube.com/watch?v=dQw4w9WgXcQ";
eng.detect();
let ok = 0, tot = 0;
for (let rep = 0; rep < 15; rep++) for (const n of names) {
  events.length = 0; sim.playGesture(n); run(2.5);
  const p = events.find(e => e.type === "pred"); tot++;
  if (p && p.name === n && p.ok) ok++; else console.log("  fallo:", n, "->", p ? `${p.name} ${(p.p * 100).toFixed(0)}%` : "nada");
}
console.log(`reconocidos ${ok}/${tot}`);

// flujo: sin activación no hay acción; con pisotón + tap punta sí
run(5); events.length = 0; sim.playGesture("tap punta x2"); run(2.5);
console.log("sin activar, acción?", events.some(e => e.type === "action"));
events.length = 0; sim.playGesture("pisoton"); run(2); sim.playGesture("tap punta x2"); run(2.5);
console.log("activado + tap punta ->", events.filter(e => e.type !== "pred").map(e => e.type + (e.url ? " " + e.url : "")).join(", "));
// manual: mantener tecla del talón
events.length = 0; eng.mode = "off"; sim.held[3] = true; run(0.5);
console.log("tecla talón pulsada:", sim.cur[3].toFixed(2), "mT"); sim.held[3] = false; run(1);
console.log("tecla suelta:", sim.cur[3].toFixed(2), "mT");
