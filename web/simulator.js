// simulator.js — se hace pasar por la ESP32: emite líneas con el mismo formato que el serial.
import { SENS_XY, SENS_Z } from "./protocol.js";

// Mismo orden que la ESP32 real (bus 0 y luego bus 1, por dirección):
// 0:0C hallux, 0:0D metatarso izq, 0:0E metatarso der, 1:0C talón, 1:0F mediopié
const N = 5;
// ejes X e Y de cada sensor en ejes del pie (eje_x / eje_y de python/pie_config.json), mismo orden
const AXES = [[[0, 1], [-1, 0]], [[0, 1], [-1, 0]], [[0, -1], [1, 0]], [[-1, 0], [0, -1]], [[1, 0], [0, 1]]];
const IDS = ["0:0C", "0:0D", "0:0E", "1:0C", "1:0F"];
// Talón y mediopié son diferenciales: dos imanes (dipolos según z) a H_MM sobre el sensor, a ±SEP_MM/2 en
// x del pie (medial a la izquierda). Valor = polaridad de sus imanes, elegida para que hundir el medial
// suba Bx en los dos (signo_bx = +1, como en pie_config.json).
const DIF = { 3: 1, 4: -1 };
const H_MM = 12, SEP_MM = 20, FMAX_MM = 3, K_DIP = 12500;
// campo [mT] en el sensor, en ejes del pie, con los imanes medial y lateral hundidos cm y cl [mm]
function dipoles(cm, cl, pol) {
  const b = [0, 0, 0];
  for (const [ox, c] of [[-SEP_MM / 2, cm], [SEP_MM / 2, cl]]) {
    const r = [-ox, 0, -(H_MM - c)], n = Math.hypot(...r), u = r.map(v => v / n), k = pol * K_DIP / n ** 3;
    for (let a = 0; a < 3; a++) b[a] += k * (3 * u[2] * u[a] - (a === 2));
  }
  return b;
}

function toRaw(lsb, res) {                    // inversa de signed() en protocol.js
  let v;
  if (res === 2) v = lsb + 32768;
  else if (res === 3) v = lsb + 16384;
  else v = lsb < 0 ? lsb + 65536 : lsb;
  return Math.max(0, Math.min(65535, Math.round(v)));
}
const bump = (ph, c, w) => Math.exp(-(((ph - c) / w) ** 2));
// Bz [mT] <-> compresión [mm] (imán a 10 mm sin carga, ley 1/r³)
export const bzFromComp = c => 6898 / (10 - c + 5.1) ** 3;
export const REST_BZ = bzFromComp(0);         // ≈ 2.0 mT
const compFromBz = b => 15.1 - Math.cbrt(6898 / Math.max(0.05, b));

// Gestos de ejemplo: compresión [mm] por sensor en función del tiempo [s].
// Orden: 0 hallux, 1 metatarso izq, 2 metatarso der, 3 talón, 4 mediopié
export const SIM_GESTURES = {
  "tap punta x2": { dur: 0.9, f: t => [3.5 * (bump(t, .2, .07) + bump(t, .55, .07)), .8 * (bump(t, .2, .08) + bump(t, .55, .08)), .8 * (bump(t, .2, .08) + bump(t, .55, .08)), 0, 0] },
  "tap talon x2": { dur: 0.9, f: t => [0, 0, 0, 3.8 * (bump(t, .2, .07) + bump(t, .55, .07)), .6 * (bump(t, .2, .08) + bump(t, .55, .08))] },
  "balanceo":     { dur: 1.3, f: t => [3.5 * bump(t, .95, .18), 2.5 * bump(t, .75, .18), 2.5 * bump(t, .75, .18), 3.5 * bump(t, .2, .18), 2 * bump(t, .5, .18)] },
  "lateral":      { dur: 1.2, f: t => [.8 * bump(t, .6, .3), 3.5 * bump(t, .35, .14), 3.5 * bump(t, .85, .14), .5 * bump(t, .6, .3), 1.2 * bump(t, .6, .3)] },
  "pisoton":      { dur: 0.6, f: t => { const b = bump(t, .25, .1); return [3 * b, 3.5 * b, 3.5 * b, 3.5 * b, 2.5 * b]; } },
};

export class Simulator {
  constructor(onLine, { hz = 100, stepS = 1.4 } = {}) {
    this.onLine = onLine; this.hz = hz; this.stepS = stepS;
    this.cfg = { gain: 0, res: 2, osr: 0, filt: 2 };
    this.rest = false;                        // true = pie sin carga (para la tara)
    this.hold = null;                         // { id, pose: "reposo"|"medial"|"lateral" }: calibración diferencial
    this.timer = null; this.t0 = 0;
    this.mode = "paso";                       // "paso" = pisada automática · "manual" = deslizadores/teclas
    this.manual = Array(N).fill(REST_BZ);     // Bz objetivo [mT] de cada sensor (deslizadores)
    this.held = Array(N).fill(false);         // tecla pulsada = ese sensor se "pisa" hasta pressBz
    this.pressBz = 4.5;
    this.cur = Array(N).fill(REST_BZ);        // Bz actual (sigue al objetivo con suavidad)
    this.noise = 0.03;                        // ruido [mT]
    this.play = null;                         // gesto de ejemplo en curso
  }
  // reproduce un gesto de ejemplo, con algo de variación (fuerza, velocidad) como una persona real
  playGesture(name, vary = true) {
    const g = SIM_GESTURES[name]; if (!g) return;
    const r = () => vary ? 1 + (Math.random() - 0.5) * 0.35 : 1;
    this.play = { g, t0: performance.now(), amp: Array.from({ length: N }, r), speed: r() };
  }
  start() { this.t0 = performance.now(); this.emitInfo(); this.timer = setInterval(() => this.tick(), 1000 / this.hz); }
  stop() { clearInterval(this.timer); }

  send(cmd) {                                 // mismos comandos que la ESP real
    cmd = cmd.trim().toLowerCase();
    const m = cmd.match(/^set (\d+) (\d+) (\d+) (\d+)$/);
    if (m) {
      const [g, r, o, f] = m.slice(1).map(Number);
      if (g > 7 || r > 3 || o > 3 || f > 7) return this.onLine("#ERR uso: set <gain 0-7> <res 0-3> <osr 0-3> <filt 0-7>");
      if ((o === 0 && f < 2) || (o === 1 && f === 0)) return this.onLine(`#ERR OSR=${o} con FILT=${f} no permitido con HALLCONF=0xC`);
      this.cfg = { gain: g, res: r, osr: o, filt: f };
      this.emitInfo();
    } else if (cmd === "cfg" || cmd === "scan") this.emitInfo();
    else if (cmd) this.onLine(`#ERR comando desconocido: '${cmd}'`);
  }
  emitInfo() {
    const c = this.cfg;
    this.onLine("S,5,0:0C,0:0D,0:0E,1:0C,1:0F");
    this.onLine(`C,${c.gain},${c.res},${c.osr},${c.filt},2770`);
  }

  // compresión [mm] por sensor a lo largo de una pisada (talón -> punta)
  compression(ph, now) {
    if (this.rest || this.hold) return Array(N).fill(0);
    if (this.mode === "manual") {
      const target = this.manual.map((m, i) => this.held[i] ? Math.max(m, this.pressBz) : m);
      this.cur = this.cur.map((c, i) => c + 0.25 * (target[i] - c));       // ~40 ms de subida
      let comp = this.cur.map(compFromBz);
      if (this.play) {
        const t = (now - this.play.t0) / 1000 * this.play.speed;
        if (t > this.play.g.dur + 0.3) this.play = null;
        else comp = this.play.g.f(t).map((c, i) => Math.max(comp[i], c * this.play.amp[i]));
      }
      return comp;
    }
    return [4.5 * bump(ph, .82, .08), 4.0 * bump(ph, .50, .13), 3.0 * bump(ph, .46, .13),
            3.5 * bump(ph, .12, .10), 2.0 * bump(ph, .30, .12)];
  }

  // hundimiento [mm] de los imanes [medial, lateral] de un sensor diferencial: el lateral apoya
  // primero y el pie rueda hacia medial (pronación)
  difCompression(i, ph) {
    if (this.hold) {
      if (this.hold.id !== IDS[i]) return [0, 0];
      return [this.hold.pose === "medial" ? FMAX_MM : 0, this.hold.pose === "lateral" ? FMAX_MM : 0];
    }
    if (this.rest) return [0, 0];
    return i === 3 ? [2.6 * bump(ph, .16, .08), 2.8 * bump(ph, .09, .07)]
                   : [1.4 * bump(ph, .36, .11), 1.8 * bump(ph, .27, .11)];
  }

  tick() {
    const now = performance.now();
    const ph = (((now - this.t0) / 1000) / this.stepS) % 1;
    const comp = this.compression(ph, now);
    const { gain, res } = this.cfg;
    const kz = (SENS_Z[gain] * 2 ** res) / 1000, kxy = (SENS_XY[gain] * 2 ** res) / 1000;
    // cortante en ejes del pie [mT]: hacia atrás al apoyar el talón, hacia delante al despegar
    const man = this.mode === "manual" ? 0 : 1;
    const fy = man * -1.8 * bump(ph, .15, .1) + 2.2 * bump(ph, .78, .12), fx = man * 0.6 * Math.sin(2 * Math.PI * ph);
    const errS2 = !man ? false : Math.random() < 0.01;       // un error en S2 de vez en cuando
    let line = `D,${Math.round(now * 1000)}`;
    for (let i = 0; i < N; i++) {
      if (i === 1 && errS2) { line += ",0,19,65535,65535,65535,65535"; continue; }
      const noise = () => Math.round((Math.random() - 0.5) * 8);
      if (i in DIF) {                                                  // sensor diferencial
        const bf = dipoles(...this.difCompression(i, ph), DIF[i]), [ex, ey] = AXES[i];
        const bx = bf[0] * ex[0] + bf[1] * ex[1], by = bf[0] * ey[0] + bf[1] * ey[1];
        line += `,0,0,${toRaw(8000, 2)},${toRaw(bx / kxy + noise(), res)},${toRaw(by / kxy + noise(), res)},${toRaw(bf[2] / kz + noise(), res)}`;
        continue;
      }
      const d = 10 - comp[i];                                          // distancia imán-sensor [mm]
      const bz = 6898 / (d + 5.1) ** 3 + (Math.random() - 0.5) * 2 * this.noise;  // mT, ley 1/r³
      const k = this.rest ? 0 : 0.6 * comp[i] / 4.5, [ex, ey] = AXES[i];      // pie -> ejes del sensor
      const bx = k * (fx * ex[0] + fy * ex[1]), by = k * (fx * ey[0] + fy * ey[1]);
      line += `,0,0,${toRaw(8000, 2)},${toRaw(bx / kxy + noise(), res)},${toRaw(by / kxy + noise(), res)},${toRaw(bz / kz, res)}`;
    }
    this.onLine(line);
  }
}