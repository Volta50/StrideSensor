// rate.js — frecuencia de muestreo REAL, con el t_us que pone la ESP en cada línea D
// (no con la llegada al navegador: por WiFi llegan en lotes). Igual que RateMeter de python/viewer.py.
// Hueco = intervalo de más de 1.5 veces la mediana: líneas perdidas o el firmware ocupado en otra cosa.
export class RateMeter {
  constructor(spanS = 2) { this.span = spanS * 1e6; this.reset(); }
  reset() { this.t = []; }
  add(tUs) {                                      // tUs ya sin vueltas de micros()
    if (this.t.length && tUs <= this.t.at(-1)) this.t = [];       // la ESP se reinició
    this.t.push(tUs);
    let k = 0;
    while (this.t.at(-1) - this.t[k] > this.span) k++;
    if (k) this.t.splice(0, k);
  }
  stats() {                                       // { fs [Hz], med, sd, max [ms], gaps [%] } o null
    const t = this.t;
    if (t.length < 3) return null;
    const dt = t.slice(1).map((v, i) => v - t[i]);
    const med = [...dt].sort((a, b) => a - b)[dt.length >> 1] || 1;
    const mean = dt.reduce((a, b) => a + b, 0) / dt.length;
    const sd = Math.sqrt(dt.reduce((a, d) => a + (d - mean) ** 2, 0) / dt.length);
    const missing = dt.reduce((a, d) => a + (d > 1.5 * med ? Math.round(d / med) - 1 : 0), 0);
    return { fs: 1e6 * dt.length / (t.at(-1) - t[0]), med: med / 1e3, sd: sd / 1e3,
             max: Math.max(...dt) / 1e3, gaps: 100 * missing / (dt.length + missing) };
  }
  text(short = false) {
    const s = this.stats();
    if (!s) return "Fs —";
    if (short) return `Fs ${s.fs.toFixed(0)} Hz`;
    return `Fs real ${s.fs.toFixed(1)} Hz · Δt ${s.med.toFixed(2)} ± ${s.sd.toFixed(2)} ms (máx ${s.max.toFixed(1)}) · huecos ${s.gaps.toFixed(1)} %`;
  }
}
