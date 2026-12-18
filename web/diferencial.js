// diferencial.js — puntos con dos imanes diferenciales (talón y mediopié). Port de python/diferencial.py.
// Hundir UN imán cambia sobre todo Bx (uno lo sube, el otro lo baja); hundir los dos cambia Bz.
// Modelo: B − B(tara) ≈ a·(B_max_medial − B_reposo) + b·(B_max_lateral − B_reposo), mínimos cuadrados
// con los tres ejes; a y b = fracción de la flexión máxima (0 reposo, 1 máxima). El campo va como ≈ 1/r³:
// a y b son fracciones del cambio de CAMPO, exactas en los extremos y aproximadas entre medias.

export const POSES = { reposo: "b_reposo_mT", medial: "b_max_medial_mT", lateral: "b_max_lateral_mT" };
const SIDES = [["medial", -1], ["lateral", 1]];   // x = 0 es el borde medial
const MIN_DELTA_MT = 0.2, MAX_COS = 0.95;
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const sub = (a, b) => a.map((v, k) => v - b[k]);
const norm = a => Math.sqrt(dot(a, a));
const f3 = (v, d = 3) => v.map(x => (x >= 0 ? "+" : "") + x.toFixed(d)).join(", ");

export const isDif = p => p.diferencial !== null && typeof p.diferencial === "object";
export const calibrated = d => Object.values(POSES).every(k => Array.isArray(d[k]));

// Puntos del mapa: uno por sensor normal, dos (medial, lateral) por sensor diferencial.
// x en coordenadas del config (sin espejar); row = índice del sensor en puntos; lado = null | "medial" | "lateral"
export function mapPoints(puntos) {
  return puntos.flatMap((p, row) => {
    if (!isDif(p)) return [{ ...p, row, lado: null }];
    const h = (p.diferencial.separacion_mm ?? 20) / 2;
    return SIDES.map(([lado, s]) => ({ ...p, x: p.x + s * h, nombre: `${p.nombre} ${lado[0].toUpperCase()}`, row, lado }));
  });
}

function directions(d) {
  const r = d.b_reposo_mT;
  return [sub(d.b_max_medial_mT, r), sub(d.b_max_lateral_mT, r)];
}

// db = B − B(tara) [mT, ejes del sensor] -> [a_medial, a_lateral]; [NaN, NaN] sin calibración válida
export function unmix(db, d) {
  if (!calibrated(d)) return [NaN, NaN];
  const [m, l] = directions(d);
  const g00 = dot(m, m), g01 = dot(m, l), g11 = dot(l, l), det = g00 * g11 - g01 * g01;
  if (!(g00 * g11) || det <= 1e-6 * g00 * g11) return [NaN, NaN];
  const r0 = dot(m, db), r1 = dot(l, db);
  return [(g11 * r0 - g01 * r1) / det, (g00 * r1 - g01 * r0) / det];
}

export function check(d) {
  if (!calibrated(d)) return [];
  const [m, l] = directions(d), out = [];
  for (const [name, v] of [["medial", m], ["lateral", l]])
    if (norm(v) < MIN_DELTA_MT) out.push(`el imán ${name} casi no cambia B (${norm(v).toFixed(2)} mT): ¿estaba hundido?`);
  if (norm(m) && norm(l)) {
    const cos = dot(m, l) / (norm(m) * norm(l));
    if (cos > MAX_COS) out.push(`medial y lateral cambian B casi igual (cos = ${cos.toFixed(2)}): no se pueden separar`);
  }
  const sg = d.signo_bx ?? 1, s = (sg > 0 ? "+" : "") + sg;
  if (m[0] * sg < 0 && l[0] * sg > 0)
    out.push(`ΔBx tiene el signo contrario a signo_bx = ${s} en los dos imanes: ¿medial y lateral intercambiados, o el signo está mal?`);
  else if (m[0] * sg < 0) out.push(`hundir el medial cambia Bx con signo contrario a signo_bx = ${s}`);
  else if (l[0] * sg > 0) out.push(`hundir el lateral cambia Bx con el mismo signo que el medial (signo_bx = ${s})`);
  return out;
}

// Guarda b = [Bx, By, Bz] (mT) como la pose "reposo" | "medial" | "lateral" de p; devuelve líneas para el registro
export function capture(p, pose, b) {
  const d = p.diferencial;
  d[POSES[pose]] = b.map(v => Math.round(v * 1000) / 1000);
  const out = [`${p.nombre}: ${pose} = (${f3(d[POSES[pose]])}) mT`];
  if (calibrated(d)) {
    const [m, l] = directions(d);
    out[0] += ` · ΔB medial (${f3(m, 2)}), lateral (${f3(l, 2)})`;
    check(d).forEach(w => out.push("  AVISO: " + w));
  }
  return out;
}

// Texto para pegar en pie_config.json: la clave "diferencial" de cada punto diferencial
export const snippet = puntos => puntos.filter(isDif).flatMap(p =>
  [`// ${p.nombre} (${p.id}): reemplazar su clave "diferencial" por`, `"diferencial": ${JSON.stringify(p.diferencial)}`]).join("\n");
