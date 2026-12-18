// protocol.js — entiende las líneas de la ESP32 (mismo protocolo que el serial)
export const SENS_XY = [0.751, 0.601, 0.451, 0.376, 0.300, 0.250, 0.200, 0.150];
export const SENS_Z  = [1.210, 0.968, 0.726, 0.605, 0.484, 0.403, 0.323, 0.242];
export const LIMIT   = [32767, 32767, 22000, 11000];

// palabra cruda de 16 bits -> valor con signo (según RES)
export function signed(raw, res) {
  if (res === 2) return raw - 32768;
  if (res === 3) return raw - 16384;
  return raw >= 32768 ? raw - 65536 : raw;
}

export function parseLine(line) {
  line = line.trim();
  if (!line) return null;
  if (line.startsWith("#")) return { type: "msg", text: line.slice(1) };

  const f = line.split(",");
  if (f[0] === "S") {
    return {
      type: "sensors",
      sensors: f.slice(2).map(s => { const [bus, addr] = s.split(":"); return { bus: +bus, addr }; }),
    };
  }
  if (f[0] === "C") {
    return { type: "config", gain: +f[1], res: +f[2], osr: +f[3], filt: +f[4], tconvUs: +f[5] };
  }
  if (f[0] === "D") {
    const n = (f.length - 2) / 6;
    if (!Number.isInteger(n)) return { type: "bad", line };
    const sensors = [];
    for (let i = 0; i < n; i++) {
      const [sm, rm, t, x, y, z] = f.slice(2 + 6 * i, 8 + 6 * i).map(Number);
      sensors.push({ sm, rm, raw: { t, x, y, z } });
    }
    return { type: "data", tUs: +f[1], sensors };
  }
  if (f[0] === "W" && f.length >= 8) {  // estadísticas del enlace WiFi (solo firmwares *WiFi, solo por WebSocket)
    const [ms, made, sent, drop, bytes, rssi] = f.slice(1, 7).map(Number);
    return { type: "wifi", ms, made, sent, drop, bytes, rssi, chip: f.slice(7).join(",") };
  }
  return { type: "msg", text: line };   // ruido o texto desconocido
}

// crudo -> mT, usando la config actual
export function toMilliTesla(raw, cfg) {
  const kxy = (SENS_XY[cfg.gain] * 2 ** cfg.res) / 1000;
  const kz  = (SENS_Z[cfg.gain]  * 2 ** cfg.res) / 1000;
  return {
    x: signed(raw.x, cfg.res) * kxy,
    y: signed(raw.y, cfg.res) * kxy,
    z: signed(raw.z, cfg.res) * kz,
  };
}