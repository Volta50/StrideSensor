import { Simulator } from "./simulator.js";
import { parseLine, toMilliTesla } from "./protocol.js";

let cfg = { gain: 0, res: 2 }, n = 0;
const sim = new Simulator(line => {
  const m = parseLine(line);
  if (m.type === "config") cfg = m;
  if (m.type === "data" && n++ % 10 === 0) {
    const bz = m.sensors.map(s => toMilliTesla(s.raw, cfg).z.toFixed(1));
    console.log("Bz [mT] S1..S4:", bz.join("  "));
  } else if (m.type !== "data") console.log(line);
});
sim.start();
setTimeout(() => { sim.send("set 1 2 1 3"); }, 1500);
setTimeout(() => { sim.stop(); process.exit(); }, 3000);