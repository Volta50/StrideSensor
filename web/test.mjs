import { parseLine, toMilliTesla } from "./protocol.js";
const cfg = { gain: 0, res: 2 };
const msg = parseLine("D,1000000,0,0,33000,32770,32760,32800");
console.log(msg);
console.log(toMilliTesla(msg.sensors[0].raw, cfg));