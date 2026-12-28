// Simulated Pico W for the ROS 2 bridge, without hardware or Bluetooth.
// It wraps the web console's demo Pico (web-hmi app/pico/demo-link.ts), which mirrors the
// firmware's zigzag state machine and emits the same status/calibration bytes, and adds the
// GATT behaviour the gateway relies on: a 16-byte challenge, HMAC-checked control writes,
// one central at a time, and "link lost" handling when the client goes away.
//
// Transport: TCP, one JSON object per line.
//   {"id":1,"op":"read","char":"challenge"|"status"|"calibration"} -> {"id":1,"hex":"..."}
//   {"id":2,"op":"write","char":"control","hex":"<18 bytes>"}        -> {"id":2,"ok":true}
//   {"id":3,"op":"sim","action":"place","where":"middle"|"edge"|"corner"} / "speed" (value) /
//     "drop" (simulate a BLE disconnect) / "stats"                     -> {"id":3,"ok":true,...}
//
// Usage: node fake-pico.mjs --key <32-byte file> [--port 8771] [--speed 10] [--latency 80]
// --latency: delay in ms before each GATT reply, to mimic real Windows BLE round trips.
import { registerHooks } from "node:module";
import { createHmac, randomBytes, timingSafeEqual } from "node:crypto";
import { readFileSync } from "node:fs";
import { createServer } from "node:net";
import { dirname, resolve } from "node:path";
import { fileURLToPath, pathToFileURL } from "node:url";

// demo-link.ts uses extensionless relative imports; let Node's type stripping find the .ts files.
registerHooks({
  resolve(specifier, context, next) {
    try { return next(specifier, context); } catch (error) {
      if (specifier.startsWith(".") && !/\.[a-z]+$/i.test(specifier)) return next(`${specifier}.ts`, context);
      throw error;
    }
  },
});

const args = Object.fromEntries(process.argv.slice(2).reduce((pairs, value, i, all) =>
  (value.startsWith("--") ? [...pairs, [value.slice(2), all[i + 1]]] : pairs), []));
const here = dirname(fileURLToPath(import.meta.url));
const webDir = resolve(process.env.WEB_HMI_DIR ?? resolve(here, "../../web-hmi (2)/web-hmi"));
const { createDemoPico } = await import(pathToFileURL(resolve(webDir, "app/pico/demo-link.ts")).href);
const { defaultGeometry } = await import(pathToFileURL(resolve(webDir, "app/pico/timed-logic.ts")).href);

const key = readFileSync(args.key);
if (key.length !== 32) throw new Error("pairing key must be 32 bytes");
const port = Number(args.port ?? 8771);
const geometry = defaultGeometry;
const pico = createDemoPico({ geometry, startHeading: 0 });
pico.setSpeed(Number(args.speed ?? 1));
const latencyMs = Math.max(0, Number(args.latency ?? 0));

// Match auto_ble.cpp: a read issues a single-use challenge on this connection.
// This deadline uses real elapsed time, independent of simulated driving speed.
let nonce = null;
let expiresAt = 0;
let link = null;                 // the demo's GATT-level session while a central is connected
let client = null;
const stats = { connects: 0, writes: 0, rejectedSignatures: 0, executed: {} };

function place(where) {
  const half = geometry.robotW / 2;
  const spots = {
    middle: [geometry.boardW / 2, geometry.boardH / 2],
    edge: [geometry.boardW - half - 50, geometry.boardH / 2],
    corner: [half + 50, half + 50],
  };
  const [x, y] = spots[where] ?? spots.middle;
  return pico.place(x, y, 0);
}

function handle(message) {
  if (message.op === "read") {
    if (message.char === "challenge") {
      nonce = randomBytes(16);
      expiresAt = performance.now() + 1500;
      return { hex: nonce.toString("hex") };
    }
    if (message.char === "status") return { hex: Buffer.from(link.readStatusBytes()).toString("hex") };
    if (message.char === "calibration") return { hex: Buffer.from(link.readCalibrationBytes()).toString("hex") };
    return { error: "unknown characteristic" };
  }
  if (message.op === "write" && message.char === "control") {
    stats.writes++;
    if (typeof message.hex !== "string" || !/^[0-9a-f]{36}$/i.test(message.hex) ||
        !nonce || performance.now() >= expiresAt) return { error: "write not permitted" };
    const frame = Buffer.from(message.hex, "hex");
    const used = nonce;
    nonce = null;                  // consumed before checking the signature
    const mac = createHmac("sha256", key).update(Buffer.concat([used, frame.subarray(0, 2)])).digest();
    if (!timingSafeEqual(mac.subarray(0, 16), frame.subarray(2))) {
      stats.rejectedSignatures++;
      return { error: "write not permitted" };
    }
    stats.executed[frame[0]] = (stats.executed[frame[0]] ?? 0) + 1;
    link.send(frame[0], frame[1]);
    return { ok: true };
  }
  if (message.op === "sim") {
    if (message.action === "place") return { ok: place(message.where) };
    if (message.action === "speed") { pico.setSpeed(Number(message.value)); return { ok: true }; }
    if (message.action === "stats") return { ok: true, stats, truth: pico.truth() };
    if (message.action === "drop") { setImmediate(() => client?.destroy()); return { ok: true }; }
  }
  return { error: "unknown request" };
}

// Extra connections are test-control only ("sim" requests); GATT access stays one central at a time.
function controlOnly(socket) {
  let buffer = "";
  socket.setEncoding("utf8");
  socket.on("error", () => {});
  socket.on("data", (chunk) => {
    buffer += chunk;
    let at;
    while ((at = buffer.indexOf("\n")) >= 0) {
      const line = buffer.slice(0, at);
      buffer = buffer.slice(at + 1);
      if (!line.trim()) continue;
      let reply;
      try {
        const message = JSON.parse(line);
        reply = message.op === "sim" ? { id: message.id, ...handle(message) } : { id: message.id, error: "busy: one central at a time" };
      } catch (error) { reply = { error: String(error.message ?? error) }; }
      socket.write(JSON.stringify(reply) + "\n");
    }
  });
}

const server = createServer(async (socket) => {
  if (client) { controlOnly(socket); return; }
  client = socket;
  stats.connects++;
  link = await pico.open(() => {});
  let buffer = "";
  socket.setEncoding("utf8");
  socket.on("data", (chunk) => {
    buffer += chunk;
    let at;
    while ((at = buffer.indexOf("\n")) >= 0) {
      const line = buffer.slice(0, at);
      buffer = buffer.slice(at + 1);
      if (!line.trim()) continue;
      let reply;
      try {
        const message = JSON.parse(line);
        try { reply = { id: message.id, ...handle(message) }; } catch (error) { reply = { id: message.id, error: String(error.message ?? error) }; }
      } catch { reply = { error: "bad json" }; }
      const line_out = JSON.stringify(reply) + "\n";
      if (latencyMs) setTimeout(() => { if (!socket.destroyed) socket.write(line_out); }, latencyMs);
      else socket.write(line_out);
    }
  });
  const gone = () => {
    if (client !== socket) return;
    client = null;
    nonce = null;
    pico.drop(false);              // the firmware stops with link_lost when the central disappears
    link = null;
  };
  socket.on("close", gone);
  socket.on("error", gone);
});
server.listen(port, "127.0.0.1", () => console.log(`fake-pico listening on 127.0.0.1:${server.address().port}`));
