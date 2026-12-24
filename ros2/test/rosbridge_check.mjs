// Checks the web console's path into ROS 2: rosbridge v2 JSON over WebSocket (Node 24 global WebSocket).
//   node ros2/test/rosbridge_check.mjs [ws://127.0.0.1:9090]
// Needs the bridge launched with rosbridge:=true and a gateway connected (simulated or real).
const url = process.argv[2] ?? "ws://127.0.0.1:9090";
const ws = new WebSocket(url);
const results = [];
const check = (name, ok, detail = "") => { results.push(ok); console.log(`${ok ? "PASS" : "FAIL"}  ${name}  ${detail}`); };
let status = null, raw = null, opened = 0, nStatus = 0, nRaw = 0, firstRaw = 0;
const calls = new Map();
let n = 0;

function call(action, arg = 1) {
  const id = `c${++n}`;
  ws.send(JSON.stringify({ op: "call_service", id, service: "/cleaner/command", type: "cleaner_interfaces/srv/CleanerCommand", args: { action, arg } }));
  return new Promise((resolve) => calls.set(id, resolve));
}
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const until = async (pred, ms) => { const end = Date.now() + ms; while (Date.now() < end) { if (pred()) return true; await sleep(50); } return !!pred(); };

ws.onmessage = (event) => {
  const m = JSON.parse(event.data);
  if (m.op === "publish" && m.topic === "/cleaner/status") { nStatus++; if (!status) console.log(`first /cleaner/status after ${Date.now() - opened} ms`); status = m.msg; }
  // rosbridge sends uint8[] as base64
  if (m.op === "publish" && m.topic === "/cleaner/status_raw") { nRaw++; firstRaw ||= Date.now() - opened; } if (m.op === "publish" && m.topic === "/cleaner/status_raw") raw = typeof m.msg.data === "string" ? [...Buffer.from(m.msg.data, "base64")] : m.msg.data;
  if (m.op === "service_response") calls.get(m.id)?.(m.values ?? { accepted: false, message: "no values" });
};
ws.onerror = () => { check("connect to rosbridge", false, url); process.exit(1); };
ws.onopen = async () => {
  check("connect to rosbridge", true, url);
  opened = Date.now();
  ws.send(JSON.stringify({ op: "subscribe", topic: "/cleaner/status", type: "cleaner_interfaces/msg/CleanerStatus" }));
  ws.send(JSON.stringify({ op: "subscribe", topic: "/cleaner/status_raw", type: "std_msgs/msg/UInt8MultiArray" }));
  ws.send(JSON.stringify({ op: "advertise", topic: "/cleaner/heartbeat", type: "std_msgs/msg/Empty" }));
  const beat = setInterval(() => ws.send(JSON.stringify({ op: "publish", topic: "/cleaner/heartbeat", msg: {} })), 200);
  check("status over rosbridge", await until(() => status?.link_state === "connected", 30000), `link=${status?.link_state}`);
  check("raw status frame (21 bytes, v4) over rosbridge", await until(() => raw, 3000) && raw.length === 21 && raw[0] === 4,
    `len=${raw?.length}`);
  for (const action of ["prepare", "lock_origin"]) {
    const r = await call(action);
    check(`${action} via service`, r.accepted, r.message);
  }
  check("operator heartbeat seen by bridge", await until(() => status?.operator_present, 2000));
  const started = await call("start", 3);
  check("start via service", started.accepted, started.message);
  check("robot driving", await until(() => status?.active, 3000), `phase=${status?.phase}`);
  const stopped = await call("stop");
  check("stop via service", stopped.accepted && await until(() => !status?.active, 2000), stopped.message);
  console.log(`messages: status=${nStatus} raw=${nRaw} firstRaw=${firstRaw}ms over ${Date.now() - opened}ms`);
  clearInterval(beat);
  ws.close();
  const failed = results.filter((ok) => !ok).length;
  console.log(`\n${results.length - failed}/${results.length} passed`);
  process.exit(failed ? 1 : 0);
};
