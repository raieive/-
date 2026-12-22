// Node.js 24、Playwright 和 Chrome。以虛擬 GATT 讀取狀態，不接觸實機或團隊配對檔。
const assert = require("node:assert/strict");
const {pathToFileURL} = require("node:url");
const path = require("node:path");
const {chromium} = require("playwright");

async function run() {
  const browser = await chromium.launch({
    executablePath: process.env.CHROME_PATH || "C:/Program Files/Google/Chrome/Application/chrome.exe",
  });
  try {
    const page = await browser.newPage();
    page.setDefaultTimeout(6000);
    await page.addInitScript(() => {
      window.ops = [];
      const state = window.statusFrame = new DataView(new ArrayBuffer(21));
      state.setUint8(0, 4);
      state.setUint8(5, 1);
      state.setUint8(19, 15);
      [120, 300, 0, 65535].forEach((mm, i) => state.setUint16(11 + 2*i, mm, true));
      const service = {
        getCharacteristic(id) {
          if (id.endsWith("05")) return {readValue: async () => new DataView(new ArrayBuffer(16))};
          if (id.endsWith("07")) return {readValue: async () => state};
          if (!id.endsWith("06")) throw Error("Unexpected characteristic");
          return {writeValueWithResponse: async frame => {
            window.ops.push(frame[0]);
            state.setUint8(4, state.getUint8(4)+1);
            if (frame[0] === 1) state.setUint8(1, 5);
          }};
        },
      };
      const gatt = {
        connected: true, connect: async () => gatt,
        getPrimaryService: async () => service, disconnect: () => {gatt.connected = false;},
      };
      Object.defineProperty(navigator,"bluetooth",{value:{
        requestDevice: async () => ({gatt, addEventListener() {}}),
      }});
    });
    await page.goto(pathToFileURL(path.join(__dirname, "../tof-test.html")).href);
    const select = size => page.setInputFiles("#key", {
      name:"mock.bin", mimeType:"application/octet-stream", buffer:Buffer.alloc(size),
    });
    await select(31);
    await page.click("#connect");
    assert.match(await page.innerText("#log"), /32/);
    await select(32);
    await page.click("#connect");
    await page.waitForFunction(() => document.querySelector("#m0").textContent === "未啟用");
    await page.click("#prepare");
    await page.waitForFunction(() => document.querySelector("#m0").textContent === "120 mm");
    assert.deepEqual(await page.locator(".mm").allTextContents(),
      ["120 mm","300 mm","尚無讀值","超出量程"]);
    for (const flags of [8, 2, 64, 4]) {
      await page.evaluate(f => window.statusFrame.setUint8(1,f),flags);
      await page.waitForFunction(disabled => document.querySelector("#prepare").disabled === disabled,
        flags !== 4);
    }
    await page.click("#stop");
    await page.waitForFunction(() => window.ops.length === 3);
    assert.deepEqual(await page.evaluate(() => window.ops),[5,1,6]);
    console.log("PASS: file validation, BLE mock, ToF readings, interlocks and stop");
  } finally {
    await browser.close();
  }
}
run().catch(error => { console.error(error); process.exitCode=1; });
