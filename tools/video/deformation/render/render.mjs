import http from "node:http"; import fs from "node:fs"; import path from "node:path"; import { spawn } from "node:child_process";
const args = process.argv.slice(2); const arg = (k, d) => { const i = args.indexOf(k); return i >= 0 ? args[i + 1] : d; };
const DIR = path.dirname(new URL(import.meta.url).pathname);
const SCENE = arg("--scene"), MODE = arg("--mode", "clean"), VIDEO = arg("--video", null), STILLS = arg("--stills", null), OUTDIR = arg("--outdir", DIR);
const files = { "/viewer.html": [path.join(DIR, "viewer.html"), "text/html"], "/three.min.js": [path.join(DIR, "../../../studio/vendor/three.r128.min.js"), "application/javascript"], "/demo.json": [SCENE, "application/json"] };
const srv = http.createServer((q, r) => { const f = files[q.url.split("?")[0]]; if (!f) { r.writeHead(404); return r.end(); } r.writeHead(200, { "Content-Type": f[1] }); fs.createReadStream(f[0]).pipe(r); });
await new Promise(r => srv.listen(0, "127.0.0.1", r)); const port = srv.address().port;
const dbg = 20000 + Math.floor(Math.random() * 9000);
const chrome = spawn(process.env.CHROME_PATH || "/usr/bin/google-chrome", ["--headless=new", "--no-sandbox", "--disable-dev-shm-usage", "--use-gl=angle", "--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--enable-webgl", "--ignore-gpu-blocklist", "--window-size=1920,1080", "--force-device-scale-factor=1", "--hide-scrollbars", "--remote-debugging-port=" + dbg, "about:blank"], { stdio: "ignore" });
let ws; for (let t = 0; t < 200 && !ws; t++) { try { const l = await (await fetch("http://127.0.0.1:" + dbg + "/json/list")).json(); const p = l.find(x => x.type === "page"); if (p) ws = new WebSocket(p.webSocketDebuggerUrl); } catch { } await new Promise(r => setTimeout(r, 100)); }
console.log("ws", !!ws); if (ws.readyState !== 1) await new Promise(r => ws.onopen = r); console.log("open"); let id = 1; const pend = new Map();
ws.onmessage = e => { const m = JSON.parse(e.data); if (m.id && pend.has(m.id)) { const p = pend.get(m.id); pend.delete(m.id); m.error ? p.rej(new Error(m.error.message)) : p.res(m.result); } };
const send = (method, params = {}) => new Promise((res, rej) => { const i = id++; pend.set(i, { res, rej }); ws.send(JSON.stringify({ id: i, method, params })); });
const ev = async e => { const r = await send("Runtime.evaluate", { expression: e, awaitPromise: true, returnByValue: true }); if (r.exceptionDetails) throw new Error(JSON.stringify(r.exceptionDetails)); return r.result.value; };
await send("Emulation.setDeviceMetricsOverride", { width: 1920, height: 1080, deviceScaleFactor: 1, mobile: false });
await send("Page.navigate", { url: "http://127.0.0.1:" + port + "/viewer.html?mode=" + MODE });
for (let t = 0; t < 300; t++) { try { if (await ev("window.ready===true")) break; } catch { } await new Promise(r => setTimeout(r, 100)); }
console.log("ready?", await ev("document.scripts.length+' '+document.documentElement.outerHTML.length+' '+document.documentElement.outerHTML.slice(-200)+' || '+Array.from(document.scripts).map(s=>s.src+':'+s.text.length).join(',')"), await ev("String(window.ready)"), await ev("String(window.__err||'')")); const total = await ev("window.TOTAL"); const keys = await ev("window.KEYS");
const shot = async f => { await ev("setFrame(" + f + ")"); const r = await send("Page.captureScreenshot", { format: "png" }); return Buffer.from(r.data, "base64"); };
if (STILLS) { for (const k of STILLS.split(",")) { const f = isNaN(+k) ? keys[k] : +k; fs.writeFileSync(path.join(OUTDIR, MODE + "_" + k + ".png"), await shot(f)); } console.log(JSON.stringify({ total, keys })); }
if (VIDEO) {
  const ff = spawn("ffmpeg", ["-y", "-loglevel", "error", "-f", "image2pipe", "-framerate", "30", "-i", "-", "-c:v", "libx264", "-preset", "medium", "-crf", "18", "-pix_fmt", "yuv420p", "-r", "30", "-movflags", "+faststart", VIDEO], { stdio: ["pipe", "inherit", "inherit"] });
  for (let f = 0; f < total; f++) { const b = await shot(f); if (!ff.stdin.write(b)) await new Promise(r => ff.stdin.once("drain", r)); if (f % 150 === 0) console.log("frame", f, "/", total); }
  ff.stdin.end(); await new Promise(r => ff.on("close", r));
}
ws.close(); chrome.kill(); srv.close();
