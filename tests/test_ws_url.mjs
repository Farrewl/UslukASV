// Uji fungsi murni dashboard tanpa browser: node tests/test_ws_url.mjs
import { readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import { dirname, join } from "node:path";

const here = dirname(fileURLToPath(import.meta.url));
const html = readFileSync(join(here, "..", "web", "index.html"), "utf8");

const startMark = html.indexOf("PURE JS START");
const endMark = html.indexOf("PURE JS END");
if (startMark < 0 || endMark < 0) throw new Error("marker PURE JS tidak ditemukan");

const src = html.slice(html.indexOf("*/", startMark) + 2, html.lastIndexOf("/*", endMark));
const api = new Function(
  "URL",
  src + "\nreturn { isLocalHost, validTunnelHost, tunnelWss, stepForState };"
)(URL);

let failed = 0;
function eq(name, got, want) {
  const ok = JSON.stringify(got) === JSON.stringify(want);
  if (!ok) { failed++; console.error(`FAIL ${name}: got ${JSON.stringify(got)} want ${JSON.stringify(want)}`); }
}

eq("lan 192", api.isLocalHost("192.168.1.5"), true);
eq("lan 10", api.isLocalHost("10.0.0.1"), true);
eq("lan 172.16", api.isLocalHost("172.16.0.1"), true);
eq("lan 172.31", api.isLocalHost("172.31.255.1"), true);
eq("bukan lan 172.32", api.isLocalHost("172.32.0.1"), false);
eq("publik", api.isLocalHost("abc.trycloudflare.com"), false);

eq("subdomain tunggal valid", api.validTunnelHost("abc-def-123.trycloudflare.com"), true);
eq("bare trycloudflare", api.validTunnelHost("trycloudflare.com"), false);
eq("double subdomain ditolak", api.validTunnelHost("a.b.trycloudflare.com"), false);
eq("suffix jahat 1", api.validTunnelHost("x.trycloudflare.com.evil.com"), false);
eq("suffix jahat 2", api.validTunnelHost("evil-trycloudflare.com"), false);

eq("wss valid", api.tunnelWss("wss://abc.trycloudflare.com"), "wss://abc.trycloudflare.com/");
eq("wss + path", api.tunnelWss("wss://abc.trycloudflare.com/ws"), "wss://abc.trycloudflare.com/ws");
eq("ws biasa ditolak", api.tunnelWss("ws://abc.trycloudflare.com"), null);
eq("https biasa ditolak", api.tunnelWss("https://abc.trycloudflare.com"), null);
eq("double sub WSS ditolak", api.tunnelWss("wss://x.trycloudflare.com.evil.com"), null);

eq("step VISION_NAV", api.stepForState("VISION_NAV"), "gate");
eq("step box", api.stepForState("APPROACH_BOX_GREEN"), "green");
eq("step retreat", api.stepForState("RETREAT"), "blue");
eq("step docking", api.stepForState("APPROACH_RED_BOX"), "dock");
eq("step selesai", api.stepForState("MISSION_COMPLETE"), "done");
eq("step kosong", api.stepForState(null), "start");

if (failed) { console.error(`${failed} assertion gagal`); process.exit(1); }
console.log("ok: semua assertion dashboard lulus");
