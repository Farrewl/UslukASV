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
  "location",
  "URL",
  src + "\nreturn { normalizeWsUrl, isLocalHost, isBlockedMixedContent, stepForState };"
)({ protocol: "https:" }, URL);

let failed = 0;
function eq(name, got, want) {
  const ok = JSON.stringify(got) === JSON.stringify(want);
  if (!ok) { failed++; console.error(`FAIL ${name}: got ${JSON.stringify(got)} want ${JSON.stringify(want)}`); }
}

eq("host tanpa skema", api.normalizeWsUrl("abc.trycloudflare.com"), "wss://abc.trycloudflare.com/");
eq("https jadi wss", api.normalizeWsUrl(" https://abc.trycloudflare.com "), "wss://abc.trycloudflare.com/");
eq("http jadi ws", api.normalizeWsUrl("http://10.0.0.2:8765"), "ws://10.0.0.2:8765/");
eq("wss dipertahankan", api.normalizeWsUrl("wss://a.b/ws"), "wss://a.b/ws");
eq("https + path", api.normalizeWsUrl("https://x.trycloudflare.com/ws"), "wss://x.trycloudflare.com/ws");
eq("placeholder ditolak", api.normalizeWsUrl("ganti-dengan-link-tunnel-anda.trycloudflare.com"), null);
eq("skema asing", api.normalizeWsUrl("ftp://a.b"), null);
eq("kosong", api.normalizeWsUrl(""), null);
eq("spasi", api.normalizeWsUrl("   "), null);
eq("bukan string", api.normalizeWsUrl(null), null);
eq("angka", api.normalizeWsUrl(42), null);

eq("lan lokal", api.isLocalHost("192.168.1.5"), true);
eq("hostname publik", api.isLocalHost("abc.trycloudflare.com"), false);
eq("loopback", api.isLocalHost("127.0.0.1"), true);

eq("mixed content ws publik", api.isBlockedMixedContent("ws://abc.trycloudflare.com"), true);
eq("wss aman", api.isBlockedMixedContent("wss://abc.trycloudflare.com"), false);

eq("step VISION_NAV", api.stepForState("VISION_NAV"), "gate");
eq("step box", api.stepForState("APPROACH_BOX_GREEN"), "green");
eq("step retreat", api.stepForState("RETREAT"), "blue");
eq("step docking", api.stepForState("APPROACH_RED_BOX"), "dock");
eq("step selesai", api.stepForState("MISSION_COMPLETE"), "done");
eq("step kosong", api.stepForState(null), "start");

if (failed) { console.error(`${failed} assertion gagal`); process.exit(1); }
console.log("ok: semua assertion dashboard lulus");
