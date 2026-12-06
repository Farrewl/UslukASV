// Uji fungsi murni dashboard tanpa browser: node tests/test_ws_url.mjs
// Addendum 2: koneksi lokal langsung (tanpa Gist/tunnel/modal/stepper).
import { readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import { dirname, join } from "node:path";

const here = dirname(fileURLToPath(import.meta.url));
const html = readFileSync(join(here, "..", "web", "index.html"), "utf8");

const startMark = html.indexOf("PURE JS START");
const endMark = html.indexOf("PURE JS END");
if (startMark < 0 || endMark < 0) throw new Error("marker PURE JS tidak ditemukan");

const src = html.slice(html.indexOf("*/", startMark) + 2, html.lastIndexOf("/*", endMark));
const build = new Function(
  "URL",
  "location",
  src + "\nreturn { normalizeWsUrl, isLocalHost, isBlockedMixedContent };"
);
const http = { protocol: "http:" };
const https = { protocol: "https:" };
const api = build(URL, http);

let failed = 0;
function eq(name, got, want) {
  const ok = JSON.stringify(got) === JSON.stringify(want);
  if (!ok) { failed++; console.error(`FAIL ${name}: got ${JSON.stringify(got)} want ${JSON.stringify(want)}`); }
}
function absent(name, needle) {
  if (html.includes(needle)) { failed++; console.error(`FAIL ${name}: masih ada "${needle}"`); }
}
function present(name, needle) {
  if (!html.includes(needle)) { failed++; console.error(`FAIL ${name}: tidak ada "${needle}"`); }
}

/* ---- normalizeWsUrl ---- */
eq("ws lokal", api.normalizeWsUrl("ws://192.168.1.5:8765/"), "ws://192.168.1.5:8765/");
eq("ws tanpa path", api.normalizeWsUrl("ws://localhost:8765"), "ws://localhost:8765/");
eq("ws fallback port", api.normalizeWsUrl("ws://10.0.0.7:8766/"), "ws://10.0.0.7:8766/");
eq("wss", api.normalizeWsUrl("wss://asv.example/ws"), "wss://asv.example/ws");
eq("http ditolak", api.normalizeWsUrl("http://localhost:8080"), null);
eq("kosong ditolak", api.normalizeWsUrl(""), null);
eq("bukan string ditolak", api.normalizeWsUrl(null), null);

/* ---- isLocalHost ---- */
eq("lan 192", api.isLocalHost("192.168.1.5"), true);
eq("lan 10", api.isLocalHost("10.0.0.1"), true);
eq("lan 172.16", api.isLocalHost("172.16.0.1"), true);
eq("lan 172.31", api.isLocalHost("172.31.255.1"), true);
eq("bukan lan 172.32", api.isLocalHost("172.32.0.1"), false);
eq("localhost", api.isLocalHost("localhost"), true);
eq("publik", api.isLocalHost("asv.example.com"), false);
eq("kosong", api.isLocalHost(""), false);

/* ---- isBlockedMixedContent ---- */
eq("ws di http aman", api.isBlockedMixedContent("ws://192.168.1.5:8765/"), false);
eq("ws di https diblokir", build(URL, https).isBlockedMixedContent("ws://192.168.1.5:8765/"), true);
eq("wss di https aman", build(URL, https).isBlockedMixedContent("wss://asv.example/ws"), false);
eq("url rusak dianggap blokir", api.isBlockedMixedContent("bukan-url"), true);

/* ---- penghapusan Gist / tunnel / stepper / standby ---- */
absent("Gist ID", "GIST_ID");
absent("Gist file", "GIST_FILE");
absent("Gist raw", "GIST_RAW_URL");
absent("GitHub API", "api.github.com");
absent("Cloudflare tunnel", "trycloudflare");
absent("localStorage URL", "localStorage");
absent("Stepper", "stepper");
absent("stepForState", "stepForState");
absent("Badge LIVE", "LIVE</span>");
absent("Mode terang", "--bg:#F5F5F7");
absent("query ?ws=", "?ws=");

/* ---- elemen wajib tetap ada ---- */
present("marker start", "PURE JS START");
present("marker end", "PURE JS END");
present("logo mini", "./profile.webp");
present("tema gelap", "#0B0E14");
present("kartu gelap", "#121722");
present("viewport CAM 2", "CAM 2 · SIDE");
present("NO FEED", "NO FEED");
present("badge koneksi", "DISCONNECTED");
present("badge FAULT", "FAULT");
present("kompas svg", "compass-needle");
present("artificial horizon", "horizon-plane");
present("radar canvas", "canvas id=\"track\"");
present("validFrame base64", "okB64");
present("port 8765", "8765");
present("port 8766", "8766");
present("watchdog 10 s", "10000");
present("reconnect 2 s", "2000");

if (failed) { console.error(`${failed} assertion gagal`); process.exit(1); }
console.log("ok: semua assertion dashboard lulus");
