// Uji fungsi murni dashboard tanpa browser: node modules/tests/test_ws_url.mjs
// Mode: lokal/LAN langsung; host publik memakai STATIC_TUNNEL_WS_URL (ngrok).
import { readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import { dirname, join } from "node:path";

const here = dirname(fileURLToPath(import.meta.url));
const html = readFileSync(join(here, "..", "..", "web", "index.html"), "utf8");
const all = html;

const startMark = html.indexOf("PURE JS START");
const endMark = html.indexOf("PURE JS END");
if (startMark < 0 || endMark < 0) throw new Error("marker PURE JS tidak ditemukan");

const src = html.slice(html.indexOf("*/", startMark) + 2, html.lastIndexOf("/*", endMark));
const build = (loc) => new Function(
  "URL",
  "location",
  src + "\nreturn { STATIC_TUNNEL_WS_URL, normalizeWsUrl, isLocalHost," +
        " isBlockedMixedContent, normalizeTunnelUrl, resolveWsUrl };"
)(URL, loc);

const httpLocal = { protocol: "http:", hostname: "192.168.1.5" };
const httpsPublic = { protocol: "https:", hostname: "aterolas.vercel.app" };
const api = build(httpLocal);
const pub = build(httpsPublic);

let failed = 0;
function eq(name, got, want) {
  const ok = JSON.stringify(got) === JSON.stringify(want);
  if (!ok) { failed++; console.error(`FAIL ${name}: got ${JSON.stringify(got)} want ${JSON.stringify(want)}`); }
}
function absent(name, needle) {
  if (all.includes(needle)) { failed++; console.error(`FAIL ${name}: masih ada "${needle}"`); }
}
function present(name, needle) {
  if (!all.includes(needle)) { failed++; console.error(`FAIL ${name}: tidak ada "${needle}"`); }
}

/* ---- normalizeWsUrl ---- */
eq("ws lokal", api.normalizeWsUrl("ws://192.168.1.5:8765/"), "ws://192.168.1.5:8765/");
eq("ws tanpa path", api.normalizeWsUrl("ws://localhost:8765"), "ws://localhost:8765/");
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
eq("sero", api.isLocalHost("0.0.0.0"), true);
eq("publik", api.isLocalHost("aterolas.vercel.app"), false);
eq("kosong", api.isLocalHost(""), false);

/* ---- isBlockedMixedContent ---- */
eq("ws di http aman", api.isBlockedMixedContent("ws://192.168.1.5:8765/"), false);
eq("ws di https diblokir", pub.isBlockedMixedContent("ws://192.168.1.5:8765/"), true);
eq("wss di https aman", pub.isBlockedMixedContent("wss://aterkia-asv.ngrok-free.app"), false);
eq("url rusak dianggap blokir", api.isBlockedMixedContent("bukan-url"), true);

/* ---- normalizeTunnelUrl ---- */
eq("https -> wss", api.normalizeTunnelUrl("https://aterkia-asv.ngrok-free.app"),
   "wss://aterkia-asv.ngrok-free.app/");
eq("wss tetap", api.normalizeTunnelUrl("wss://aterkia-asv.ngrok-free.app"),
   "wss://aterkia-asv.ngrok-free.app/");
eq("http -> ditolak jadi ws", api.normalizeTunnelUrl("http://aterkia-asv.ngrok-free.app"), "");
eq("ws ditolak", api.normalizeTunnelUrl("ws://aterkia-asv.ngrok-free.app"), "");
eq("kosong", api.normalizeTunnelUrl(""), "");
eq("sampah", api.normalizeTunnelUrl("bukan-url"), "");

/* ---- resolveWsUrl: lokal / LAN ---- */
eq("lokal 192.168", api.resolveWsUrl({ protocol: "http:", hostname: "192.168.1.5" }),
   "ws://192.168.1.5:8765/");
eq("localhost", api.resolveWsUrl({ protocol: "http:", hostname: "localhost" }),
   "ws://localhost:8765/");
eq("0.0.0.0 -> 127.0.0.1", api.resolveWsUrl({ protocol: "http:", hostname: "0.0.0.0" }),
   "ws://127.0.0.1:8765/");
eq("lan 10 port kustom", api.resolveWsUrl({ protocol: "http:", hostname: "10.0.0.7", wsPort: 8766 }),
   "ws://10.0.0.7:8766/");
eq("lan 172.20", api.resolveWsUrl({ protocol: "http:", hostname: "172.20.1.2" }),
   "ws://172.20.1.2:8765/");
eq("lokal abaikan tunnel", api.resolveWsUrl({
  protocol: "http:", hostname: "192.168.1.5",
  staticTunnelUrl: "wss://aterkia-asv.ngrok-free.app" }),
  "ws://192.168.1.5:8765/");

/* ---- resolveWsUrl: publik + ngrok ---- */
eq("https + ngrok valid", pub.resolveWsUrl({
  protocol: "https:", hostname: "aterolas.vercel.app",
  staticTunnelUrl: "wss://aterkia-asv.ngrok-free.app" }),
  "wss://aterkia-asv.ngrok-free.app/");
eq("https + https dinegosiasi ke wss", pub.resolveWsUrl({
  protocol: "https:", hostname: "aterolas.vercel.app",
  staticTunnelUrl: "https://aterkia-asv.ngrok-free.app" }),
  "wss://aterkia-asv.ngrok-free.app/");
eq("https tanpa domain statis", pub.resolveWsUrl({
  protocol: "https:", hostname: "aterolas.vercel.app", staticTunnelUrl: "" }), "");
eq("https domain tak aman ditolak", pub.resolveWsUrl({
  protocol: "https:", hostname: "aterolas.vercel.app",
  staticTunnelUrl: "ws://aterkia-asv.ngrok-free.app" }), "");
eq("https sampah ditolak", pub.resolveWsUrl({
  protocol: "https:", hostname: "aterolas.vercel.app",
  staticTunnelUrl: "bukan-url" }), "");
eq("default STATIC_TUNNEL_WS_URL ngrok-free.dev", pub.STATIC_TUNNEL_WS_URL,
   "wss://gracelyn-inbound-uncontagiously.ngrok-free.dev");
eq("resolve publik pakai domain ngrok-free.dev", pub.resolveWsUrl({
  protocol: "https:", hostname: "aterolas.vercel.app" }),
  "wss://gracelyn-inbound-uncontagiously.ngrok-free.dev/");

/* ---- tidak ada lagi UI yang dihapus ---- */
absent("badge LIVE", ">LIVE<");
absent("LIVE pill", "LIVE</span>");
absent("Menunggu frame", "Menunggu frame");
absent("Green Box", "Green Box");
absent("alt kamera utama", "kamera utama");
absent("stepper", "stepForState");
absent("modal setup", "setupModal");
absent("prompt", "window.prompt");
absent("localStorage", "localStorage");
absent("Leaflet", "leaflet");
absent("innerHTML", "innerHTML");
absent("GIST_RAW_URL", "GIST_RAW_URL");
absent("api.github", "api.github.com");
absent("trycloudflare", "trycloudflare");
absent("cloudflared", "cloudflared");
absent("cf_tunnel", "cf_tunnel");
absent("FIXED_WSS_URL", "FIXED_WSS_URL");
absent("DEMO PREVIEW", "DEMO PREVIEW");
absent("link eksternal", "<link");
absent("script eksternal", '<script src="http');
absent("import css", "@import");
absent("overflow scroll", "overflow-y:auto");
absent("overflow scroll horiz", "overflow-x:auto");

/* ---- layout lengkap yang harus ada ---- */
present("marker start", "PURE JS START");
present("marker end", "PURE JS END");
present("STATIC_TUNNEL_WS_URL", "STATIC_TUNNEL_WS_URL");
present("resolveWsUrl", "resolveWsUrl");
present("tema terang", "#eceff1");
present("permukaan kartu", "#FFFFFF");
present("tinta industri", "#1B2631");
present("pemisah internal", "#CFD8DC");
present("aksen navy", "#13293D");
present("aksen slate", "#4A5D6E");
present("aksen amber", "#C97A10");
present("status teal", "#1D6F63");
present("fault bata", "#b23a2f");
present("horizon langit", "#2B4C7E");
present("horizon bawah", "#1F5E56");
present("horizon garis", "#e09f3e");
present("font sistem", "system-ui");
present("tabular-nums", "tabular-nums");
present("logo mini", "./profile.webp");
present("satu badge arm", "DISARMED");
present("badge FAULT", "FAULT");
present("pill mode", 'id="pill-mode"');
present("pill baterai", 'id="pill-batt"');
present("pill heartbeat", 'id="pill-hb"');
present("100dvh", "100dvh");
present("overflow hidden", "overflow:hidden");
present("CAM 1", "CAM 1");
present("CAM 2", "CAM 2");
absent("label side lama", "CAM 2 · SIDE");
absent("arm di kotak kamera", "vlabel");
present("NO FEED", "NO FEED");
present("video tersembunyi", "display:none");
present("object-fit contain", "object-fit:contain");
present("kompas svg", "compass-needle");
present("artificial horizon", "horizon-plane");
present("radar canvas", 'id="track"');
present("radar wrap", "radar-wrap");
present("min-height nol", "min-height:0");
present("overlay standby", 'id="standby"');
present("parallax lift", ".standby.lift");
present("frame jpeg", "image/jpeg");
present("rect-paced coords", 'id="coords"');
present("reconnect 2 s", "2000");
present("watchdog 10 s", "1e4");

/* urutan top bar: tidak ada duplikat badge arm */
const armCount = (html.match(/id="pill-arm"/g) || []).length;
eq("satu badge arm", armCount, 1);

if (failed) { console.error(`${failed} assertion gagal`); process.exit(1); }
console.log("ok: semua assertion dashboard lulus");
