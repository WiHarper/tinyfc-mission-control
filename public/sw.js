// Offline support: keep the app's files so it opens with no signal (a launch site). Network first, so a new
// version is picked up whenever there is a connection; the cached copy is used when offline or when the network
// takes more than 3 s (weak signal at a launch site). That choice is made once per page load, on the page itself,
// and its files follow it, so one load never mixes a new app.js with an old decode.js. "no-cache" skips the
// browser's HTTP cache, so the files come from the latest deploy rather than whatever the browser kept
// (Cloudflare's caching is set in _headers).
const CACHE = "tinyfc-v18";
const FILES = ["./", "index.html", "theme.js", "style.css", "app.js", "stlink.js", "decode.js", "zip.js", "attitude.js", "view3d.js", "vendor/three.js",
  "vendor/fonts.css", "manifest.webmanifest", "icon-192.png", "icon-512.png"];
self.addEventListener("install", e => { e.waitUntil(caches.open(CACHE).then(c => c.addAll(FILES))); self.skipWaiting(); });
self.addEventListener("activate", e => {
  e.waitUntil(caches.keys().then(ks => Promise.all(ks.filter(k => k !== CACHE).map(k => caches.delete(k)))));
  self.clients.claim();
});
let fromCache = false;                                // this page load's choice (set by the page request)
self.addEventListener("fetch", e => {
  if (e.request.method !== "GET") return;
  const cached = () => caches.match(e.request, { ignoreSearch: true });
  const fetchNet = () => fetch(e.request, { cache: "no-cache" }).then(r => {
    if (r.ok) { const copy = r.clone(); caches.open(CACHE).then(c => c.put(e.request, copy)); }
    return r;
  });
  if (e.request.mode === "navigate") {                // the page: network, unless it fails or takes over 3 s
    const net = fetchNet(), netOr = net.then(r => r, () => "cache");
    const slow = new Promise(res => setTimeout(res, 3000)).then(cached).then(r => r ? "cache" : netOr);   // nothing cached: wait
    e.respondWith(Promise.race([netOr, slow]).then(r => {
      fromCache = r === "cache";
      return fromCache ? cached().then(c => c || net) : r;
    }));
    return;
  }
  // its files: from the same place as the page (the network falls back to the cache only if it fails outright)
  e.respondWith(fromCache ? cached().then(c => c || fetchNet()) : fetchNet().catch(() => cached()));
});
