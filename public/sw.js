// sw.js: the service worker. It keeps the app's files so the app opens with no signal, for example
// at a launch site.
// The page comes from the network first, so a new version loads whenever there is a connection.
// The cached copy is used when the network fails or takes more than 3 s (a weak signal).
// The page makes that choice once per load, and its files follow it. So one load never mixes a new
// app.js with an old decode.js.
// "no-cache" skips the browser's HTTP cache, so the files come from the latest deploy. _headers sets
// Cloudflare's caching.
const CACHE = "tinyfc-v20";
const FILES = [
    "./", "index.html", "theme.js", "style.css", "app.js", "stlink.js", "decode.js", "zip.js",
    "attitude.js", "view3d.js", "vendor/three.js", "vendor/fonts.css", "manifest.webmanifest",
    "icon-192.png", "icon-512.png",
];
const NETWORK_WAIT_MS = 3000;

self.addEventListener("install", event => {
    event.waitUntil(caches.open(CACHE).then(cache => cache.addAll(FILES)));
    self.skipWaiting();
});

self.addEventListener("activate", event => {
    // Delete the caches of older versions.
    const deleteOld = caches.keys().then(keys => {
        const old = keys.filter(key => key !== CACHE);
        return Promise.all(old.map(key => caches.delete(key)));
    });
    event.waitUntil(deleteOld);
    self.clients.claim();
});

// This page load's choice. The request for the page sets it.
let fromCache = false;

self.addEventListener("fetch", event => {
    const request = event.request;
    if (request.method !== "GET") {
        return;
    }

    function cached() {
        return caches.match(request, { ignoreSearch: true });
    }

    function fetchAndKeep() {
        return fetch(request, { cache: "no-cache" }).then(response => {
            if (response.ok) {
                const copy = response.clone();
                caches.open(CACHE).then(cache => cache.put(request, copy));
            }
            return response;
        });
    }

    if (request.mode === "navigate") {
        // The page: the network, unless it fails or takes more than 3 s.
        const network = fetchAndKeep();
        const networkOrCache = network.then(response => response, () => "cache");
        // After 3 s, use the cache. With nothing cached, keep waiting for the network.
        const slow = new Promise(resolve => setTimeout(resolve, NETWORK_WAIT_MS))
            .then(cached)
            .then(response => {
                if (response) {
                    return "cache";
                }
                return networkOrCache;
            });

        event.respondWith(Promise.race([networkOrCache, slow]).then(winner => {
            fromCache = (winner === "cache");
            if (fromCache) {
                return cached().then(response => response || network);
            }
            return winner;
        }));
        return;
    }

    // The page's files come from the same place as the page. From the network, they fall back to the
    // cache only if the request fails.
    if (fromCache) {
        event.respondWith(cached().then(response => response || fetchAndKeep()));
    } else {
        event.respondWith(fetchAndKeep().catch(() => cached()));
    }
});
