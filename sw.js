// LIFTGrind offline support: the app opens without internet after the first visit.
// Network first (so a new version shows up at once when online), the saved copy when offline.
const CACHE = 'liftgrind-0.22.2';
// 'liftgrind-models' holds the downloaded body models (app.html, modelBuf) and is kept over updates;
// the other Grind apps share this address, so only LIFTGrind's own old copies are removed
const FILES = ['./', './index.html', './trystero.js', './manifest.webmanifest', './icons/icon-192.png', './icons/icon-512.png', './icons/icon-maskable-512.png', './icons/apple-touch-icon-180.png', './icons/liftgrind-icon.svg'];
self.addEventListener('install', e => { e.waitUntil(caches.open(CACHE).then(c => c.addAll(FILES)).then(() => self.skipWaiting())); });
self.addEventListener('activate', e => { e.waitUntil(caches.keys().then(ks => Promise.all(ks.filter(k => /^liftgrind-[\d.]+$/.test(k) && k !== CACHE).map(k => caches.delete(k)))).then(() => self.clients.claim())); });
self.addEventListener('fetch', e => {
  const r = e.request;
  if (r.method !== 'GET' || new URL(r.url).origin !== location.origin) return;
  e.respondWith((async () => {
    const c = await caches.open(CACHE);
    try {
      // pages and app files always ask the server (no stale browser cache); version.json is never cached
      const fresh = r.mode === 'navigate' || /\.(html|js|json|webmanifest)$/.test(new URL(r.url).pathname);
      if (/version\.json$/.test(new URL(r.url).pathname)) return fetch(r, { cache: 'no-store' });
      const net = await Promise.race([fetch(r, fresh ? { cache: 'no-cache' } : {}), new Promise((_, no) => setTimeout(() => no(new Error('slow')), 4000))]);
      if (net && net.ok) c.put(r, net.clone());
      return net;
    } catch (err) {
      return (await c.match(r, { ignoreSearch: true })) || (r.mode === 'navigate' ? c.match('./index.html') : Response.error());
    }
  })());
});
// tapping the "analysis done" notification brings the app back
self.addEventListener('notificationclick', e => { e.notification.close(); e.waitUntil(self.clients.matchAll({ type: 'window' }).then(cs => cs.length ? cs[0].focus() : self.clients.openWindow('./'))); });
