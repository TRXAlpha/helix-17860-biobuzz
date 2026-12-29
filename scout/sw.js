// Keeps the app on the phone, so that it opens without internet. New files win when there is internet.
const FILES = ['./', 'app.css', 'icon.svg', 'manifest.webmanifest', 'data/season.json', ...['app', 'ui', 'store', 'event', 'advice', 'forecast', 'rules', 'season', 'model', 'ftcscout', 'sheet', 'room', 'practice'].map(f => `js/${f}.js`)];
self.addEventListener('install', e => e.waitUntil(caches.open('waggle-app').then(c => c.addAll(FILES)).then(() => self.skipWaiting())));
self.addEventListener('activate', e => e.waitUntil(self.clients.claim()));
self.addEventListener('fetch', e => {
  const u = new URL(e.request.url); if (e.request.method !== 'GET' || u.origin !== location.origin || u.pathname.includes('/api/')) return;
  const key = u.pathname.endsWith('/') ? './' : e.request;
  e.respondWith(caches.open('waggle-app').then(async c => {
    const old = await c.match(key), fresh = fetch(e.request).then(r => { if (r.ok) c.put(key, r.clone()); return r; });
    if (!old) return fresh; return Promise.race([fresh.catch(() => old), new Promise(f => setTimeout(f, 2500, old))]);     // slow gym Wi-Fi: do not wait
  }));
});
