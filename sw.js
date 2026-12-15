// sw.js - Service Worker PWA untuk KNIGHT DAC // RP2040 WebUSB Controller
const CACHE_NAME = 'knight-dac-rp2040-mode1';

// Daftar aset inti aplikasi kontrol WebUSB yang disimpan untuk akses offline
const PRECACHE_ASSETS = [
  './',
  './index.html',
  './manifest.json'
];

// Tahap Instalasi: simpan seluruh aset inti ke Cache Storage & aktifkan segera
self.addEventListener('install', (event) => {
  event.waitUntil(
    caches.open(CACHE_NAME)
      .then((cache) => cache.addAll(PRECACHE_ASSETS))
      .then(() => self.skipWaiting())
  );
});

// Tahap Aktivasi: bersihkan cache versi lama agar pembaruan UI langsung diterapkan
self.addEventListener('activate', (event) => {
  event.waitUntil(
    caches.keys()
      .then((cacheNames) =>
        Promise.all(
          cacheNames
            .filter((name) => name !== CACHE_NAME)
            .map((oldName) => caches.delete(oldName))
        )
      )
      .then(() => self.clients.claim())
  );
});

// Tahap Fetch: strategi Network-First dengan fallback Cache untuk dukungan offline penuh
self.addEventListener('fetch', (event) => {
  const { request } = event;

  // Abaikan metode selain GET (misalnya POST)
  if (request.method !== 'GET') return;

  const url = new URL(request.url);

  // Hanya tangani permintaan dari origin yang sama (abaikan ekstensi browser / CDN luar)
  if (url.origin !== self.location.origin) return;

  event.respondWith(
    fetch(request)
      .then((networkResponse) => {
        // Perbarui salinan cache jika respons jaringan valid
        if (networkResponse && networkResponse.status === 200 && networkResponse.type === 'basic') {
          const responseClone = networkResponse.clone();
          caches.open(CACHE_NAME).then((cache) => {
            cache.put(request, responseClone);
          });
        }
        return networkResponse;
      })
      .catch(async () => {
        // Jika offline, ambil dari Cache Storage
        const cachedResponse = await caches.match(request);
        if (cachedResponse) {
          return cachedResponse;
        }

        // Fallback ke index.html untuk permintaan navigasi halaman PWA
        if (request.mode === 'navigate') {
          const fallbackHtml = await caches.match('./index.html');
          if (fallbackHtml) return fallbackHtml;
        }

        return new Response('Offline - Aset tidak ditemukan di cache.', {
          status: 503,
          statusText: 'Service Unavailable',
          headers: { 'Content-Type': 'text/plain; charset=utf-8' }
        });
      })
  );
});
