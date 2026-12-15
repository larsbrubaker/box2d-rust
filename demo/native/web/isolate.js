// GitHub Pages cannot set cross-origin isolation headers. Only intercept
// documents and worker scripts within this Studio installation.
self.addEventListener("install", event => event.waitUntil(self.skipWaiting()));
self.addEventListener("activate", event => event.waitUntil(self.clients.claim()));
self.addEventListener("fetch", event => {
    const req = event.request;
    if (!req.url.startsWith(self.registration.scope) ||
        !["document", "worker"].includes(req.destination)) return;
    event.respondWith((async () => {
        const response = await fetch(req);
        if (!response.ok) return response;
        const headers = new Headers(response.headers);
        headers.set("Cross-Origin-Opener-Policy", "same-origin");
        headers.set("Cross-Origin-Embedder-Policy", "require-corp");
        return new Response(response.body, {status: response.status, headers});
    })());
});
