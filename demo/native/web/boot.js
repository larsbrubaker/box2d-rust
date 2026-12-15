const options = new URLSearchParams(location.search);
const precision = options.get("precision") ??
    (/^(World\/)?Far (Gate|Pyramid|Ragdolls)$/i.test(options.get("scene")) ? "double" : "single");
const parallel = navigator.hardwareConcurrency > 1 && options.get("threads") !== "1";

async function isolate() {
    if (!parallel || globalThis.crossOriginIsolated || !navigator.serviceWorker ||
        navigator.serviceWorker.controller || window !== window.top) return;
    await navigator.serviceWorker.register("./isolate.js");
    await navigator.serviceWorker.ready;
    if (!navigator.serviceWorker.controller) {
        await new Promise(resolve => navigator.serviceWorker.addEventListener(
            "controllerchange", resolve, {once:true}));
    }
    location.reload();
    await new Promise(() => {});
}

async function boot() {
    try {
        await Promise.race([isolate(), new Promise(resolve => setTimeout(resolve, 4000))]);
    } catch (error) {
        console.warn("Browser isolation unavailable", error);
    }
    const base = "./pkg/" + (precision === "double" ? "double/" : "");
    if (parallel && globalThis.crossOriginIsolated && typeof SharedArrayBuffer !== "undefined") {
        const pool = [];
        try {
            const url = new URL(base + "box2d_native.js", location.href).href;
            const api = await import(url);
            const module = await WebAssembly.compileStreaming(fetch(new URL("box2d_native_bg.wasm", url)));
            const {memory} = await api.default({module_or_path:module});
            const count = Math.min(8, navigator.hardwareConcurrency);
            await Promise.all(Array.from({length: count - 1}, (_, index) =>
                new Promise((resolve, reject) => {
                    const worker = new Worker("./worker.js", {type:"module"});
                    pool.push(worker);
                    const timer = setTimeout(() => reject(Error("Worker startup timed out")), 10000);
                    worker.onerror = reject;
                    worker.onmessage = () => {clearTimeout(timer); resolve()};
                    worker.postMessage({url, module, memory, index});
                })));
            api.configure_workers(pool.length);
            document.documentElement.dataset.workers = String(count);
            return api;
        } catch (error) {
            pool.forEach(worker => worker.terminate());
            console.warn("Using serial physics", error);
        }
    }
    const api = await import(base + "serial/box2d_native.js");
    await api.default();
    document.documentElement.dataset.workers = "1";
    return api;
}

try {
    const api = await boot();
    document.documentElement.dataset.precision = precision;
    api.start();
    document.querySelector("#status").remove();
} catch (error) {
    document.querySelector("#status").textContent = "Box2D Studio could not start. " + error;
    console.error(error);
}
