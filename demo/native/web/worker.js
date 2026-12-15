// Worker startup glue. Simulation and task dispatch live in Rust.
self.onmessage = async ({data: {url, module, memory, index}}) => {
    const api = await import(url);
    api.initSync({module, memory});
    self.postMessage("ready");
    api.run_worker(index);
};
