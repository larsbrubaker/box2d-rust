#!/usr/bin/env bash
# Build isolated and serial versions from the same Rust application.
set -eo pipefail
cd "$(dirname "$0")"
nightly=nightly-2026-11-24
target=wasm32-unknown-unknown
# Disable LLVM's auto-vectorization of AGG preview swatches (CONVERT_LOW_U).
# Explicit wasm32 simd128 intrinsics in Box2D stay enabled.
flags="-C target-feature=+atomics,+bulk-memory,+mutable-globals,+simd128 -C link-arg=--shared-memory -C link-arg=--max-memory=2147483648 -C link-arg=--import-memory -C link-arg=--export=__wasm_init_tls -C link-arg=--export=__tls_size -C link-arg=--export=__tls_align -C link-arg=--export=__tls_base -C no-vectorize-slp -C no-vectorize-loops"
for mode in single double; do
    out=web/pkg
    features=()
    if [[ "$mode" == double ]]; then
        out+=/double
        features=(--features double-precision)
    fi
    RUSTFLAGS="$flags" cargo +"$nightly" build -Z build-std=std,panic_abort --target "$target" --release --features threads "${features[@]}"
    wasm-bindgen --target web --no-typescript "target/$target/release/box2d_native.wasm" --out-dir "$out"
    RUSTFLAGS="-C target-feature=+simd128" cargo build --target "$target" --release "${features[@]}"
    wasm-bindgen --target web --no-typescript "target/$target/release/box2d_native.wasm" --out-dir "$out/serial"
done
