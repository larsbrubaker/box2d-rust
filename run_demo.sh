#!/bin/sh
set -eu
cd "$(dirname "$0")/demo/native"
RUSTFLAGS="${RUSTFLAGS:-} -C target-feature=+simd128" wasm-pack build --target web --out-dir web/pkg --no-typescript
echo "Box2D Studio at http://localhost:3000/"
exec python3 -m http.server 3000 --bind 127.0.0.1 --directory web
