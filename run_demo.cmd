@echo off
setlocal
cd /d "%~dp0demo\native"
set "RUSTFLAGS=%RUSTFLAGS% -C target-feature=+simd128"
call wasm-pack build --target web --out-dir web/pkg --no-typescript || exit /b 1
echo Box2D Studio at http://localhost:3000/
py -3 -m http.server 3000 --bind 127.0.0.1 --directory web
