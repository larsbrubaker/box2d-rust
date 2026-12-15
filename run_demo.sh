#!/bin/sh
set -eu
cd "$(dirname "$0")/demo/native"
bash build-web.sh
echo "Box2D Studio at http://localhost:3000/"
exec python3 -m http.server 3000 --bind 127.0.0.1 --directory web
