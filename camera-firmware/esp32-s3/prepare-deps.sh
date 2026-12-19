#!/bin/bash
set -euo pipefail
cd -- "$(dirname -- "$0")"
revision=512ed0b0dc5f5320f3d9ca5a5aea189803f87f31
mkdir -p deps
if [ ! -d deps/esp-dl/.git ]; then
    git clone --no-checkout https://github.com/espressif/esp-dl.git deps/esp-dl
fi
git -C deps/esp-dl fetch origin "$revision"
git -C deps/esp-dl checkout --detach "$revision"
test "$(git -C deps/esp-dl rev-parse HEAD)" = "$revision"
