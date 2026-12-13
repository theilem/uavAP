#!/usr/bin/env bash
# Fetches the git submodules needed to build uavAP (cpsCore and its Catch2, cpp_redis,
# tacopie) as GitHub source archives at the commits pinned by uavAP b7015f6 / cpsCore 169fb40,
# when the checkout was made without --recurse-submodules. Archives avoid anonymous git
# clones, which GitHub sometimes refuses from build containers.
# Usage: docker/fetch_submodules.sh <uavAP source dir>
set -euo pipefail
ROOT=$(cd "$1" && pwd)

fetch() { # <owner/repo> <commit> <destination>
    local dest="$3"
    if [ -n "$(ls -A "$dest" 2>/dev/null)" ]; then
        echo "keep $dest"
        return
    fi
    mkdir -p "$dest"
    curl -fsSL --retry 5 "https://codeload.github.com/$1/tar.gz/$2" | tar -xz -C "$dest" --strip-components=1
    echo "fetched $1@$2 -> $dest"
}

fetch theilem/cpsCore    169fb405ae2aa57878379a30dc92c2348b724293 "$ROOT/extern/cpsCore"
fetch catchorg/Catch2    ee1450f268dfd5c13aa8670ba97e93cabaf2e15d "$ROOT/extern/cpsCore/extern/Catch2"
fetch theilem/cpp_redis  ba489c26be235a7c27b9006cbcde246881906aa6 "$ROOT/extern/cpsCore/extern/cpp_redis"
fetch Cylix/tacopie      6a0cfca305cb03dad91d680bff7b06fa8f4b7adc "$ROOT/extern/cpsCore/extern/cpp_redis/tacopie"
