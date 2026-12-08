#!/usr/bin/env bash
# Cross-compiles dirtbike_dash for a 64-bit Raspberry Pi (aarch64) inside Docker.
# No cross-compilation tooling touches the host system - everything lives in the image.
#
# Usage:
#   ./build-pi.sh                           # default: real bike build (reads can0)
#   ./build-pi.sh "can gps soc b6 release"  # custom feature list
#   ./build-pi.sh "can soc b6 release sim"  # simulator build, for bench testing only
#
# Output: dirtbike_dash/target/aarch64-unknown-linux-gnu/release/dashboard
set -euo pipefail

# Deployment default. Do NOT add `sim` or `fakesim` here: they make the dash
# show simulated data instead of reading the bike's real CAN bus.
FEATURES="${1:-can gps soc b6 release}"
IMAGE_TAG="dirtbike-dash-aarch64-builder"
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CACHE_DIR="$REPO_ROOT/.docker-cache"

# loud warning if a simulator feature was asked for, so it can't end up on the bike by accident
for f in $FEATURES; do
    if [[ "$f" == "sim" || "$f" == "fakesim" ]]; then
        echo "WARNING: building with '$f' - this binary shows SIMULATED data." >&2
        echo "WARNING: do not deploy it to the bike." >&2
    fi
done

mkdir -p "$CACHE_DIR/registry" "$CACHE_DIR/git"

docker build -t "$IMAGE_TAG" -f "$REPO_ROOT/docker/aarch64/Dockerfile" "$REPO_ROOT/docker/aarch64"

docker run --rm \
    --user "$(id -u):$(id -g)" \
    -e HOME=/tmp \
    -v "$REPO_ROOT/dirtbike_dash:/work" \
    -v "$CACHE_DIR/registry:/usr/local/cargo/registry" \
    -v "$CACHE_DIR/git:/usr/local/cargo/git" \
    -w /work \
    "$IMAGE_TAG" \
    cargo build --release --target aarch64-unknown-linux-gnu --features "$FEATURES"

echo
echo "Built with features: $FEATURES"
echo "Binary: dirtbike_dash/target/aarch64-unknown-linux-gnu/release/dashboard"
