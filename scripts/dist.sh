#!/usr/bin/env bash
# Cross-compiles and packages ferroute release archives for every supported target from
# one Linux host (zig as the cross linker via cargo-zigbuild). Runs inside the Docker
# `cross` stage (`make dist`) and in the release workflow.
# Usage: scripts/dist.sh <version-tag> [target...]
#
# GPU policy (`--features gpu`, wgpu: Vulkan / DX12 loaded at run time; `--accel auto` falls
# back to CPU when no adapter is found, so GPU builds are safe everywhere they start):
#   * linux musl      CPU only. Fully static, cannot dlopen libvulkan: the portable fallback.
#   * linux glibc     `ferroute-<tag>-<triple>-gpu` (glibc >= 2.28 via zigbuild suffix) = GPU.
#   * windows gnu     GPU in the main archive (DX12/Vulkan are system DLLs).
#   * macOS           CPU only: Metal/Foundation framework linking needs the Apple SDK, which
#                     the Linux cross container does not (and must not) vendor.
# A target may be given as `<rust-triple>[.<glibc>][+gpu]`; the `+gpu` form adds the feature
# and a `-gpu` archive suffix unless the triple is Windows (GPU is its main build).
set -euo pipefail
tag="${1:?usage: $0 <tag> [target...]}"
shift || true
targets=("$@")
if [ ${#targets[@]} -eq 0 ]; then
  targets=(
    x86_64-unknown-linux-musl
    aarch64-unknown-linux-musl
    x86_64-unknown-linux-gnu.2.28+gpu
    aarch64-unknown-linux-gnu.2.28+gpu
    x86_64-apple-darwin
    aarch64-apple-darwin
    x86_64-pc-windows-gnu+gpu
  )
fi
root="$(cd "$(dirname "$0")/.." && pwd)"
out="$root/dist"
target_dir="${CARGO_TARGET_DIR:-$root/target}"
mkdir -p "$out"
for spec in "${targets[@]}"; do
  echo "==> $spec"
  build="${spec%+gpu}"
  feat=()
  suffix=""
  if [[ "$spec" == *+gpu ]]; then
    feat=(--features gpu)
    [[ "$spec" == *windows* ]] || suffix="-gpu"
  fi
  t="$build"; [[ "$build" == *-gnu.* ]] && t="${build%.*.*}"
  cargo zigbuild --release --locked -p ferroute-cli "${feat[@]}" --target "$build" --manifest-path "$root/Cargo.toml"
  ext=""; [[ "$t" == *windows* ]] && ext=".exe"
  name="ferroute-${tag}-${t}${suffix}"
  stage="$(mktemp -d)"
  mkdir -p "$stage/$name"
  cp "$target_dir/$t/release/ferroute$ext" "$stage/$name/"
  cp "$root"/{LICENSE,NOTICE,COMMERCIAL.md,README.md} "$stage/$name/"
  if [[ "$t" == *windows* ]]; then
    archive="$name.zip"
    (cd "$stage" && python3 -I -c 'import sys,zipfile,pathlib
src=pathlib.Path(sys.argv[2]); z=zipfile.ZipFile(sys.argv[1],"w",zipfile.ZIP_DEFLATED)
[z.write(p, p.relative_to(src.parent)) for p in sorted(src.rglob("*"))]; z.close()' "$out/$archive" "$name")
  else
    archive="$name.tar.gz"
    tar -C "$stage" -czf "$out/$archive" "$name"
  fi
  (cd "$out" && sha256sum "$archive" > "$archive.sha256")
  rm -rf "$stage"
  echo "    $out/$archive"
done
