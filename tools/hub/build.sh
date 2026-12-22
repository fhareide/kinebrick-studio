#!/usr/bin/env bash
# Builds what runs programmable hubs' Pybricks programs (help topic `hubs`, plan
# docs/plans/programmable-hubs.md §13): the Kinebrick hub (`kinebrick-hub`, Pybricks' firmware
# built for the desktop) and the MicroPython compiler (`mpy-cross`). The release puts both beside
# the app, where `kb_hub` looks for them.
#
# The source is Pybricks' own (pybricks-micropython) at a fixed commit, with our patch on top
# (kinebrick.patch: the `kinebrick` brick, the link to the simulation and its drivers).
#
#   tools/hub/build.sh linux   <out> [<generated.tar.gz>]
#   tools/hub/build.sh macos   <out>
#   tools/hub/build.sh windows <out> <generated.tar.gz>
#
# Linux and macOS build with make (macOS: a universal binary, arm64 and x86_64). Windows has no
# make build: it compiles the Linux build's compile lines again with LLVM's clang
# (bricks/kinebrick/win_build.py), with the files the Linux build generated (its third argument
# writes them), and builds mpy-cross with MSBuild (in Git Bash, MSBuild on the PATH).
#
# <out> gets kinebrick-hub, mpy-cross (with .exe on Windows) and Pybricks' licence. The source is
# fetched into target/pybricks (or $KB_PYBRICKS_SRC) and kept until the commit or patch changes.
set -euo pipefail

REPO=https://github.com/pybricks/pybricks-micropython.git
# v4.1.3
REV=c860b6a00301fb7c6ecd429da11dcb5a6c557c7a

here=$(cd "$(dirname "$0")" && pwd)
os=${1:?linux, macos or windows}
out=${2:?the folder to put the programs in}
gen=${3:-}
src=${KB_PYBRICKS_SRC:-$here/../../target/pybricks}
mkdir -p "$out" "$src"
out=$(cd "$out" && pwd)
src=$(cd "$src" && pwd)
if [[ -n "$gen" ]]; then
  mkdir -p "$(dirname "$gen")"
  gen=$(cd "$(dirname "$gen")" && pwd)/$(basename "$gen")
fi
jobs=$(getconf _NPROCESSORS_ONLN 2>/dev/null || echo 4)

# The source at REV with the patch.
stamp="$REV $(git hash-object "$here/kinebrick.patch")"
if [[ "$(cat "$src/.kb-stamp" 2>/dev/null)" != "$stamp" ]]; then
  echo "Fetching Pybricks at $REV"
  rm -rf "$src"
  mkdir -p "$src"
  cd "$src"
  git init -q
  # The patch is LF; so is the checkout, on Windows too.
  git config core.autocrlf false
  git remote add origin "$REPO"
  git fetch -q --depth 1 origin "$REV"
  git checkout -q FETCH_HEAD
  # umm_malloc is marked `update = none` (only some hubs use it); this one does.
  git -c submodule.lib/umm_malloc.update=checkout submodule update -q --init --depth 1 micropython lib/umm_malloc
  # micropython-lib too: the Makefile clones it mid-build otherwise, which Apple's make 3.81 then
  # does not see.
  git -C micropython submodule update -q --init --depth 1 lib/micropython-lib
  git apply --whitespace=nowarn "$here/kinebrick.patch"
  echo "$stamp" > .kb-stamp
fi
cd "$src"
cp LICENSE "$out/PYBRICKS-LICENSE.txt"

# mpy-cross as make builds it (its folder, or build/ in newer MicroPython); further arguments
# name other places to look, relative to the folder.
mpy_cross_built() {
  local d=$1
  shift
  local p names=("$@")
  [[ ${#names[@]} -gt 0 ]] || names=(build/mpy-cross mpy-cross)
  for p in "${names[@]/#/$d/}"; do
    [[ -f "$p" && -x "$p" ]] && { echo "$p"; return; }
  done
  echo "mpy-cross was not built in $d" >&2
  return 1
}

case "$os" in
  linux)
    make -s -C micropython/mpy-cross -j"$jobs"
    # V=1: the compile lines, which the Windows build compiles again.
    if ! make -C bricks/kinebrick BUILD=build-ci V=1 -j"$jobs" > bricks/kinebrick/build-ci.log 2>&1; then
      grep -E "error|undefined" bricks/kinebrick/build-ci.log | head -40
      exit 1
    fi
    cp bricks/kinebrick/build-ci/pybricks-kinebrick "$out/kinebrick-hub"
    cp "$(mpy_cross_built micropython/mpy-cross)" "$out/mpy-cross"
    if [[ -n "$gen" ]]; then
      # What the build generated (headers, frozen modules, fonts) and its log, not its objects.
      cp bricks/kinebrick/build-ci.log bricks/kinebrick/build-ci/make.log
      tar -C bricks/kinebrick -czf "$gen" \
        --exclude='*.o' --exclude='*.d' --exclude='*.P' --exclude='*.map' --exclude=pybricks-kinebrick build-ci
    fi
    ;;
  macos)
    # mpy-cross for this Mac first: the hub's build runs it on its frozen modules.
    make -s -C micropython/mpy-cross -j"$jobs"
    hubs=() crosses=()
    # x86_64 without link-time optimisation: LLVM's LTO fails on it ("Interference usage of base
    # pointer/frame pointer"). The Makefile adds -flto after every flag it takes, so a wrapper
    # puts -fno-lto last.
    cat > "$src/clang-x86_64" <<'WRAP'
#!/bin/sh
exec clang -arch x86_64 "$@" -fno-lto
WRAP
    chmod +x "$src/clang-x86_64"
    for arch in arm64 x86_64; do
      cc="clang -arch $arch" copt="-Os -Wno-error"
      # x86_64: clang rejects gchelper's x86_64 assembly too; setjmp finds the GC roots instead,
      # as on Windows (win_build.py).
      [[ $arch == x86_64 ]] && cc="$src/clang-x86_64" copt="$copt -DMICROPY_GCREGS_SETJMP=1"
      # COPT: Apple's clang warns where gcc does not; the build's -Werror is for gcc. SIZE: the
      # Makefile prints the size with GNU `size -A`, which Apple's size does not have.
      make -s -C bricks/kinebrick BUILD="build-$arch" CC="$cc" COPT="$copt" SIZE=true -j"$jobs"
      hubs+=("bricks/kinebrick/build-$arch/pybricks-kinebrick")
      make -s -C micropython/mpy-cross BUILD="build-$arch" PROG="mpy-cross-$arch" \
        CFLAGS_EXTRA="-arch $arch" LDFLAGS_EXTRA="-arch $arch" -j"$jobs"
      crosses+=("$(mpy_cross_built micropython/mpy-cross "build-$arch/mpy-cross-$arch" "mpy-cross-$arch")")
    done
    lipo -create -output "$out/kinebrick-hub" "${hubs[@]}"
    lipo -create -output "$out/mpy-cross" "${crosses[@]}"
    ;;
  windows)
    [[ -n "$gen" && -f "$gen" ]] || { echo "windows needs the Linux build's generated files (build.sh linux <out> <file>)" >&2; exit 2; }
    rm -rf bricks/kinebrick/build-ci
    tar -C bricks/kinebrick -xzf "$gen"
    (cd bricks/kinebrick && KB_EXE="$out/kinebrick-hub.exe" python win_build.py build-ci/make.log .)
    [[ -f "$out/kinebrick-hub.exe" ]] || { echo "the hub did not link" >&2; exit 1; }
    # MicroPython's project turns warnings into errors, and each new MSVC finds new ones in its
    # code (C4047 and C4815 with the compiler of November 2026). `_CL_` is added after the
    # project's own options, so /WX- wins.
    MSYS_NO_PATHCONV=1 _CL_=/WX- MSBuild.exe micropython/mpy-cross/mpy-cross.vcxproj /nologo /v:minimal /p:Configuration=Release /p:Platform=x64
    cp micropython/mpy-cross/build/Releasex64/mpy-cross.exe "$out/mpy-cross.exe"
    ;;
  *)
    echo "unknown platform: $os (linux, macos or windows)" >&2
    exit 2
    ;;
esac
echo "Built in $out:"
ls -l "$out"
