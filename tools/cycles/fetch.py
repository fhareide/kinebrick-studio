"""Fetches what kinebrick-render is built from: Cycles at CYCLES_TAG and, from Blender's
precompiled libraries for this platform, only the folders a lean Cycles build needs.

    python tools/cycles/fetch.py <dir>        # -> <dir>/cycles, with lib/<platform>/ and licenses/

Needs git and git-lfs. The libraries are Blender's (projects.blender.org/blender/lib-<platform>),
on the branch that matches the Cycles release. The full Windows set is about 7 GB; the folders
below are about 1.8 GB (most of it the SYCL runtime Embree is built with).
"""

import os
import platform
import subprocess
import sys

CYCLES_TAG = "v5.3.0"
LIB_BRANCH = "blender-v5.3-release"
CYCLES_URL = "https://projects.blender.org/blender/cycles.git"
LIB_URL = "https://projects.blender.org/blender/lib-{}.git"
# The copyright notices and licence texts of the libraries Blender ships (release/license).
BLENDER_URL = "https://projects.blender.org/blender/blender.git"

# OpenImageIO and what it links, OpenColorIO, Embree (with the SYCL runtime and Level Zero it is
# built against), OpenImageDenoise, OpenPGL (path guiding), TBB, PugiXML, and HIP RT's headers.
FOLDERS = [
    "OpenImageIO", "opencolorio", "openexr", "imath", "embree", "dpcpp", "level-zero",
    "openimagedenoise", "openpgl", "tbb", "pugixml", "zlib", "zstd", "png", "jpeg", "webp",
    "openjpeg", "openjph", "fmt", "brotli", "pystring", "pthreads", "hiprt", "epoxy",
    "sse2neon", "deflate", "tiff", "libdeflate", "aom",
]


def lib_platform():
    machine = platform.machine().lower()
    arm = machine in ("arm64", "aarch64")
    if sys.platform == "win32":
        return "windows_arm64" if arm else "windows_x64"
    if sys.platform == "darwin":
        if not arm:
            sys.exit("fetch.py: Cycles 5 has no precompiled libraries for Intel Macs")
        return "macos_arm64"
    return "linux_arm64" if arm else "linux_x64"


def run(*args, cwd=None, env=None):
    print("+", " ".join(args), flush=True)
    subprocess.run(args, cwd=cwd, env=env, check=True)


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    root = os.path.abspath(sys.argv[1])
    cycles = os.path.join(root, "cycles")
    os.makedirs(root, exist_ok=True)
    if not os.path.isdir(os.path.join(cycles, ".git")):
        run("git", "clone", "--depth", "1", "--branch", CYCLES_TAG, CYCLES_URL, cycles)
    plat = lib_platform()
    lib = os.path.join(cycles, "lib", plat)
    if not os.path.isdir(os.path.join(lib, ".git")):
        env = dict(os.environ, GIT_LFS_SKIP_SMUDGE="1")
        run("git", "clone", "--depth", "1", "--branch", LIB_BRANCH, LIB_URL.format(plat), lib, env=env)
    # The folders' names differ in case between platforms (OpenImageIO, openimageio).
    wanted = {f.lower() for f in FOLDERS}
    present = sorted(d for d in os.listdir(lib) if d.lower() in wanted and os.path.isdir(os.path.join(lib, d)))
    run("git", "lfs", "pull", "--include=" + ",".join(f + "/**" for f in present), cwd=lib)
    # Only release/license of Blender's repository: no history, no other files.
    licenses = os.path.join(cycles, "licenses")
    if not os.path.isfile(os.path.join(licenses, "release", "license", "license.md")):
        run("git", "clone", "--depth", "1", "--branch", LIB_BRANCH, "--filter=blob:none", "--sparse", BLENDER_URL, licenses)
        run("git", "sparse-checkout", "set", "release/license", cwd=licenses)
    print(f"fetch.py: Cycles {CYCLES_TAG} in {cycles}, libraries for {plat}")


if __name__ == "__main__":
    main()
