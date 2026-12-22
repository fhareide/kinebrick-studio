# kinebrick-render

Kinebrick Studio's photoreal renderer: a small program on [Cycles](https://projects.blender.org/blender/cycles),
the path tracer from Blender, that renders the `.glb` the app exports. The app ships it in a
`render/` folder beside itself, and uses it for the Render window's Cycles engine. Blender can still
do the rendering instead (Render window › Renderer › Blender).

It takes the same arguments and prints the same progress lines as the Blender script
`tools/render/render_gltf.py`, and gives the same picture: the same materials, gaps and rounded
edges, lighting (one of the HDRIs in `hdri/` plus a soft key light), camera and tone mapping
(Khronos PBR Neutral). Only wear and fingerprints are the script's alone.

```
kinebrick-render model.glb out.png --samples 128 --size 1920x1080 --hdri studio
kinebrick-render model.glb frames.png --sequence --seconds 4 --fps 30 --turntable
kinebrick-render --list-devices
```

GPUs: CUDA (Nvidia) and HIP (AMD) on Windows and Linux, Metal on Apple silicon Macs; the CPU
otherwise, or with `--cpu`. OptiX is not built in: its SDK may not be shipped. Intel Macs have no
built-in renderer (Cycles 5 has no libraries for them); they render with Blender.

## Building

Needs CMake 3.21 or newer, Ninja, git and git-lfs, Python 3, and the platform's compiler
(Visual Studio 2022 on Windows, Xcode's clang on macOS, GCC on Linux).

```
python tools/cycles/fetch.py ../cycles-build
```

fetches Cycles at the version in `fetch.py`, the folders of Blender's precompiled libraries a lean
build needs (about 1.8 GB on Windows), and the libraries' licences. Then on Windows

```
tools\cycles\build-windows.bat ..\cycles-build\cycles ..\cycles-build\build ..\cycles-build\render
```

and elsewhere

```
cmake -S tools/cycles -B ../cycles-build/build -G Ninja -DCMAKE_BUILD_TYPE=Release -DCYCLES_DIR=../cycles-build/cycles -DCMAKE_INSTALL_PREFIX=../cycles-build/render
cmake --build ../cycles-build/build
cmake --install ../cycles-build/build
```

The install folder is the `render/` folder the app looks for beside itself. To try a build of your
own with the app, set `KB_RENDER_EXE` to the program.

`-DKB_CUDA_BINARIES=ON` and `-DKB_HIP_BINARIES=ON` also build the CUDA and HIP kernels, which
need the CUDA toolkit (12.x) and the HIP SDK (6.0 or newer); without them the GPU devices are there
but have no kernels to run. Metal compiles its kernels on the first render.

## Licences

Cycles is Apache-2.0. The program links Blender's builds of OpenImageIO, OpenColorIO, OpenEXR,
Embree, OpenImageDenoise, oneTBB, OpenPGL and the libraries they use; their copyright notices and
licence texts are in `licenses/` (`license.md`, from Blender's `release/license`). The lighting in
`hdri/` is CC0 (Poly Haven), from Blender's studio lights. `third_party/cgltf.h` is MIT.

Blender's OpenImageIO library has libheif (LGPL-3.0-or-later) linked into it. Its source and the
scripts Blender builds these libraries with are at
<https://projects.blender.org/blender/blender/src/branch/main/build_files/build_environment>;
OpenImageIO's shared library can be replaced by one built from them with a changed libheif.
