# kinebrick-render: Kinebrick Studio's photoreal renderer, a small program on Cycles (Blender's
# path tracer, Apache-2.0) that renders the app's .glb export. See tools/cycles/README.md.
#
#   cmake -S tools/cycles -B <build> -G Ninja -DCMAKE_BUILD_TYPE=Release -DCYCLES_DIR=<cycles checkout>
#   cmake --build <build> --target kinebrick-render && cmake --install <build> --prefix <out>
#
# CYCLES_DIR is a checkout of projects.blender.org/blender/cycles at the tag in CYCLES_VERSION
# (tools/cycles/fetch.py), with Blender's precompiled libraries for this platform under lib/.
cmake_minimum_required(VERSION 3.21)
project(kinebrick_render CXX C)

set(CYCLES_DIR "" CACHE PATH "Cycles source checkout (tools/cycles/fetch.py)")
if(NOT EXISTS "${CYCLES_DIR}/src/scene/scene.h")
  message(FATAL_ERROR "CYCLES_DIR=${CYCLES_DIR} is not a Cycles checkout (run tools/cycles/fetch.py)")
endif()

# Cycles' option() calls keep the values set here.
set(CMAKE_POLICY_DEFAULT_CMP0077 NEW)

# Only what a still or a frame of a LEGO model needs: no USD/Hydra, OSL, volumes, subdivision
# or GUI. Embree (CPU BVH), OpenImageDenoise and the GPU devices stay.
set(WITH_CYCLES_HYDRA_RENDER_DELEGATE OFF)
set(WITH_CYCLES_USD OFF)
set(WITH_CYCLES_ALEMBIC OFF)
set(WITH_CYCLES_OSL OFF)
set(WITH_CYCLES_OPENVDB OFF)
set(WITH_CYCLES_NANOVDB OFF)
set(WITH_CYCLES_OPENSUBDIV OFF)
set(WITH_CYCLES_STANDALONE_GUI OFF)
set(WITH_CYCLES_LOGGING OFF)
set(WITH_CYCLES_PUGIXML ON)
set(WITH_CYCLES_EMBREE ON)
set(WITH_CYCLES_OPENIMAGEDENOISE ON)
set(WITH_GTESTS OFF)
set(WITH_LIBS_PRECOMPILED ON)

# GPUs: CUDA and HIP load their drivers at run time. Their kernels are built here with
# KB_CUDA_BINARIES / KB_HIP_BINARIES (CI, with the CUDA toolkit and the HIP SDK); without them the
# devices are there but have no kernels. OptiX stays out: its SDK may not be shipped. Metal
# compiles its kernels on the first render.
option(KB_WITH_CUDA "Nvidia GPUs (CUDA)" ON)
option(KB_WITH_HIP "AMD GPUs (HIP)" ON)
option(KB_CUDA_BINARIES "Build the CUDA kernels (needs the CUDA toolkit, 12.x)" OFF)
option(KB_HIP_BINARIES "Build the HIP kernels (needs the HIP SDK, 6.0 or newer)" OFF)
if(APPLE)
  set(KB_WITH_CUDA OFF)
  set(KB_WITH_HIP OFF)
endif()
set(WITH_CYCLES_DEVICE_CUDA ${KB_WITH_CUDA})
set(WITH_CYCLES_DEVICE_HIP ${KB_WITH_HIP})
set(WITH_CYCLES_DEVICE_OPTIX OFF)
set(WITH_CYCLES_DEVICE_ONEAPI OFF)
set(WITH_CYCLES_DEVICE_HIPRT OFF)
set(WITH_CUDA_DYNLOAD ON)
set(WITH_HIP_DYNLOAD ON)
set(WITH_CYCLES_CUDA_BINARIES OFF)
set(WITH_CYCLES_HIP_BINARIES OFF)
if(KB_CUDA_BINARIES AND KB_WITH_CUDA)
  set(WITH_CYCLES_CUDA_BINARIES ON)
  # Blender's own list (Cycles' default still names cards CUDA 12 cannot build for). compute_75
  # is PTX, which the driver compiles for cards newer than the list.
  set(CYCLES_CUDA_BINARIES_ARCH sm_50 sm_52 sm_60 sm_70 sm_75 sm_86 sm_120 compute_75 CACHE STRING "" FORCE)
endif()
if(KB_HIP_BINARIES AND KB_WITH_HIP)
  set(WITH_CYCLES_HIP_BINARIES ON)
endif()
if(APPLE)
  set(WITH_CYCLES_DEVICE_METAL ON)
endif()

# Cycles makes bf::dependencies::* aliases of imported targets; they must be visible here.
set(CMAKE_FIND_PACKAGE_TARGETS_GLOBAL ON)
# Keep Cycles from moving the install prefix into its own tree.
set(CMAKE_INSTALL_PREFIX_INITIALIZED_TO_DEFAULT FALSE)

add_subdirectory("${CYCLES_DIR}" "${CMAKE_BINARY_DIR}/cycles")

# Cycles sets include paths, definitions and libraries per directory: take exactly what its own
# standalone program (src/app) is built with.
set(_app "${CYCLES_DIR}/src/app")
get_directory_property(_inc DIRECTORY "${_app}" INCLUDE_DIRECTORIES)
get_directory_property(_defs DIRECTORY "${_app}" COMPILE_DEFINITIONS)
get_directory_property(_libs DIRECTORY "${_app}" DEFINITION LIB)
get_directory_property(_sse42 DIRECTORY "${CYCLES_DIR}/src" DEFINITION CYCLES_SSE42_FLAGS)
get_directory_property(_has_sse42 DIRECTORY "${CYCLES_DIR}/src" DEFINITION CXX_HAS_SSE42)

add_executable(kinebrick-render src/main.cpp src/glb.cpp src/tonemap.cpp)
set_target_properties(kinebrick-render PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON)
target_include_directories(kinebrick-render SYSTEM PRIVATE "${CYCLES_DIR}/src" ${_inc} third_party)
target_compile_definitions(kinebrick-render PRIVATE ${_defs})
# Cycles' public headers need its dependencies' headers (Embree, OpenImageIO, TBB, ...), which
# hang on its targets' bf::dependencies::* interfaces rather than on the directory.
get_target_property(_util_deps cycles_util INTERFACE_LINK_LIBRARIES)
foreach(_dep IN LISTS _util_deps)
  if(_dep MATCHES "^bf::dependencies::" AND TARGET ${_dep})
    target_include_directories(kinebrick-render SYSTEM PRIVATE "$<TARGET_PROPERTY:${_dep},INTERFACE_INCLUDE_DIRECTORIES>")
    target_compile_definitions(kinebrick-render PRIVATE "$<TARGET_PROPERTY:${_dep},INTERFACE_COMPILE_DEFINITIONS>")
  endif()
endforeach()
# Its headers pick SIMD code by these flags; ours must match.
if(_has_sse42 AND _sse42)
  separate_arguments(_sse42 NATIVE_COMMAND "${_sse42}")
  target_compile_options(kinebrick-render PRIVATE ${_sse42})
endif()
# The Cycles static libraries, in the order its own program links them.
target_link_libraries(kinebrick-render PRIVATE ${_libs})
if(MSVC)
  target_compile_options(kinebrick-render PRIVATE /W3 /wd4244 /wd4267)
endif()
# Installed, it finds the shared libraries beside itself (Cycles installs some under lib/).
if(APPLE)
  set_target_properties(kinebrick-render PROPERTIES INSTALL_RPATH "@loader_path;@loader_path/lib")
elseif(UNIX)
  set_target_properties(kinebrick-render PROPERTIES INSTALL_RPATH "$ORIGIN;$ORIGIN/lib")
endif()

# Installed: the program, the shared libraries Cycles depends on and its kernel sources and
# binaries (Cycles' own install rules: beside the program on Windows, in lib/ elsewhere; source/),
# the lighting and the licences, all into one folder that ships as `render/` beside the app.
install(TARGETS kinebrick-render RUNTIME DESTINATION .)
install(DIRECTORY hdri DESTINATION .)
install(FILES README.md DESTINATION .)
# The libraries' copyright notices and licence texts, as Blender ships them (fetch.py).
if(EXISTS "${CYCLES_DIR}/licenses/release/license/license.md")
  install(DIRECTORY "${CYCLES_DIR}/licenses/release/license/" DESTINATION licenses)
else()
  message(WARNING "No licences in ${CYCLES_DIR}/licenses: run tools/cycles/fetch.py again")
endif()
# Cycles' install rules (run before these: CMP0082) bring things this program does not use: its own
# standalone program, debug builds of libraries, and the oneAPI runtime's device adapters (oneAPI
# is off; Embree links the SYCL library itself, which stays).
install(CODE [[
  file(GLOB_RECURSE _unused LIST_DIRECTORIES false
    "${CMAKE_INSTALL_PREFIX}/cycles" "${CMAKE_INSTALL_PREFIX}/cycles.exe"
    "${CMAKE_INSTALL_PREFIX}/*OpenColorIO_d_*" "${CMAKE_INSTALL_PREFIX}/*openjph.*d.dll"
    "${CMAKE_INSTALL_PREFIX}/*ur_adapter_*" "${CMAKE_INSTALL_PREFIX}/*OpenImageDenoise_device_sycl*")
  if(_unused)
    file(REMOVE ${_unused})
  endif()
]])
