cmake_minimum_required(VERSION 3.24)

# VOYAGE - a journey through a rotating black hole, written entirely in C++.
#
#   VOYAGE_CUDA=ON   the very same .cpp/.hpp sources are compiled for the GPU by nvcc
#   VOYAGE_CUDA=OFF  ... and for the CPU (std::thread) by any C++20 compiler
option(VOYAGE_CUDA "Compile the C++ render kernels for NVIDIA GPUs" ON)

project(voyage LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(KERNEL_SOURCES
  src/acts/act_kerr.cpp
  src/acts/act_hypersphere.cpp
  src/acts/shore_world.cpp
  src/acts/act_shore.cpp
  src/film/post.cpp
  src/film/bake.cpp
)
set(HOST_SOURCES
  src/main.cpp
  src/film/timeline.cpp
  src/audio/score.cpp
  src/media/image.cpp
  src/media/encoder.cpp
  src/media/window.cpp
)

if(VOYAGE_CUDA)
  enable_language(CUDA)
  set(CMAKE_CUDA_STANDARD 20)
  set(CMAKE_CUDA_STANDARD_REQUIRED ON)
  set(CMAKE_CUDA_ARCHITECTURES native)
  set_source_files_properties(${KERNEL_SOURCES} PROPERTIES LANGUAGE CUDA)
endif()

add_executable(voyage ${KERNEL_SOURCES} ${HOST_SOURCES})
target_include_directories(voyage PRIVATE src)
target_compile_definitions(voyage PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN _USE_MATH_DEFINES _CRT_SECURE_NO_WARNINGS)
if(VOYAGE_CUDA)
  target_compile_definitions(voyage PRIVATE VOYAGE_CUDA=1)
  target_compile_options(voyage PRIVATE
    $<$<COMPILE_LANGUAGE:CUDA>:--use_fast_math -Xcudafe --diag_suppress=20014>)
endif()
if(MSVC)
  target_compile_options(voyage PRIVATE $<$<COMPILE_LANGUAGE:CXX>:/O2 /W3 /fp:fast /utf-8 /EHsc>)
endif()
if(WIN32)
  target_link_libraries(voyage PRIVATE mfplat mfreadwrite mfuuid mf ole32 windowscodecs user32 gdi32 winmm strmiids)
endif()
