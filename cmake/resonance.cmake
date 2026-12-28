# LabSoundResonance: Resonance Audio's binaural renderer as an AudioNode
# (LabSound/resonance/ResonanceAudioNode.h).
#
# Needs a LabSound target. Projects that build LabSound's sources themselves can
# include this file and call labsound_add_resonance() too.
#
# Eigen 3.4 (headers only) is fetched. To use a local copy, configure with
#   -DLABSOUND_EIGEN_DIR=/path/to/eigen

include(FetchContent)

get_filename_component(_labsound_root "${CMAKE_CURRENT_LIST_DIR}/.." ABSOLUTE)
set(LABSOUND_RESONANCE_ROOT "${_labsound_root}" CACHE INTERNAL "")

function(labsound_add_resonance)
    if(TARGET LabSoundResonance)
        return()
    endif()
    set(root "${LABSOUND_RESONANCE_ROOT}")
    set(ra "${root}/third_party/resonance-audio")
    set(pffft "${root}/third_party/pffft")

    set(eigen "${LABSOUND_EIGEN_DIR}")
    if(NOT eigen)
        if(CMAKE_VERSION VERSION_LESS 3.18)
            message(FATAL_ERROR "Set LABSOUND_EIGEN_DIR, or use CMake 3.18 or later to fetch Eigen")
        endif()
        if(POLICY CMP0135)
            cmake_policy(SET CMP0135 NEW)
        endif()
        # Only the headers: SOURCE_SUBDIR has no CMakeLists.txt
        FetchContent_Declare(labsound_eigen
            URL https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.tar.gz
            URL_HASH SHA256=8586084f71f9bde545ee7fa6d00288b264a2b7ac3607b974e54d13e7162c1c72
            SOURCE_SUBDIR headers-only)
        FetchContent_MakeAvailable(labsound_eigen)
        set(eigen "${labsound_eigen_SOURCE_DIR}")
    endif()

    file(GLOB_RECURSE ra_src "${ra}/*.cc" "${ra}/*.h")
    add_library(LabSoundResonance STATIC
        "${root}/include/LabSound/resonance/ResonanceAudioNode.h"
        "${root}/src/resonance/ResonanceAudioNode.cpp"
        ${ra_src}
        "${pffft}/pffft.c" "${pffft}/pffft.h" "${pffft}/fftpack.c" "${pffft}/fftpack.h")
    set_target_properties(LabSoundResonance PROPERTIES
        CXX_STANDARD 17
        CXX_STANDARD_REQUIRED ON
        POSITION_INDEPENDENT_CODE ON)
    target_link_libraries(LabSoundResonance PUBLIC LabSound)
    target_include_directories(LabSoundResonance PUBLIC "$<BUILD_INTERFACE:${root}/include>")
    target_include_directories(LabSoundResonance SYSTEM PRIVATE
        "${ra}" "${ra}/resonance_audio" "${pffft}" "${eigen}")
    target_compile_definitions(LabSoundResonance PRIVATE EIGEN_MPL2_ONLY _USE_MATH_DEFINES NOMINMAX)
endfunction()
