# LabSoundResonance: Resonance Audio's binaural renderer as an AudioNode
# (LabSound/resonance/ResonanceAudioNode.h).
#
# Needs a LabSound target. Projects that build LabSound's sources themselves can
# include this file and call labsound_add_resonance() too.
#
# Resonance Audio is fetched from LabSound's fork of it, which adds the binaural
# filters of the Open Binaural Renderer, and Eigen 3.4 (headers only) from its
# repository. To use local copies, configure with
#   -DLABSOUND_RESONANCE_AUDIO_DIR=/path/to/resonance-audio
#   -DLABSOUND_EIGEN_DIR=/path/to/eigen
#
# It also needs third_party/pffft, from https://bitbucket.org/jpommier/pffft at
# 67a4a6a113179ab4ac398298f46fce8dd60498dc.

include(FetchContent)

get_filename_component(_labsound_root "${CMAKE_CURRENT_LIST_DIR}/.." ABSOLUTE)
set(LABSOUND_RESONANCE_ROOT "${_labsound_root}" CACHE INTERNAL "")

function(labsound_add_resonance)
    if(TARGET LabSoundResonance)
        return()
    endif()
    set(root "${LABSOUND_RESONANCE_ROOT}")
    set(pffft "${root}/third_party/pffft")

    set(ra "${LABSOUND_RESONANCE_AUDIO_DIR}")
    if(NOT ra)
        if(CMAKE_VERSION VERSION_LESS 3.18)
            message(FATAL_ERROR "Set LABSOUND_RESONANCE_AUDIO_DIR, or use CMake 3.18 or later to fetch Resonance Audio")
        endif()
        # Only the sources: SOURCE_SUBDIR has no CMakeLists.txt
        FetchContent_Declare(labsound_resonance_audio
            GIT_REPOSITORY https://github.com/olilarkin/resonance-audio.git
            GIT_TAG        274ec1085bc0d4f66ab6f68edf546992ad156c83
            SOURCE_SUBDIR  sources-only)
        FetchContent_MakeAvailable(labsound_resonance_audio)
        set(ra "${labsound_resonance_audio_SOURCE_DIR}")
    endif()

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

    # No tests, geometrical acoustics, Ogg Vorbis recorder or platform plugins
    file(GLOB_RECURSE ra_src "${ra}/resonance_audio/*.cc" "${ra}/platforms/common/*.cc"
        "${ra}/third_party/SADIE_hrtf_database/generated/*.cc"
        "${ra}/third_party/open_binaural_renderer/generated/*.cc")
    list(FILTER ra_src EXCLUDE REGEX "_test\\.cc$|/test_util\\.cc$|/geometrical_acoustics/")
    list(FILTER ra_src EXCLUDE REGEX "/(ogg_vorbis_recorder|vorbis_stream_encoder|task_thread_pool)\\.cc$")
    if(NOT ra_src MATCHES "open_binaural_renderer")
        message(FATAL_ERROR "${ra} is not LabSound's fork of Resonance Audio")
    endif()
    add_library(LabSoundResonance STATIC
        "${root}/include/LabSound/resonance/ResonanceAudioNode.h"
        "${root}/include/LabSound/resonance/ResonanceScene.h"
        "${root}/src/resonance/ResonanceAudioNode.cpp"
        "${root}/src/resonance/ResonanceScene.cpp"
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
