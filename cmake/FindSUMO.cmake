# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

# FindSUMO
# --------
# Locates the libsumo C++ headers and library (libsumocpp).
#
# Search order:
#   1. SUMO_ROOT (CMake variable or environment variable)
#   2. SUMO_HOME (environment variable, the standard SUMO convention)
#   3. The installation that owns the `sumo` executable on PATH
#   4. Homebrew's SUMO prefix (`brew --prefix sumo`), if Homebrew is available
#   5. ~/sumo, the conventional source-build location
#   6. System locations searched by CMake by default (/usr, /usr/local, ...)
#
# Because IDEs launched from a desktop session often do not inherit shell
# profile variables, pass -DSUMO_ROOT=/path/to/sumo when automatic discovery fails.
#
# Result variables:
#   SUMO_FOUND, SUMO_INCLUDE_DIRS, SUMO_LIBRARIES, SUMO_ROOT_DIR
# Imported target:
#   SUMO::libsumocpp

set(_sumo_hints)

if(SUMO_ROOT)
    list(APPEND _sumo_hints "${SUMO_ROOT}")
endif()
if(DEFINED ENV{SUMO_ROOT})
    list(APPEND _sumo_hints "$ENV{SUMO_ROOT}")
endif()
if(DEFINED ENV{SUMO_HOME})
    list(APPEND _sumo_hints "$ENV{SUMO_HOME}")
endif()

# Derive the installation root from a `sumo` executable on PATH.
find_program(SUMO_EXECUTABLE NAMES sumo)
if(SUMO_EXECUTABLE)
    get_filename_component(_sumo_exe_real "${SUMO_EXECUTABLE}" REALPATH)
    get_filename_component(_sumo_bin_dir "${_sumo_exe_real}" DIRECTORY)
    get_filename_component(_sumo_prefix "${_sumo_bin_dir}" DIRECTORY)
    list(APPEND _sumo_hints "${_sumo_prefix}" "${_sumo_prefix}/share/sumo")
endif()

# Ask Homebrew where SUMO lives, if Homebrew is installed.
find_program(_sumo_brew NAMES brew)
if(_sumo_brew)
    execute_process(
            COMMAND "${_sumo_brew}" --prefix sumo
            OUTPUT_VARIABLE _sumo_brew_prefix
            OUTPUT_STRIP_TRAILING_WHITESPACE
            ERROR_QUIET
            RESULT_VARIABLE _sumo_brew_result
    )
    if(_sumo_brew_result EQUAL 0 AND EXISTS "${_sumo_brew_prefix}")
        list(APPEND _sumo_hints "${_sumo_brew_prefix}" "${_sumo_brew_prefix}/share/sumo")
    endif()
endif()

# Last resort: the conventional source-build checkout location from SUMO's docs.
if(DEFINED ENV{HOME})
    list(APPEND _sumo_hints "$ENV{HOME}/sumo")
endif()

list(REMOVE_DUPLICATES _sumo_hints)

find_path(SUMO_INCLUDE_DIR
        NAMES libsumo/libsumo.h
        HINTS ${_sumo_hints}
        PATH_SUFFIXES src include include/sumo share/sumo/src
)

find_library(SUMO_LIBRARY
        NAMES sumocpp libsumocpp
        HINTS ${_sumo_hints}
        PATH_SUFFIXES bin lib lib64 share/sumo/bin
)

include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(SUMO
        REQUIRED_VARS SUMO_INCLUDE_DIR SUMO_LIBRARY
        FAIL_MESSAGE "Could not find SUMO (libsumo headers and libsumocpp). Set SUMO_HOME in the environment or pass -DSUMO_ROOT=/path/to/sumo."
)

if(SUMO_FOUND)
    set(SUMO_INCLUDE_DIRS "${SUMO_INCLUDE_DIR}")
    set(SUMO_LIBRARIES "${SUMO_LIBRARY}")
    get_filename_component(SUMO_ROOT_DIR "${SUMO_INCLUDE_DIR}" DIRECTORY)
    message(STATUS "SUMO headers: ${SUMO_INCLUDE_DIR}")
    message(STATUS "SUMO library: ${SUMO_LIBRARY}")

    if(NOT TARGET SUMO::libsumocpp)
        add_library(SUMO::libsumocpp UNKNOWN IMPORTED)
        set_target_properties(SUMO::libsumocpp PROPERTIES
                IMPORTED_LOCATION "${SUMO_LIBRARY}"
                INTERFACE_INCLUDE_DIRECTORIES "${SUMO_INCLUDE_DIR}"
        )
    endif()
endif()

mark_as_advanced(SUMO_INCLUDE_DIR SUMO_LIBRARY SUMO_EXECUTABLE _sumo_brew)
unset(_sumo_hints)
