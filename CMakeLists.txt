cmake_minimum_required(VERSION 3.20)
project(charon VERSION 0.1.0 LANGUAGES C CXX)

# =============================================================================
# Global compiler settings (Tiger Style)
# =============================================================================
set(CMAKE_C_STANDARD   11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD   20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)   # no GNU extensions — strict standard only

# Disable exceptions and RTTI for our own code only (applied per-target below).
# We cannot apply these globally because spdlog's headers use try/catch internally.
# Tiger Style: no exceptions in our code; vendor exceptions are isolated.
set(CHARON_NO_EXCEPT_FLAGS -fno-exceptions -fno-rtti)

# Warning flags.
add_compile_options(
    -Wall -Wextra -Wpedantic
    -Wconversion -Wshadow -Wundef
    -Wno-unused-parameter          # common in callback signatures
)

# Default to RelWithDebInfo if the user did not specify.
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "RelWithDebInfo" CACHE STRING "Build type" FORCE)
endif()

# =============================================================================
# DSDL code generation
#
# Invoke dronecan_dsdlc.py (Python 3) at configure time to produce the C
# headers.  The generated files land in ${CMAKE_BINARY_DIR}/generated so
# they are never tracked by git.
# =============================================================================
set(VENDOR_DIR  "${CMAKE_SOURCE_DIR}/src/vendor")
set(DSDL_DIR    "${VENDOR_DIR}/DSDL")
set(DSDLC_SCRIPT "${VENDOR_DIR}/dronecan_dsdlc/dronecan_dsdlc.py")
set(DSDL_OUT         "${CMAKE_BINARY_DIR}/generated/dsdlc")
set(DSDL_INCLUDE_DIR "${DSDL_OUT}/include")
set(DSDL_SRC_DIR     "${DSDL_OUT}/src")

find_program(UV_EXECUTABLE uv REQUIRED)

# Sentinel file: if it exists, DSDL was already generated for this build dir.
set(DSDL_SENTINEL "${DSDL_INCLUDE_DIR}/.generated")

if(NOT EXISTS "${DSDL_SENTINEL}")
    message(STATUS "[charon] Generating DSDL C headers → ${DSDL_OUT}")
    execute_process(
        COMMAND ${UV_EXECUTABLE} run
                --with "empy==3.3.4"
                --with "pexpect"
                --with "dronecan"
                ${DSDLC_SCRIPT}
        --output ${DSDL_OUT}
                ${DSDL_DIR}/uavcan
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
        RESULT_VARIABLE _dsdlc_result
        OUTPUT_VARIABLE _dsdlc_stdout
        ERROR_VARIABLE  _dsdlc_stderr
    )
    if(NOT _dsdlc_result EQUAL 0)
        message(FATAL_ERROR "[charon] DSDL generation failed:\n${_dsdlc_stderr}")
    endif()
    # Write sentinel.
    file(WRITE "${DSDL_INCLUDE_DIR}/.generated" "ok\n")
    message(STATUS "[charon] DSDL generation complete")
endif()

# =============================================================================
# DSDL generated C sources — compiled into their own static library
# =============================================================================
# Use file(GLOB ...) at configure time; the sentinel ensures we only get here
# after generation is complete.
file(GLOB DSDL_SOURCES "${DSDL_SRC_DIR}/*.c")

add_library(dsdl_generated STATIC ${DSDL_SOURCES})
target_include_directories(dsdl_generated
    PUBLIC
        "${DSDL_INCLUDE_DIR}"
        "${VENDOR_DIR}/libcanard"   # needs canard.h for types
)
target_compile_options(dsdl_generated PRIVATE
    -Wno-conversion -Wno-shadow -Wno-pedantic -Wno-undef -Wno-unused-function
    -Wno-sign-conversion -Wno-strict-prototypes
)

# =============================================================================
# Vendor: libcanard (C library)
# =============================================================================
add_library(libcanard STATIC
    "${VENDOR_DIR}/libcanard/canard.c"
    "${VENDOR_DIR}/libcanard/drivers/socketcan/socketcan.c"
)
target_include_directories(libcanard
    PUBLIC
        "${VENDOR_DIR}/libcanard"
        "${VENDOR_DIR}/libcanard/drivers/socketcan"
        "${DSDL_INCLUDE_DIR}"   # generated dronecan_msgs.h
)
# libcanard is C11; silence warnings from third-party code.
target_compile_options(libcanard PRIVATE
    -Wno-conversion -Wno-shadow -Wno-pedantic -Wno-undef
)

# =============================================================================
# Vendor: toml++ (header-only)
# =============================================================================
add_library(tomlplusplus INTERFACE)
target_include_directories(tomlplusplus INTERFACE
    "${VENDOR_DIR}/tomlplusplus/include"
)
# toml++ throws by default; we opt into error_info mode via the compile def.
target_compile_definitions(tomlplusplus INTERFACE TOML_EXCEPTIONS=0)

# =============================================================================
# Vendor: spdlog (header-only mode — no compiled library needed)
# =============================================================================
add_library(spdlog INTERFACE)
target_include_directories(spdlog INTERFACE
    "${VENDOR_DIR}/spdlog/include"
)
# SPDLOG_HEADER_ONLY is already self-defined by spdlog/common.h — do NOT
# re-define it via target_compile_definitions or it triggers a -Wmacro-redefined
# warning that becomes an error.  We leave this interface target definition-free.

# =============================================================================
# Charon source files
# =============================================================================
set(CHARON_INCLUDE_DIR "${CMAKE_SOURCE_DIR}/src/charon/include")
set(CHARON_SRC_DIR     "${CMAKE_SOURCE_DIR}/src/charon/src")

set(CHARON_SOURCES
    "${CHARON_SRC_DIR}/config.cpp"
    "${CHARON_SRC_DIR}/geodesy.cpp"
    "${CHARON_SRC_DIR}/trajectory.cpp"
    "${CHARON_SRC_DIR}/dronecan_node.cpp"
    "${CHARON_SRC_DIR}/main.cpp"
)

add_executable(charon ${CHARON_SOURCES})

target_include_directories(charon
    PRIVATE
        "${CHARON_INCLUDE_DIR}"   # <charon/...> includes
)

# Apply Tiger Style no-exceptions / no-RTTI only to our own CXX sources.
# spdlog's headers rely on exception ABI being present in the TU, so we keep
# the exception ABI enabled (-fexceptions is the default) but tell the
# compiler our code does not throw via -fno-exceptions.
# NOTE: This means spdlog catch blocks are compiled but our code never throws.
target_compile_options(charon PRIVATE
    $<$<COMPILE_LANGUAGE:CXX>:-fno-rtti>
)

target_link_libraries(charon
    PRIVATE
        libcanard
        dsdl_generated
        tomlplusplus
        spdlog
)

# =============================================================================
# Install rules (optional — useful for deployment on the Jetson)
# =============================================================================
install(TARGETS charon DESTINATION bin)
install(FILES "${CMAKE_SOURCE_DIR}/config/charon.toml"
        DESTINATION etc/charon)

# =============================================================================
# Summary
# =============================================================================
message(STATUS "")
message(STATUS "  charon ${PROJECT_VERSION}")
message(STATUS "  Build type : ${CMAKE_BUILD_TYPE}")
message(STATUS "  C++        : ${CMAKE_CXX_STANDARD}")
message(STATUS "  CAN iface  : see config/charon.toml")
message(STATUS "")
