# Kirchhoff's own libngspice, for the NATIVE build (ABT #3011) AND the WASM (emscripten) build (ABT #3014).
#
# Kirchhoff does not use whatever libngspice the system has (Debian ships 42, which accepts
# non-converged device states: ngspice's niconv.c ignored the device convergence tests before 47).
# It builds the ngspice release below from its tarball with KLU and XSPICE (XSPICE carries the `rshunt`
# option the real-fidelity decks set), applies the patches in patches/ngspice/ in name order, and every
# target links THIS library (native: a shared library with an RPATH to it).
# The WASM build compiles the SAME tarball with the SAME patches through emconfigure/emmake, plus the
# patches in patches/ngspice-wasm/ (WASM-only build changes), into a WebAssembly object that libKirchhoff
# (kirchhoff.js) links statically. There is no fallback in either build: if the download, a patch, the build
# or the post-install check fails, the Kirchhoff build fails.
#
# Inputs (cache): KH_NGSPICE_URL (default: the SourceForge release; a file:// URL to a local copy of
# the SAME tarball is fine, the SHA-256 below is checked either way).
# Output: the imported target `kh_ngspice`, the variable KH_NGSPICE_LIBRARY (its file) and
# KH_NGSPICE_LIBRARY_FILE (the real file behind the libngspice.so.0 SONAME link).

include(ExternalProject)
if (CMAKE_VERSION VERSION_LESS 3.24)
    message(FATAL_ERROR "the bundled ngspice needs CMake >= 3.24 (ExternalProject DOWNLOAD_EXTRACT_TIMESTAMP); "
                        "this is CMake ${CMAKE_VERSION}")
endif()

set(KH_NGSPICE_VERSION "47")
# ngspice-47.tar.gz as published on SourceForge (sha1 87a09c69ddc98247654d67e6c10b4096503ad195 and
# md5 ae9626cb4631ce90241a400aef42bf40 there, both checked when this hash was taken).
set(KH_NGSPICE_SHA256 "894e649651f1838a14095e5a5439e7d3aa63e87ede14d283173fda4fcdef675f")
set(KH_NGSPICE_URL
    "https://downloads.sourceforge.net/project/ngspice/ng-spice-rework/${KH_NGSPICE_VERSION}/ngspice-${KH_NGSPICE_VERSION}.tar.gz"
    CACHE STRING "ngspice ${KH_NGSPICE_VERSION} release tarball (URL or file://); its SHA-256 is verified")

file(GLOB KH_NGSPICE_PATCHES "${CMAKE_CURRENT_SOURCE_DIR}/patches/ngspice/*.patch")
list(SORT KH_NGSPICE_PATCHES)
if (EMSCRIPTEN OR WIN32)
    # WASM and Windows: build the XSPICE simulator core but not the code-model libraries (icm, built by running the
    # host tool cmpp, which emscripten compiles to JavaScript) nor the Verilog/VHDL co-simulation shims. Both
    # are dlopen()ed plug-ins, which a statically linked WebAssembly module cannot load; Kirchhoff decks use no
    # XSPICE A-devices (TasAssembler refuses them). On Windows they would be DLLs of their own that nothing loads
    # (the runner calls ngSpice_nospinit).
    file(GLOB KH_NGSPICE_WASM_PATCHES "${CMAKE_CURRENT_SOURCE_DIR}/patches/ngspice-wasm/*.patch")
    list(SORT KH_NGSPICE_WASM_PATCHES)
    if (NOT KH_NGSPICE_WASM_PATCHES)
        message(FATAL_ERROR "patches/ngspice-wasm/ holds no *.patch: the WASM ngspice cannot be built without them")
    endif()
    list(APPEND KH_NGSPICE_PATCHES ${KH_NGSPICE_WASM_PATCHES})
endif()
# configure's feature switches (the install prefix is added below). --without-fftw3 (ABT #3015): ngspice's
# configure links fftw3 whenever the host has it, so the library would NEED the host's libfftw3.so.3 and two build
# hosts would build different libraries; ngspice's own FFT code is used instead, on every host and in WASM.
set(_kh_ng_feature_args --with-ngshared --disable-debug --enable-klu --enable-xspice
                        --disable-cider --disable-openmp --with-readline=no --without-fftw3)
# A changed patch or configure switch must rebuild ngspice: the patches' content and the switches key the build
# directory, and editing a patch re-runs CMake configure.
set(_kh_ng_key "${KH_NGSPICE_VERSION};${_kh_ng_feature_args}")
if (EMSCRIPTEN)
    string(APPEND _kh_ng_key "wasm")
elseif (WIN32)
    set(_kh_ng_win_script "${CMAKE_CURRENT_LIST_DIR}/build_ngspice_windows.sh")
    file(SHA256 "${_kh_ng_win_script}" _h)
    string(APPEND _kh_ng_key "windows${_h}")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_kh_ng_win_script}")
endif()
foreach(_p IN LISTS KH_NGSPICE_PATCHES)
    file(SHA256 "${_p}" _h)
    string(APPEND _kh_ng_key "${_h}")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_p}")
endforeach()
string(SHA256 _kh_ng_key "${_kh_ng_key}")
string(SUBSTRING "${_kh_ng_key}" 0 12 _kh_ng_key)

set(KH_NGSPICE_PREFIX "${CMAKE_BINARY_DIR}/_deps/ngspice-${KH_NGSPICE_VERSION}-${_kh_ng_key}")
set(KH_NGSPICE_INSTALL_DIR "${KH_NGSPICE_PREFIX}/install")
# The file libtool installs for ngspice 47 (libngspice.so -> libngspice.so.0 -> this file). The native install
# rule (CMakeLists.txt, ABT #3015) ships it under its SONAME libngspice.so.0.
set(KH_NGSPICE_LIBRARY_FILE "${KH_NGSPICE_INSTALL_DIR}/lib/libngspice.so.0.0.16")
if (EMSCRIPTEN)
    # libtool under emconfigure installs the --with-ngshared library as a relocatable WebAssembly object
    # under the shared-library name; it is linked statically into kirchhoff.js.
    set(KH_NGSPICE_LIBRARY "${KH_NGSPICE_LIBRARY_FILE}")
elseif (WIN32)
    # MinGW builds the DLL; its plain C API is called from MSVC through an import library that MSVC's own lib.exe
    # makes from the DLL's export list.
    set(KH_NGSPICE_LIBRARY_FILE "${KH_NGSPICE_INSTALL_DIR}/bin/libngspice-0.dll")
    set(KH_NGSPICE_LIBRARY "${KH_NGSPICE_LIBRARY_FILE}")
    set(KH_NGSPICE_IMPORT_LIBRARY "${KH_NGSPICE_INSTALL_DIR}/lib/ngspice.lib")
else()
    set(KH_NGSPICE_LIBRARY "${KH_NGSPICE_INSTALL_DIR}/lib/libngspice.so")
endif()

if (WIN32)
    if (NOT MSVC)
        message(FATAL_ERROR "Kirchhoff on Windows is built with MSVC (the bundled ngspice itself with MSYS2's MinGW-w64)")
    endif()
    set(KH_MSYS2_ROOT "C:/msys64" CACHE PATH "MSYS2 with the packages make, patch and mingw-w64-x86_64-gcc")
    set(_kh_ng_bash "${KH_MSYS2_ROOT}/usr/bin/bash.exe")
    set(_kh_ng_patch "${KH_MSYS2_ROOT}/usr/bin/patch.exe")
    foreach(_tool "${_kh_ng_bash}" "${_kh_ng_patch}" "${KH_MSYS2_ROOT}/usr/bin/make.exe" "${KH_MSYS2_ROOT}/mingw64/bin/gcc.exe")
        if (NOT EXISTS "${_tool}")
            message(FATAL_ERROR "the bundled ngspice needs MSYS2: ${_tool} does not exist. Install MSYS2, run "
                                "'pacman -S --needed make patch mingw-w64-x86_64-gcc' in it, and pass -DKH_MSYS2_ROOT=<its folder> "
                                "if it is not in C:/msys64.")
        endif()
    endforeach()
else()
    set(_kh_ng_patch patch)
endif()
set(_kh_ng_patch_cmd "")
foreach(_p IN LISTS KH_NGSPICE_PATCHES)
    list(APPEND _kh_ng_patch_cmd COMMAND "${_kh_ng_patch}" -p1 --forward --fuzz=0 -i "${_p}")
endforeach()
if (_kh_ng_patch_cmd)
    list(REMOVE_AT _kh_ng_patch_cmd 0)   # ExternalProject wants the first command without the COMMAND keyword
else()
    message(FATAL_ERROR "patches/ngspice/ holds no *.patch: the bundled ngspice is built WITH Kirchhoff's patches")
endif()

# Under the Makefiles generator $(MAKE) joins the parent make's jobserver (make -jN caps the total).
if (CMAKE_GENERATOR MATCHES "Make")
    set(_kh_ng_make "$(MAKE)")
else()
    set(KH_NGSPICE_JOBS "3" CACHE STRING "make -j for the bundled ngspice build (non-Makefile generators)")
    set(_kh_ng_make make -j${KH_NGSPICE_JOBS})
endif()

set(_kh_ng_configure_args ${_kh_ng_feature_args} --prefix=${KH_NGSPICE_INSTALL_DIR})
if (EMSCRIPTEN)
    # The flags match the Kirchhoff WASM targets (CMakeLists.txt: -fwasm-exceptions, wasm longjmp).
    set(_kh_ng_wasm_flags "-O2 -fwasm-exceptions -sSUPPORT_LONGJMP=wasm")
    set(_kh_ng_configure ${EMSCRIPTEN_ROOT_PATH}/emconfigure <SOURCE_DIR>/configure ${_kh_ng_configure_args}
                         "CFLAGS=${_kh_ng_wasm_flags}" "CXXFLAGS=${_kh_ng_wasm_flags}"
                         "LDFLAGS=-fwasm-exceptions -sSUPPORT_LONGJMP=wasm")
    set(_kh_ng_emcc_env "")
    if (EMSCRIPTEN_VERSION VERSION_GREATER_EQUAL 4.0.21)
        # -shared makes a relocatable object, as before 6.0.0, and not a side module, which the single-file engine cannot
        # load. Through the environment: libtool drops the flag from the library's link line.
        set(_kh_ng_emcc_env ${CMAKE_COMMAND} -E env "EMCC_CFLAGS=-sFAKE_DYLIBS")
    endif()
    set(_kh_ng_make ${_kh_ng_emcc_env} ${EMSCRIPTEN_ROOT_PATH}/emmake ${_kh_ng_make})
else()
    set(_kh_ng_configure <SOURCE_DIR>/configure ${_kh_ng_configure_args})
endif()
set(_kh_ng_build ${_kh_ng_make})
set(_kh_ng_install ${_kh_ng_make} install)
set(_kh_ng_byproducts "${KH_NGSPICE_LIBRARY}")
if (WIN32)
    # One script configures, builds and installs, in a MINGW64 login shell (MSYS2's PATH, no Windows PATH).
    set(_kh_ng_configure ${CMAKE_COMMAND} -E true)   # not empty: an unset command means CMake's own default
    set(_kh_ng_build ${CMAKE_COMMAND} -E env MSYSTEM=MINGW64 CHERE_INVOKING=1 MSYS2_PATH_TYPE=strict
                     "${_kh_ng_bash}" -l "${_kh_ng_win_script}" <SOURCE_DIR> <BINARY_DIR> ${KH_NGSPICE_INSTALL_DIR}
                     ${KH_NGSPICE_JOBS} ${_kh_ng_feature_args})
    set(_kh_ng_install "${CMAKE_AR}" /nologo /machine:x64 /name:libngspice-0.dll "/def:<BINARY_DIR>/src/ngspice.def"
                       "/out:${KH_NGSPICE_IMPORT_LIBRARY}")
    list(APPEND _kh_ng_byproducts "${KH_NGSPICE_IMPORT_LIBRARY}")
endif()

ExternalProject_Add(ngspice_bundled
    URL "${KH_NGSPICE_URL}"
    URL_HASH SHA256=${KH_NGSPICE_SHA256}
    # Keep the tarball's file times. With extraction-time stamps configure.ac can come out newer than
    # aclocal.m4/configure/Makefile.in, and make then re-runs aclocal/autoconf/automake with whatever autotools
    # the host has. With the release's own times the shipped, generated configure and Makefile.in are used
    # as they are and the build needs no autotools. A changed patch still gets a new build directory
    # (_kh_ng_key below), so the old stamps cannot hide a rebuild.
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    PREFIX "${KH_NGSPICE_PREFIX}"
    PATCH_COMMAND ${_kh_ng_patch_cmd}
    CONFIGURE_COMMAND ${_kh_ng_configure}
    BUILD_COMMAND ${_kh_ng_build}
    INSTALL_COMMAND ${_kh_ng_install}
    BUILD_BYPRODUCTS ${_kh_ng_byproducts})

# The configure result must really carry KLU, XSPICE and the shared-library API and no fftw3, and the library must be
# installed where the targets link it; otherwise stop here.
ExternalProject_Add_Step(ngspice_bundled verify
    DEPENDEES install
    COMMAND ${CMAKE_COMMAND} -DCONFIG_H=<BINARY_DIR>/src/include/ngspice/config.h
            -DLIBRARY=${KH_NGSPICE_LIBRARY} -P "${CMAKE_CURRENT_LIST_DIR}/VerifyBundledNgspice.cmake")

file(MAKE_DIRECTORY "${KH_NGSPICE_INSTALL_DIR}/include")
if (EMSCRIPTEN)
    add_library(kh_ngspice STATIC IMPORTED GLOBAL)
    set_target_properties(kh_ngspice PROPERTIES
        IMPORTED_LOCATION "${KH_NGSPICE_LIBRARY}"
        INTERFACE_INCLUDE_DIRECTORIES "${KH_NGSPICE_INSTALL_DIR}/include")
elseif (WIN32)
    add_library(kh_ngspice SHARED IMPORTED GLOBAL)
    set_target_properties(kh_ngspice PROPERTIES
        IMPORTED_LOCATION "${KH_NGSPICE_LIBRARY}"
        IMPORTED_IMPLIB "${KH_NGSPICE_IMPORT_LIBRARY}"
        INTERFACE_INCLUDE_DIRECTORIES "${KH_NGSPICE_INSTALL_DIR}/include")
else()
    add_library(kh_ngspice SHARED IMPORTED GLOBAL)
    set_target_properties(kh_ngspice PROPERTIES
        IMPORTED_LOCATION "${KH_NGSPICE_LIBRARY}"
        IMPORTED_SONAME "libngspice.so.0"
        INTERFACE_INCLUDE_DIRECTORIES "${KH_NGSPICE_INSTALL_DIR}/include")
endif()
add_dependencies(kh_ngspice ngspice_bundled)
if (EMSCRIPTEN)
    message(STATUS "Kirchhoff: bundled ngspice ${KH_NGSPICE_VERSION} (WASM, KLU + XSPICE core) -> ${KH_NGSPICE_LIBRARY}")
else()
    message(STATUS "Kirchhoff: bundled ngspice ${KH_NGSPICE_VERSION} (KLU + XSPICE) -> ${KH_NGSPICE_LIBRARY}")
endif()
