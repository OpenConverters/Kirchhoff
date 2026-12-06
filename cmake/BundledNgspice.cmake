# Kirchhoff's own libngspice for the NATIVE build (ABT #3011).
#
# Kirchhoff does not use whatever libngspice the system has (Debian ships 42, which accepts
# non-converged device states: ngspice's niconv.c ignored the device convergence tests before 47).
# It builds the ngspice release below from its tarball, as a shared library with KLU and XSPICE
# (XSPICE carries the `rshunt` option the real-fidelity decks set), applies the patches in
# patches/ngspice/ in name order, and every native target links THIS library with an RPATH to it.
# There is no fallback: if the download, a patch, the build or the post-install check fails, the
# Kirchhoff build fails.
#
# Inputs (cache): KH_NGSPICE_URL (default: the SourceForge release; a file:// URL to a local copy of
# the SAME tarball is fine, the SHA-256 below is checked either way).
# Output: the imported target `kh_ngspice` and the variable KH_NGSPICE_LIBRARY (its file).

include(ExternalProject)
if (POLICY CMP0135)
    cmake_policy(SET CMP0135 NEW)   # extracted files get the extraction time (rebuilds stay correct)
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
# A changed patch must rebuild ngspice: the patches' content keys the build directory, and editing one
# re-runs CMake configure.
set(_kh_ng_key "${KH_NGSPICE_VERSION}")
foreach(_p IN LISTS KH_NGSPICE_PATCHES)
    file(SHA256 "${_p}" _h)
    string(APPEND _kh_ng_key "${_h}")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_p}")
endforeach()
string(SHA256 _kh_ng_key "${_kh_ng_key}")
string(SUBSTRING "${_kh_ng_key}" 0 12 _kh_ng_key)

set(KH_NGSPICE_PREFIX "${CMAKE_BINARY_DIR}/_deps/ngspice-${KH_NGSPICE_VERSION}-${_kh_ng_key}")
set(KH_NGSPICE_INSTALL_DIR "${KH_NGSPICE_PREFIX}/install")
set(KH_NGSPICE_LIBRARY "${KH_NGSPICE_INSTALL_DIR}/lib/libngspice.so")

set(_kh_ng_patch_cmd "")
foreach(_p IN LISTS KH_NGSPICE_PATCHES)
    list(APPEND _kh_ng_patch_cmd COMMAND patch -p1 --forward --fuzz=0 -i "${_p}")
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

ExternalProject_Add(ngspice_bundled
    URL "${KH_NGSPICE_URL}"
    URL_HASH SHA256=${KH_NGSPICE_SHA256}
    PREFIX "${KH_NGSPICE_PREFIX}"
    PATCH_COMMAND ${_kh_ng_patch_cmd}
    CONFIGURE_COMMAND <SOURCE_DIR>/configure --with-ngshared --disable-debug --enable-klu --enable-xspice
                      --disable-cider --disable-openmp --with-readline=no --prefix=${KH_NGSPICE_INSTALL_DIR}
    BUILD_COMMAND ${_kh_ng_make}
    INSTALL_COMMAND ${_kh_ng_make} install
    BUILD_BYPRODUCTS "${KH_NGSPICE_LIBRARY}")

# The configure result must really carry KLU, XSPICE and the shared-library API, and the library must be
# installed where the targets link it; otherwise stop here.
ExternalProject_Add_Step(ngspice_bundled verify
    DEPENDEES install
    COMMAND ${CMAKE_COMMAND} -DCONFIG_H=<BINARY_DIR>/src/include/ngspice/config.h
            -DLIBRARY=${KH_NGSPICE_LIBRARY} -P "${CMAKE_CURRENT_LIST_DIR}/VerifyBundledNgspice.cmake")

file(MAKE_DIRECTORY "${KH_NGSPICE_INSTALL_DIR}/include")
add_library(kh_ngspice SHARED IMPORTED GLOBAL)
set_target_properties(kh_ngspice PROPERTIES
    IMPORTED_LOCATION "${KH_NGSPICE_LIBRARY}"
    IMPORTED_SONAME "libngspice.so.0"
    INTERFACE_INCLUDE_DIRECTORIES "${KH_NGSPICE_INSTALL_DIR}/include")
add_dependencies(kh_ngspice ngspice_bundled)
message(STATUS "Kirchhoff: bundled ngspice ${KH_NGSPICE_VERSION} (KLU + XSPICE) -> ${KH_NGSPICE_LIBRARY}")
