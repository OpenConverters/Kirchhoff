# Post-install check of the bundled ngspice (run by cmake/BundledNgspice.cmake as `cmake -P`).
# CONFIG_H: the configured ngspice config.h; LIBRARY: the installed libngspice.so.
foreach(_def KLU XSPICE SHARED_MODULE)
    file(STRINGS "${CONFIG_H}" _hit REGEX "^#define ${_def}( |$)")   # KLU is "#define KLU /**/"
    if (NOT _hit)
        message(FATAL_ERROR "bundled ngspice was configured without ${_def} (${CONFIG_H})")
    endif()
endforeach()
if (NOT EXISTS "${LIBRARY}")
    message(FATAL_ERROR "bundled ngspice did not install ${LIBRARY}")
endif()
