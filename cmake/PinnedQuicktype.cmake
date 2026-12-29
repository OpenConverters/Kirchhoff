# The quicktype that generates RAS.hpp, CAS.hpp, SAS.hpp and MAS.hpp, pinned (Alf, 2026-12-29). A global upgrade to upstream
# 27.0.0 broke every clean build on 2026-12-28: it refuses RAS potentiometer.json.
#
# KH_QUICKTYPE_VERSION is our fork (github.com/AlfVII/quicktype, tag v27.0.0-local.1): upstream 27.0.0 plus required
# properties declared in an allOf under unevaluatedProperties. Its readers refuse an enum value the schema does not list;
# 23.2.6's keep whatever the variable held.
# 23.2.6 is accepted too, because the CI of MKF and PyOpenMagnetics builds Kirchhoff with it (Node 18; the fork needs 20.19).
# Any other version is refused: run the whole Catch2 suite with it, then add it here.
#
# Include before the add_subdirectory of RAS, CAS, SAS and MAS: they find the same cached QUICKTYPE.
set(KH_QUICKTYPE_VERSION "27.0.0-local.1")
set(_kh_quicktype_accepted "${KH_QUICKTYPE_VERSION}" "23.2.6")

find_program(QUICKTYPE quicktype REQUIRED)
if (CMAKE_HOST_WIN32)
    set(_kh_quicktype_cmd cmd /c "${QUICKTYPE}")   # npm's shim is a .cmd beside the name find_program returns
else()
    set(_kh_quicktype_cmd "${QUICKTYPE}")
endif()
execute_process(COMMAND ${_kh_quicktype_cmd} --version
                OUTPUT_VARIABLE _kh_quicktype_out ERROR_VARIABLE _kh_quicktype_err RESULT_VARIABLE _kh_quicktype_rc)
if (NOT _kh_quicktype_rc EQUAL 0 OR NOT _kh_quicktype_out MATCHES "quicktype version ([^ \r\n]+)")
    message(FATAL_ERROR "'${QUICKTYPE} --version' does not state a version (exit ${_kh_quicktype_rc}): ${_kh_quicktype_out}${_kh_quicktype_err}")
endif()
set(_kh_quicktype_found "${CMAKE_MATCH_1}")
if (NOT _kh_quicktype_found IN_LIST _kh_quicktype_accepted)
    message(FATAL_ERROR "quicktype ${_kh_quicktype_found} (${QUICKTYPE}) is not a version Kirchhoff is tested with "
        "(${_kh_quicktype_accepted}). Build the fork from github.com/AlfVII/quicktype, tag v${KH_QUICKTYPE_VERSION}, and pass "
        "-DQUICKTYPE=<its quicktype>.")
endif()
message(STATUS "quicktype ${_kh_quicktype_found}: ${QUICKTYPE}")
