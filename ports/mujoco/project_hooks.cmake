# This file needs to be set as CMAKE_PROJECT_INCLUDE, which will load
# the following code at the end of every project() call.
if (QNX)
    # ---- muslflt linkage ----
    # MuJoCo writes and parses numbers with printf/strtod (XML, model files), and its
    # tests compare the text exactly. libmuslflt gives QNX the same floating point
    # conversion results as other platforms.
    find_library(MUSLFLT NAMES libmuslflt.a)
    if (MUSLFLT)
        message(STATUS "Using libmuslflt for correct floating point conversion behavior on QNX")
        add_link_options(-Wl,--whole-archive "${MUSLFLT}" -Wl,--no-whole-archive)
    else()
        message(WARNING "libmuslflt not found, tests involving floating point conversion may not pass on QNX")
    endif()
endif()
