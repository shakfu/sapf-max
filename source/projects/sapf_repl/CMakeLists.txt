# sapf_repl: interactive console box for [sapf~], on mx-code's console (mxrepl.h).
# Runs code in a [sapf~] found by @name through its A_CANT repl methods
# (sapf_repl_abi.h); links neither sapf nor MSP.
if (NOT TARGET mxcode_repl) # mx-code before the console library
    message(STATUS "sapf_repl: skipped, mx-code at ${MXCODE_DIR} has no mxcode_repl")
    return()
endif ()
mxcode_add_external(SOURCES sapf_repl.cpp REPL)
target_link_libraries(sapf_repl PRIVATE sapf_code_core) # SapfSyntax, vocabulary, balance
target_include_directories(sapf_repl PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../sapf_code)
