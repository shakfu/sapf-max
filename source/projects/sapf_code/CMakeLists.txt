# sapf_code: editor for [sapf~] on mxcode.
# Links neither sapf nor MSP: it emits `code` messages.
file(GLOB SAPF_CODE_TESTS CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/tests/*_test.cpp)
mxcode_add_external(
    SOURCES sapf_code.cpp
    CORE_SOURCES sapf_syntax.cpp
    GRAMMARS ${CMAKE_CURRENT_SOURCE_DIR}/../../thirdparty/tree-sitter-sapf/src
    TESTS ${SAPF_CODE_TESTS})

# In sapf-max: fail when vocab/sapf_words.inc lags the engine's built-ins or the prelude.
if (TARGET sapf_engine)
    add_executable(sapf_code_dump_words tools/dump_sapf_words.cpp)
    target_link_libraries(sapf_code_dump_words PRIVATE sapf_engine)
    target_compile_features(sapf_code_dump_words PRIVATE cxx_std_17)
    add_test(NAME sapf_code_vocab COMMAND ${CMAKE_COMMAND}
        -DDUMP=$<TARGET_FILE:sapf_code_dump_words>
        -DPRELUDE=${SAPF_ROOT}/sapf-prelude.txt
        -DVOCAB=${CMAKE_CURRENT_SOURCE_DIR}/vocab/sapf_words.inc
        -DOUT=${CMAKE_CURRENT_BINARY_DIR}/sapf_words.inc
        -P ${CMAKE_CURRENT_SOURCE_DIR}/tools/check_vocab.cmake)
endif ()
