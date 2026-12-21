# Fails when VOCAB differs from what DUMP writes for PRELUDE. To update:
#   <build>/sapf_code_dump_words <sapf>/sapf-prelude.txt > vocab/sapf_words.inc
execute_process(COMMAND ${DUMP} ${PRELUDE} OUTPUT_FILE ${OUT} RESULT_VARIABLE rc)
if (NOT rc EQUAL 0)
    message(FATAL_ERROR "dump_sapf_words failed (${rc})")
endif ()
execute_process(COMMAND ${CMAKE_COMMAND} -E compare_files ${OUT} ${VOCAB} RESULT_VARIABLE diff)
if (NOT diff EQUAL 0)
    message(FATAL_ERROR "${VOCAB} is out of date: copy ${OUT} over it")
endif ()
