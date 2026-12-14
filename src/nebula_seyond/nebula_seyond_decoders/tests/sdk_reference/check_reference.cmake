# Regenerate the SDK reference and fail if it differs from the committed fixture.
execute_process(COMMAND ${GENERATOR} ${OUTPUT} RESULT_VARIABLE generator_result)
if(NOT generator_result EQUAL 0)
  message(FATAL_ERROR "reference generator failed: ${generator_result}")
endif()
execute_process(COMMAND ${CMAKE_COMMAND} -E compare_files ${OUTPUT} ${EXPECTED}
                RESULT_VARIABLE compare_result)
if(NOT compare_result EQUAL 0)
  message(FATAL_ERROR "tests/data/sdk_reference.bin is stale; copy ${OUTPUT} over it")
endif()
