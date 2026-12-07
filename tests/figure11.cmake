# The exported JSON should start with the optimal hardware cost, before per-device costs.
execute_process(COMMAND "${OPTIMIZER}" --figure11 4 1
                OUTPUT_VARIABLE result ERROR_VARIABLE diagnostic RESULT_VARIABLE status)
if(NOT status EQUAL 0)
  message(FATAL_ERROR "4 x 1 m layout failed: ${diagnostic}")
endif()
string(REGEX MATCH "\"cost\":[ \t\r\n]*([-+0-9.eE]+)" cost_field "${result}")
if(NOT cost_field OR CMAKE_MATCH_1 LESS 2.4999999 OR CMAKE_MATCH_1 GREATER 2.5000001)
  message(FATAL_ERROR "Expected budget 2.50; received ${cost_field}")
endif()
