# Copyright 2026 Dhrgam AL Kafaf
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.


# Runs offline_runner twice on the committed noise_ramp scenario and fails
# unless both runs succeed, write the expected number of rows and give
# byte-identical files. Called by CTest with RUNNER, CONFIG_DIR, REPLAY_DIR
# and OUT_DIR set.

file(REMOVE_RECURSE "${OUT_DIR}")
file(MAKE_DIRECTORY "${OUT_DIR}")

foreach(run a b)
  execute_process(
    COMMAND "${RUNNER}"
    --params "${CONFIG_DIR}/monitor.yaml"
    --thresholds "${CONFIG_DIR}/baseline_provisional.yaml"
    --scenario "${CONFIG_DIR}/scenarios/noise_ramp.yaml"
    --replay-dir "${REPLAY_DIR}"
    --output "${OUT_DIR}/${run}.csv"
    RESULT_VARIABLE result)
  if(NOT result EQUAL 0)
    message(FATAL_ERROR "offline_runner run ${run} failed: ${result}")
  endif()
endforeach()

execute_process(
  COMMAND "${CMAKE_COMMAND}" -E compare_files "${OUT_DIR}/a.csv" "${OUT_DIR}/b.csv"
  RESULT_VARIABLE differ)
if(NOT differ EQUAL 0)
  message(FATAL_ERROR "the two offline_runner outputs differ")
endif()

# A header row plus one row per frame: 200 clean + 5 x 100 noise = 700.
file(STRINGS "${OUT_DIR}/a.csv" lines)
list(LENGTH lines n_lines)
if(NOT n_lines EQUAL 701)
  message(FATAL_ERROR "expected 701 lines, got ${n_lines}")
endif()
message(STATUS "offline_runner: two runs, ${n_lines} identical lines")
