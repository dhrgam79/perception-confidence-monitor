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


# Reruns the milestone 8 evaluation (tools/run_evaluation.sh) into OUT_DIR and
# fails unless it gives exactly the committed files in results/evaluation and
# results/figures, byte for byte, with none missing and none extra. Called by
# CTest with SCRIPT, BIN_DIR, RESULTS_DIR and OUT_DIR set.

file(REMOVE_RECURSE "${OUT_DIR}")
execute_process(
  COMMAND bash "${SCRIPT}" "${BIN_DIR}" "${OUT_DIR}/results" "${OUT_DIR}/work"
  RESULT_VARIABLE result)
if(NOT result EQUAL 0)
  message(FATAL_ERROR "run_evaluation.sh failed: ${result}")
endif()

foreach(dir evaluation figures)
  file(GLOB_RECURSE committed RELATIVE "${RESULTS_DIR}/${dir}" "${RESULTS_DIR}/${dir}/*")
  file(GLOB_RECURSE generated RELATIVE "${OUT_DIR}/results/${dir}" "${OUT_DIR}/results/${dir}/*")
  # README.md is written by hand.
  list(REMOVE_ITEM committed README.md)
  list(SORT committed)
  list(SORT generated)
  if(NOT committed STREQUAL generated)
    message(FATAL_ERROR
      "results/${dir}: committed files [${committed}] but the run wrote [${generated}]")
  endif()
  foreach(f ${committed})
    execute_process(
      COMMAND "${CMAKE_COMMAND}" -E compare_files
      "${RESULTS_DIR}/${dir}/${f}" "${OUT_DIR}/results/${dir}/${f}"
      RESULT_VARIABLE differ)
    if(NOT differ EQUAL 0)
      message(FATAL_ERROR "results/${dir}/${f} differs from a fresh run")
    endif()
  endforeach()
  list(LENGTH committed n)
  message(STATUS "results/${dir}: ${n} files identical to a fresh run")
endforeach()
