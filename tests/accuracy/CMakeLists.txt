# ── Accuracy gate: the synthetic room loop ─────────────────────────────────────
#
# slamforge_render_room renders a sequence with exact ground truth, and
# accuracy_gate.py runs the CLI on it twice and checks frames tracked, ATE,
# scale drift, loop closure and run-to-run determinism against thresholds.json.
# The test is labelled "accuracy"; skip it in quick runs with
# `ctest -LE accuracy`.

find_package(Threads REQUIRED)

add_executable(slamforge_render_room render_room.cpp)
target_link_libraries(slamforge_render_room PRIVATE opencv_core opencv_imgcodecs Threads::Threads)
set_project_warnings(slamforge_render_room)

if(TARGET slamforge_cli AND SLAMFORGE_PYTHON_TESTS_ENABLED)
    add_test(
        NAME accuracy_synthetic_loop
        COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/accuracy_gate.py"
            --cli $<TARGET_FILE:slamforge_cli>
            --renderer $<TARGET_FILE:slamforge_render_room>
            --work-dir "${CMAKE_CURRENT_BINARY_DIR}/synthetic_loop"
    )
    set_tests_properties(accuracy_synthetic_loop PROPERTIES
        LABELS accuracy
        TIMEOUT 1800
    )
endif()
