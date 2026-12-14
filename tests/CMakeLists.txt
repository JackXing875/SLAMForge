# ── SLAMForge tests ────────────────────────────────────────────────────────────

add_subdirectory(unit)

# Python tests cover the trajectory tools and the accuracy gate.  Keep
# Python/NumPy optional so a C++-only test build remains usable on minimal
# development machines.
set(SLAMFORGE_PYTHON_TESTS_ENABLED OFF)
if(SLAMFORGE_BUILD_PYTHON_TESTS)
    find_package(Python3 COMPONENTS Interpreter QUIET)
    if(Python3_Interpreter_FOUND)
        execute_process(
            COMMAND "${Python3_EXECUTABLE}" -c "import numpy"
            RESULT_VARIABLE SLAMFORGE_NUMPY_IMPORT_RESULT
            OUTPUT_QUIET
            ERROR_QUIET
        )
        if(SLAMFORGE_NUMPY_IMPORT_RESULT EQUAL 0)
            set(SLAMFORGE_PYTHON_TESTS_ENABLED ON)
        else()
            message(WARNING "Python tests disabled: NumPy is not importable")
        endif()
    else()
        message(WARNING "Python tests disabled: Python3 interpreter not found")
    endif()
endif()

add_subdirectory(accuracy)

# The tool tests adjust sys.path to use the repository's tools directory.
if(SLAMFORGE_PYTHON_TESTS_ENABLED)
    add_test(
        NAME test_trajectory_io
        COMMAND "${Python3_EXECUTABLE}" "${PROJECT_SOURCE_DIR}/tests/python/test_trajectory_io.py"
    )
    set_tests_properties(test_trajectory_io PROPERTIES
        WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}"
    )

    add_test(
        NAME test_benchmark_tools
        COMMAND "${Python3_EXECUTABLE}" "${PROJECT_SOURCE_DIR}/tests/python/test_benchmark_tools.py"
    )
    set_tests_properties(test_benchmark_tools PROPERTIES
        WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}"
    )

    # A degenerate alignment must fail with a non-zero exit status;
    # otherwise shell scripts and CI report a false successful
    # evaluation.
    add_test(
        NAME test_evaluate_ate_rejects_degenerate_trajectory
        COMMAND "${Python3_EXECUTABLE}" "${PROJECT_SOURCE_DIR}/tools/evaluate_ate.py"
            "${PROJECT_SOURCE_DIR}/tests/data/zero_variance_estimated.tum"
            "${PROJECT_SOURCE_DIR}/tests/data/zero_variance_groundtruth.tum"
    )
    set_tests_properties(test_evaluate_ate_rejects_degenerate_trajectory PROPERTIES
        WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}"
        WILL_FAIL TRUE
    )
endif()

if(TARGET slamforge_cli)
    # An image extension alone is not evidence that OpenCV could decode a
    # frame.  A completely unreadable input set must return failure.
    add_test(
        NAME test_cli_rejects_unreadable_images
        COMMAND $<TARGET_FILE:slamforge_cli> run
            --config "${PROJECT_SOURCE_DIR}/config/euroc.yaml"
            --input "${PROJECT_SOURCE_DIR}/tests/data/invalid_images"
            --output "${CMAKE_CURRENT_BINARY_DIR}/invalid_images_trajectory.txt"
    )
    set_tests_properties(test_cli_rejects_unreadable_images PROPERTIES
        WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}"
        WILL_FAIL TRUE
    )
endif()
