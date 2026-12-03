cmake_minimum_required(VERSION 3.22)
project(adp_mppi LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(mppi_contract INTERFACE)
target_include_directories(mppi_contract INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_compile_features(mppi_contract INTERFACE cxx_std_17)

find_package(Eigen3 3.4 REQUIRED NO_MODULE)
add_library(mppi_core STATIC src/numeric.cpp src/track.cpp src/periodic_spline.cpp src/model.cpp src/costs.cpp src/command.cpp src/mppi.cpp src/mppi_stage.cpp src/mppi_step.cpp)
target_link_libraries(mppi_core PUBLIC mppi_contract PRIVATE Eigen3::Eigen)
target_compile_options(mppi_core PRIVATE -fno-fast-math -ffp-contract=off)

include(CTest)
if(BUILD_TESTING)
    find_package(GTest REQUIRED)
    find_package(nlohmann_json 3.10 REQUIRED)
    find_package(Python3 REQUIRED COMPONENTS Interpreter)

    add_executable(public_consumer test/public_consumer.cpp)
    target_link_libraries(public_consumer PRIVATE mppi_contract)
    add_test(NAME SharedHeaders.IndependentConsumer COMMAND public_consumer)

    add_executable(runtime_consumer test/runtime_consumer.cpp)
    target_link_libraries(runtime_consumer PRIVATE mppi_core GTest::gtest_main)
    add_test(NAME Runtime.PublicConsumer COMMAND runtime_consumer)

    set(reference "${CMAKE_CURRENT_SOURCE_DIR}/../python_reference/mppi_racer/mppi.py")
    set(generator "${CMAKE_CURRENT_SOURCE_DIR}/tools/defaults_test.py")
    set(defaults "${CMAKE_CURRENT_BINARY_DIR}/phase1_defaults.cpp")
    add_custom_command(OUTPUT "${defaults}"
        COMMAND Python3::Interpreter -B "${generator}" "${reference}" "${defaults}"
        DEPENDS "${reference}" "${generator}" VERBATIM)
    add_executable(foundation_tests test/foundation.cpp test/vector_io.cpp "${defaults}")
    target_include_directories(foundation_tests PRIVATE src)
    target_link_libraries(foundation_tests PRIVATE mppi_core GTest::gtest_main
                          Eigen3::Eigen nlohmann_json::nlohmann_json)
    target_compile_definitions(foundation_tests PRIVATE
        VECTOR_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../../docs/handover/vectors")
    target_compile_options(foundation_tests PRIVATE -fno-fast-math -ffp-contract=off)
    include(GoogleTest)
    gtest_discover_tests(foundation_tests)

    set(track_fixture "${CMAKE_CURRENT_BINARY_DIR}/track_reference.json")
    set(track_generator "${CMAKE_CURRENT_SOURCE_DIR}/tools/track_reference.py")
    add_custom_command(OUTPUT "${track_fixture}"
        COMMAND Python3::Interpreter -B "${track_generator}" "${track_fixture}"
        DEPENDS "${track_generator}" ../python_reference/mppi_racer/track.py VERBATIM)
    add_executable(track_tests test/track_test.cpp test/vector_io.cpp "${track_fixture}")
    target_include_directories(track_tests PRIVATE src)
    target_link_libraries(track_tests PRIVATE mppi_core GTest::gtest_main nlohmann_json::nlohmann_json)
    target_compile_definitions(track_tests PRIVATE TRACK_FIXTURE="${track_fixture}")
    target_compile_options(track_tests PRIVATE -fno-fast-math -ffp-contract=off)
    gtest_discover_tests(track_tests)

    set(model_fixture "${CMAKE_CURRENT_BINARY_DIR}/model_reference.json")
    set(model_generator "${CMAKE_CURRENT_SOURCE_DIR}/tools/model_reference.py")
    add_custom_command(OUTPUT "${model_fixture}"
        COMMAND "${CMAKE_COMMAND}" -E env "NUMBA_CACHE_DIR=${CMAKE_CURRENT_BINARY_DIR}/numba_cache"
                "${Python3_EXECUTABLE}" -B "${model_generator}" "${model_fixture}"
        DEPENDS "${model_generator}" ../python_reference/mppi_racer/model.py
                ../python_reference/test/test_model.py VERBATIM)
    add_executable(model_tests test/model_test.cpp test/vector_io.cpp "${model_fixture}")
    target_include_directories(model_tests PRIVATE src)
    target_link_libraries(model_tests PRIVATE mppi_core GTest::gtest_main nlohmann_json::nlohmann_json)
    target_compile_definitions(model_tests PRIVATE MODEL_FIXTURE="${model_fixture}")
    target_compile_options(model_tests PRIVATE -fno-fast-math -ffp-contract=off)
    gtest_discover_tests(model_tests)

    set(costs_fixture "${CMAKE_CURRENT_BINARY_DIR}/costs_reference.json")
    set(costs_generator "${CMAKE_CURRENT_SOURCE_DIR}/tools/costs_reference.py")
    set(py_ref "${CMAKE_CURRENT_SOURCE_DIR}/../python_reference")
    set(vectors_dir "${CMAKE_CURRENT_SOURCE_DIR}/../../docs/handover/vectors")
    add_custom_command(OUTPUT "${costs_fixture}"
        COMMAND Python3::Interpreter -B "${costs_generator}" "${costs_fixture}"
        DEPENDS "${costs_generator}" "${py_ref}/mppi_racer/costs.py" "${py_ref}/mppi_racer/model.py"
                "${py_ref}/mppi_racer/track.py" "${py_ref}/mppi_racer/mppi.py" "${py_ref}/mppi_racer/group_plan.py"
                "${py_ref}/test/test_costs.py" "${py_ref}/test/test_side_pref.py" "${py_ref}/test/test_wall_hit.py"
                "${py_ref}/test/test_ttc_overlap.py" "${py_ref}/test/test_shield_fix.py"
                "${vectors_dir}/clear.json" "${vectors_dir}/obstacle.json" VERBATIM)
    add_executable(costs_tests test/costs_test.cpp test/vector_io.cpp "${costs_fixture}")
    target_include_directories(costs_tests PRIVATE src)
    target_link_libraries(costs_tests PRIVATE mppi_core GTest::gtest_main nlohmann_json::nlohmann_json)
    target_compile_definitions(costs_tests PRIVATE COSTS_FIXTURE="${costs_fixture}" VECTOR_DIR="${vectors_dir}")
    target_compile_options(costs_tests PRIVATE -fno-fast-math -ffp-contract=off)
    gtest_discover_tests(costs_tests)

    add_executable(footprint_tests test/footprint_test.cpp)
    target_include_directories(footprint_tests PRIVATE src)
    target_link_libraries(footprint_tests PRIVATE mppi_core GTest::gtest_main)
    target_compile_options(footprint_tests PRIVATE -fno-fast-math -ffp-contract=off)
    gtest_discover_tests(footprint_tests)

    set(command_fixture "${CMAKE_CURRENT_BINARY_DIR}/command_reference.json")
    set(command_generator "${CMAKE_CURRENT_SOURCE_DIR}/tools/command_reference.py")
    add_custom_command(OUTPUT "${command_fixture}"
        COMMAND Python3::Interpreter -B "${command_generator}" "${command_fixture}"
        DEPENDS "${command_generator}" "${py_ref}/mppi_racer/command.py" "${py_ref}/mppi_racer/model.py"
        VERBATIM)
    add_executable(command_tests test/command_test.cpp test/vector_io.cpp "${command_fixture}")
    target_include_directories(command_tests PRIVATE src)
    target_link_libraries(command_tests PRIVATE mppi_core GTest::gtest_main nlohmann_json::nlohmann_json)
    target_compile_definitions(command_tests PRIVATE COMMAND_FIXTURE="${command_fixture}")
    target_compile_options(command_tests PRIVATE -fno-fast-math -ffp-contract=off)
    gtest_discover_tests(command_tests)

    set(internal_fixture "${CMAKE_CURRENT_BINARY_DIR}/mppi_internal.json")
    set(params_loader "${CMAKE_CURRENT_BINARY_DIR}/load_phase1_params.inc")
    set(internal_generator "${CMAKE_CURRENT_SOURCE_DIR}/tools/mppi_internal_reference.py")
    add_custom_command(OUTPUT "${internal_fixture}" "${params_loader}"
        COMMAND "${CMAKE_COMMAND}" -E env "NUMBA_CACHE_DIR=${CMAKE_CURRENT_BINARY_DIR}/numba_cache"
                "${Python3_EXECUTABLE}" -B "${internal_generator}" "${internal_fixture}" "${params_loader}"
        DEPENDS "${internal_generator}" "${costs_generator}" "${py_ref}/mppi_racer/mppi.py"
                "${py_ref}/mppi_racer/track.py" "${py_ref}/mppi_racer/costs.py"
                "${py_ref}/mppi_racer/model.py" "${py_ref}/mppi_racer/group_plan.py"
                "${vectors_dir}/clear.json" "${vectors_dir}/obstacle.json"
        VERBATIM)
    add_executable(mppi_internal_tests test/mppi_internal_test.cpp test/vector_io.cpp
                   "${internal_fixture}" "${params_loader}")
    target_include_directories(mppi_internal_tests PRIVATE src "${CMAKE_CURRENT_BINARY_DIR}")
    target_link_libraries(mppi_internal_tests PRIVATE mppi_core GTest::gtest_main nlohmann_json::nlohmann_json)
    target_compile_definitions(mppi_internal_tests PRIVATE INTERNAL_FIXTURE="${internal_fixture}" VECTOR_DIR="${vectors_dir}")
    target_compile_options(mppi_internal_tests PRIVATE -fno-fast-math -ffp-contract=off)
    gtest_discover_tests(mppi_internal_tests)

    set(step_fixture "${CMAKE_CURRENT_BINARY_DIR}/step_reference.json")
    set(step_generator "${CMAKE_CURRENT_SOURCE_DIR}/tools/step_reference.py")
    set(plant_knots plant_knots_0.bin plant_knots_1.bin plant_knots_2.bin)
    add_custom_command(OUTPUT "${step_fixture}" ${plant_knots}
        COMMAND "${CMAKE_COMMAND}" -E env "NUMBA_CACHE_DIR=${CMAKE_CURRENT_BINARY_DIR}/numba_cache"
                "${Python3_EXECUTABLE}" -B "${step_generator}" "${step_fixture}"
        DEPENDS "${step_generator}" "${costs_generator}" "${py_ref}/mppi_racer/mppi.py"
                "${py_ref}/mppi_racer/model.py" "${py_ref}/mppi_racer/track.py"
                "${py_ref}/mppi_racer/costs.py" "${py_ref}/mppi_racer/group_plan.py"
                "${vectors_dir}/clear.json" "${vectors_dir}/obstacle.json" "${py_ref}/test/test_mppi.py" VERBATIM)
    add_executable(step_tests test/step_test.cpp test/vector_io.cpp "${step_fixture}" ${plant_knots})
    # Reuse the Phase 1 parameter loader generated for the internal tests.
    add_dependencies(step_tests mppi_internal_tests)
    target_include_directories(step_tests PRIVATE src "${CMAKE_CURRENT_BINARY_DIR}")
    target_link_libraries(step_tests PRIVATE mppi_core GTest::gtest_main nlohmann_json::nlohmann_json)
    target_compile_definitions(step_tests PRIVATE STEP_FIXTURE="${step_fixture}" VECTOR_DIR="${vectors_dir}")
    target_compile_options(step_tests PRIVATE -fno-fast-math -ffp-contract=off)
    gtest_discover_tests(step_tests)

    set(continuous_fixture "${CMAKE_CURRENT_BINARY_DIR}/continuous_reference.json")
    set(continuous_generator "${CMAKE_CURRENT_SOURCE_DIR}/tools/continuous_reference.py")
    set(continuous_vector "${vectors_dir}/continuous.json")
    add_custom_command(OUTPUT "${continuous_fixture}" "${CMAKE_CURRENT_BINARY_DIR}/continuous_reference.bin"
        COMMAND "${CMAKE_COMMAND}" -E env "OPENBLAS_NUM_THREADS=1"
                "NUMBA_CACHE_DIR=${CMAKE_CURRENT_BINARY_DIR}/numba_cache"
                "${Python3_EXECUTABLE}" -B "${continuous_generator}" "${continuous_vector}" "${continuous_fixture}"
        DEPENDS "${continuous_generator}" "${continuous_vector}" "${py_ref}/mppi_racer/mppi.py"
                "${py_ref}/mppi_racer/track.py" "${py_ref}/mppi_racer/model.py"
                "${py_ref}/mppi_racer/costs.py" "${py_ref}/mppi_racer/group_plan.py" VERBATIM)
    add_executable(continuous_tests test/continuous_test.cpp test/vector_io.cpp "${continuous_fixture}")
    add_dependencies(continuous_tests mppi_internal_tests)
    target_include_directories(continuous_tests PRIVATE src "${CMAKE_CURRENT_BINARY_DIR}")
    target_link_libraries(continuous_tests PRIVATE mppi_core GTest::gtest_main nlohmann_json::nlohmann_json)
    target_compile_definitions(continuous_tests PRIVATE CONTINUOUS_FIXTURE="${continuous_fixture}"
        CONTINUOUS_VECTOR="${continuous_vector}")
    target_compile_options(continuous_tests PRIVATE -fno-fast-math -ffp-contract=off)
    gtest_discover_tests(continuous_tests)
endif()
