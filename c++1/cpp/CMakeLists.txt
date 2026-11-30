cmake_minimum_required(VERSION 3.22)
project(adp_mppi LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(mppi_contract INTERFACE)
target_include_directories(mppi_contract INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_compile_features(mppi_contract INTERFACE cxx_std_17)

find_package(Eigen3 3.4 REQUIRED NO_MODULE)
add_library(mppi_core STATIC src/numeric.cpp src/track.cpp src/periodic_spline.cpp src/model.cpp)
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
endif()
