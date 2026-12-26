cmake_minimum_required(VERSION 3.20)

project(bldc_foc_digital_twin VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_EXTENSIONS OFF)

option(BUILD_PYTHON_BINDINGS "Build the optional pybind11 module" OFF)

include(CTest)

add_library(foc_core
    src/transforms.cpp
    src/pi_controller.cpp
    src/pmsm_plant.cpp
    src/inverter.cpp
    src/smo_observer.cpp
    src/foc_controller.cpp
)
target_include_directories(foc_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_features(foc_core PUBLIC cxx_std_20)
target_compile_options(foc_core PRIVATE -Wall -Wextra -Wpedantic -Werror -O2)

if(NOT EMSCRIPTEN)
    add_executable(test_transforms tests/cpp/test_transforms.cpp)
    target_link_libraries(test_transforms PRIVATE foc_core)
    target_compile_options(test_transforms PRIVATE -Wall -Wextra -Wpedantic -Werror -O2)

    add_executable(test_plant_inverter tests/cpp/test_plant_inverter.cpp)
    target_link_libraries(test_plant_inverter PRIVATE foc_core)
    target_compile_options(test_plant_inverter PRIVATE -Wall -Wextra -Wpedantic -Werror -O2)

    if(BUILD_TESTING)
        add_test(NAME transforms COMMAND test_transforms)
        add_test(NAME plant_inverter COMMAND test_plant_inverter)
    endif()
endif()

if(BUILD_PYTHON_BINDINGS AND NOT EMSCRIPTEN)
    set(PYBIND11_FINDPYTHON ON)
    find_package(Python3 COMPONENTS Interpreter Development.Module REQUIRED)
    find_package(pybind11 CONFIG QUIET)
    if(NOT pybind11_FOUND)
        include(FetchContent)
        FetchContent_Declare(
            pybind11
            GIT_REPOSITORY https://github.com/pybind/pybind11.git
            GIT_TAG v2.13.6
            GIT_SHALLOW TRUE
        )
        FetchContent_MakeAvailable(pybind11)
    endif()

    pybind11_add_module(foc_sim bindings/py_foc_module.cpp)
    target_link_libraries(foc_sim PRIVATE foc_core)
    target_compile_options(foc_sim PRIVATE -Wall -Wextra -Wpedantic -Werror -O2)
endif()

if(EMSCRIPTEN)
    target_compile_options(foc_core PRIVATE -O3)

    file(MAKE_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/web")
    add_executable(foc_wasm bindings/wasm_foc_module.cpp)
    target_link_libraries(foc_wasm PRIVATE foc_core)
    target_compile_features(foc_wasm PRIVATE cxx_std_20)
    target_compile_options(foc_wasm PRIVATE -std=c++20 -Wall -Wextra -Werror -O3)
    target_link_options(foc_wasm PRIVATE
        -O3
        --no-entry
        -sMODULARIZE=1
        -sEXPORT_ES6=1
        -sENVIRONMENT=web
        -sALLOW_MEMORY_GROWTH=0
        "-sEXPORTED_RUNTIME_METHODS=['HEAPF64']"
        "-sEXPORTED_FUNCTIONS=['_foc_wasm_create','_foc_wasm_destroy','_foc_wasm_reset','_foc_wasm_set_speed_ref','_foc_wasm_set_load_torque','_foc_wasm_set_pi_gains','_foc_wasm_set_sensorless_mode','_foc_wasm_step_batch','_foc_wasm_telemetry_ptr','_foc_wasm_telemetry_size']"
    )
    set_target_properties(foc_wasm PROPERTIES
        OUTPUT_NAME foc_wasm
        SUFFIX ".js"
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/web"
    )
endif()
