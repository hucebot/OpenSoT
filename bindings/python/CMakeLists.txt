cmake_minimum_required(VERSION 3.20)

# TODO XXX look for Python / Python3 (below), may need Development.Module ?
# find_package(Python ${PYBIND11_PYTHON_VERSION} COMPONENTS Development Interpreter REQUIRED)
find_package(Python REQUIRED COMPONENTS Interpreter Development.Module)
# TODO XXX pybind11 is now required, we asked for python bindings so it can not be optional, right ?
find_package(pybind11 REQUIRED)
find_package(Eigen3 REQUIRED)

message(STATUS "Python_FOUND : ${Python_FOUND}")
message(STATUS "Python_VERSION : ${Python_VERSION}")
message(STATUS "Python_VERSION_MAJOR : ${Python_VERSION_MAJOR}")
message(STATUS "Python_VERSION_MINOR : ${Python_VERSION_MINOR}")

message(STATUS "check for pybind11")
if(${pybind11_FOUND})

    message(STATUS "compiling python bindings")

    set(OPENSOT_BINDINGS_SOURCES    pyopensot.cpp
                                    variables.hpp
                                    autostack.hpp
                                    sub.hpp
                                    aggregated.hpp
                                    generic.hpp
                                    basic.hpp
                                    solver.hpp
                                    tasks/velocity.hpp
                                    tasks/acceleration.hpp
                                    tasks/minimize_variable.hpp
                                    constraints/velocity.hpp
                                    constraints/acceleration.hpp
                                    constraints/force.hpp
                                    variables/torque.hpp)

    include_directories(${CMAKE_CURRENT_SOURCE_DIR} ${Eigen3_INCLUDE_DIR})
    pybind11_add_module(_pyopensot ${OPENSOT_BINDINGS_SOURCES})

    target_link_libraries(_pyopensot PUBLIC OpenSoT)

    # find_package(Python3 COMPONENTS Interpreter Development REQUIRED)
    if(SKBUILD)
        set(OPENSOT_PY_PKG_DIR "${SKBUILD_PLATLIB_DIR}/pyopensot")
        set(OPENSOT_PY_PKG_ROOT_DIR "${SKBUILD_PLATLIB_DIR}")
    else()
        set(OPENSOT_PY_PKG_DIR "lib/python${Python_VERSION_MAJOR}.${Python_VERSION_MINOR}/site-packages/pyopensot")
        set(OPENSOT_PY_PKG_ROOT_DIR "lib/python${Python_VERSION_MAJOR}.${Python_VERSION_MINOR}/site-packages")
    endif()

    install(TARGETS _pyopensot
        LIBRARY DESTINATION "${OPENSOT_PY_PKG_DIR}"
        ARCHIVE DESTINATION "${OPENSOT_PY_PKG_DIR}"
        RUNTIME DESTINATION "${OPENSOT_PY_PKG_DIR}")

    install(FILES ${CMAKE_CURRENT_SOURCE_DIR}/pyopensot/__init__.py
            DESTINATION "${OPENSOT_PY_PKG_DIR}")

    if(${OPENSOT_COMPILE_COLLISION})
        set(OPENSOT_BINDINGS_COLLISION_SOURCES pyopensot_collision.cpp constraints/velocity_collision.hpp)

        include_directories(${CMAKE_CURRENT_SOURCE_DIR})
        pybind11_add_module(pyopensot_collision ${OPENSOT_BINDINGS_COLLISION_SOURCES})

        target_link_libraries(pyopensot_collision PUBLIC OpenSoT)

        # find_package(Python3 COMPONENTS Interpreter Development REQUIRED)

        install(TARGETS pyopensot_collision
            COMPONENT python
            LIBRARY DESTINATION "${OPENSOT_PY_PKG_DIR}"
            ARCHIVE DESTINATION "${OPENSOT_PY_PKG_DIR}"
            RUNTIME DESTINATION "${OPENSOT_PY_PKG_DIR}")
    endif()

    if (NOT SKBUILD)
        # standard cmake-based install used to install viser tools here - may remove this later.
        # pip- installed packaged will the other opensot_viser_tools python package, as a dep.
        # install(
        #     DIRECTORY opensot_viser_tools
        #     DESTINATION "${OPENSOT_PY_PKG_DIR}"
        # )
    endif()

    install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/examples
            DESTINATION "${OPENSOT_PY_PKG_DIR}")

    # TODO is it useful / used ?
    # install(
    #     PROGRAMS viser_opensot_tools/replay
    #     DESTINATION "${OPENSOT_PY_PKG_DIR}"
    # )

else()
# TODO XXX clean this
    message(STATUS "pybind11 not found")
endif()
