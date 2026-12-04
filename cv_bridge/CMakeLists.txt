cmake_minimum_required(VERSION 3.14)
project(cv_bridge)

find_package(ament_cmake_ros REQUIRED)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

option(CV_BRIDGE_DISABLE_PYTHON "Disable building Python bindings" OFF)

if(ANDROID)
  set(CV_BRIDGE_DISABLE_PYTHON ON)
endif()

<<<<<<< HEAD
if(CV_BRIDGE_DISABLE_PYTHON)
  find_package(Boost REQUIRED)
  set(boost_python_target "")
else()
=======
if(NOT CV_BRIDGE_DISABLE_PYTHON)
  if(CMAKE_CROSSCOMPILING AND NOT Python3_NumPy_INCLUDE_DIR)
    # FindPython locates the NumPy headers by running the Python interpreter, which is the one
    # of the build machine when cross-compiling, so also look for them in the target sysroot.
    find_package(Python3 QUIET COMPONENTS Development)
    if(Python3_Development_FOUND)
      set(_python_dir "python${Python3_VERSION_MAJOR}.${Python3_VERSION_MINOR}")
      find_path(_cv_bridge_numpy_include_dir numpy/arrayobject.h
        PATHS /usr /usr/local
        PATH_SUFFIXES
          lib/${_python_dir}/site-packages/numpy/_core/include
          lib/${_python_dir}/site-packages/numpy/core/include
          lib/${_python_dir}/dist-packages/numpy/_core/include
          lib/${_python_dir}/dist-packages/numpy/core/include
          lib/python3/dist-packages/numpy/_core/include
          lib/python3/dist-packages/numpy/core/include
          include/${_python_dir}
        NO_DEFAULT_PATH)
      if(_cv_bridge_numpy_include_dir)
        set(Python3_NumPy_INCLUDE_DIR "${_cv_bridge_numpy_include_dir}")
      endif()
    endif()
  endif()
>>>>>>> 1fe6cd6 (cv_bridge: find the target NumPy headers when cross-compiling (#664))
  find_package(Python3 REQUIRED COMPONENTS Development NumPy)
  find_package(Boost QUIET)
  if(Boost_VERSION_STRING VERSION_LESS "1.67")
    # This is a bit of a hack to suppress a warning
    #   No header defined for python3; skipping header check
    # Which should only affect Boost versions < 1.67
    # Resolution for newer versions:
    #  https://gitlab.kitware.com/cmake/cmake/issues/16391
    set(_Boost_PYTHON3_HEADERS "boost/python.hpp")
    find_package(Boost REQUIRED COMPONENTS python3)
    set(boost_python_target "Boost::python3")
  else()
    find_package(Boost REQUIRED COMPONENTS python${Python3_VERSION_MAJOR}${Python3_VERSION_MINOR})
    set(boost_python_target "Boost::python${Python3_VERSION_MAJOR}${Python3_VERSION_MINOR}")
  endif()
endif()

find_package(rclcpp REQUIRED)
find_package(rcpputils REQUIRED)
find_package(sensor_msgs REQUIRED)

find_package(OpenCV 4 QUIET
  COMPONENTS
    opencv_core
    opencv_imgproc
    opencv_imgcodecs
  CONFIG
)
if(NOT OpenCV_FOUND)
  find_package(OpenCV 3 REQUIRED
    COMPONENTS
      opencv_core
      opencv_imgproc
      opencv_imgcodecs
    CONFIG
  )
endif()

if(NOT CV_BRIDGE_DISABLE_PYTHON)
  ament_python_install_package(${PROJECT_NAME}
    PACKAGE_DIR python/${PROJECT_NAME}
  )
endif()

add_subdirectory(src)

# cv_bridge_lib_dir is passed as APPEND_LIBRARY_DIRS for each ament_add_gtest call so
# the project library that they link against is on the library path.
# This is especially important on Windows.
# This is overwritten each loop, but which one it points to doesn't really matter.
set(cv_bridge_lib_dir "$<TARGET_FILE_DIR:${PROJECT_NAME}>")

if(BUILD_TESTING)
  add_subdirectory(test)

  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)  # Setting this flag disables the copyright check
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_dependencies(
  OpenCV
  sensor_msgs
  rclcpp
)

ament_export_targets(export_${PROJECT_NAME})

# install the include folder
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

install(TARGETS ${PROJECT_NAME}
        RUNTIME DESTINATION bin
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
)

ament_package(
  CONFIG_EXTRAS "cmake/cv_bridge-extras.cmake.in"
)
