# SPDX-License-Identifier: MIT OR LicenseRef-CISST
# Copyright (c) 2012-2026 Johns Hopkins University

cmake_minimum_required (VERSION 3.16)
project (sawRobotIO1394 VERSION 2.5.0)

set(CMAKE_CXX_STANDARD 17)

set (REQUIRED_CISST_LIBRARIES
     cisstCommon
     cisstOSAbstraction
     cisstMultiTask
     cisstParameterTypes)

find_package (cisst 1.5 REQUIRED COMPONENTS ${REQUIRED_CISST_LIBRARIES})

# catkin/ROS paths
cisst_set_output_path ()

# Compile lib Amp1394 and examples within this project
set (LIBRARY_OUTPUT_PATH "${CISST_BINARY_DIR}/lib") # for Python wrappers
if (NOT DEFINED Amp1394_BUILD_SWIG)
  set (Amp1394_BUILD_SWIG ${CISST_HAS_SWIG_PYTHON} CACHE BOOL "Build Amp1394 with Python wrapper")
endif ()
include (FetchContent)
FetchContent_Declare (Amp1394
  GIT_REPOSITORY https://github.com/jhu-cisst/mechatronics-software.git
  GIT_TAG 9aecf40864a90153a074a6973373aba10bc16751
  GIT_SUBMODULES "")
FetchContent_MakeAvailable (Amp1394)
# Amp1394 currently exposes its usage requirements through its package config.
include ("${amp1394_BINARY_DIR}/Amp1394Config.cmake")

# reset catkin/ROS paths
cisst_set_output_path ()

# Allow c++ code to find local header files
include_directories (BEFORE ${sawRobotIO1394_SOURCE_DIR})

# create/configure file for find_package (sawRobotIO1394)
set (sawRobotIO1394_INCLUDE_DIR "${sawRobotIO1394_SOURCE_DIR}/include"
                                "${sawRobotIO1394_BINARY_DIR}/include"
                                ${Amp1394_INCLUDE_DIR})
set (sawRobotIO1394_HEADER_DIR "${sawRobotIO1394_SOURCE_DIR}/include/sawRobotIO1394")
set (sawRobotIO1394_LIBRARY_DIR "${LIBRARY_OUTPUT_PATH}" ${Amp1394_LIBRARY_DIR})
set (sawRobotIO1394_LIBRARIES sawRobotIO1394 ${Amp1394_LIBRARIES})

include_directories (BEFORE ${sawRobotIO1394_INCLUDE_DIR})
link_directories (${Amp1394_LIBRARY_DIR})

if (CISST_HAS_QT)
  add_subdirectory (code/Qt)
  set (sawRobotIO1394_LIBRARIES ${sawRobotIO1394_LIBRARIES} sawRobotIO1394Qt)
endif ()

# add all config files for this component
cisst_add_config_files (sawRobotIO1394)

# create data type using the data generator
cisst_data_generator (sawRobotIO1394
                      "${sawRobotIO1394_BINARY_DIR}/include" # where to save the file
                      "sawRobotIO1394/"    # sub directory for include
                      code/osaConfiguration1394.cdg
                      code/osaConfiguration1394SUJ_Si.cdg)

# create the library
add_library (sawRobotIO1394
             ${sawRobotIO1394_HEADER_DIR}/sawRobotIO1394Export.h
             ${sawRobotIO1394_HEADER_DIR}/mtsRobot1394.h
             ${sawRobotIO1394_HEADER_DIR}/mtsDigitalInput1394.h
             ${sawRobotIO1394_HEADER_DIR}/mtsDigitalOutput1394.h
             ${sawRobotIO1394_HEADER_DIR}/mtsDallasChip1394.h
             ${sawRobotIO1394_HEADER_DIR}/mtsRobotIO1394.h
             code/mtsRobot1394.cpp
             code/mtsDigitalInput1394.cpp
             code/mtsDigitalOutput1394.cpp
             code/mtsDallasChip1394.cpp
             code/mtsRobotIO1394.cpp
             ${sawRobotIO1394_CISST_DG_SRCS}
             ${sawRobotIO1394_CISST_DG_HDRS})

set_target_properties (sawRobotIO1394 PROPERTIES
                       VERSION ${sawRobotIO1394_VERSION}
                       FOLDER "sawRobotIO1394")

set (sawRobotIO1394_LINK_LIBRARIES
     Amp1394
     ${cisst_LIBRARIES})

# link rtai lib (may need to add Xenomai support)
if (CISST_HAS_LINUX_RTAI)
  list (APPEND sawRobotIO1394_LINK_LIBRARIES ${RTAI_LIBRARIES})
endif (CISST_HAS_LINUX_RTAI)

target_link_libraries (sawRobotIO1394 PUBLIC
                       ${sawRobotIO1394_LINK_LIBRARIES})

# Install targets for headers and library
install (DIRECTORY "${sawRobotIO1394_SOURCE_DIR}/include/sawRobotIO1394"
                   "${sawRobotIO1394_BINARY_DIR}/include/sawRobotIO1394"
         DESTINATION include
         COMPONENT sawRobotIO1394-dev
         PATTERN .svn EXCLUDE)

install (TARGETS sawRobotIO1394 COMPONENT sawRobotIO1394
         RUNTIME DESTINATION bin
         LIBRARY DESTINATION lib
         ARCHIVE DESTINATION lib)
