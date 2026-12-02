# Tiny-Viewer: Tiny But Powerful Graphic Entity And Object Visualization
# Copyright 2024, the School of Geodesy and Geomatics (SGG), Wuhan University, China
# https://github.com/Unsigned-Long/tiny-viewer.git
#
# Author: Shuolong Chen (shlchen@whu.edu.cn)
# GitHub: https://github.com/Unsigned-Long
#  ORCID: 0000-0002-5283-9057
#
# Purpose: See .h/.hpp file.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
# * Redistributions of source code must retain the above copyright notice,
#   this list of conditions and the following disclaimer.
# * Redistributions in binary form must reproduce the above copyright notice,
#   this list of conditions and the following disclaimer in the documentation
#   and/or other materials provided with the distribution.
# * The names of its contributors can not be
#   used to endorse or promote products derived from this software without
#   specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})

find_package(Eigen3 REQUIRED)
# only PCL's point types / point clouds are used (no visualization, so no VTK)
find_package(PCL REQUIRED COMPONENTS common)
find_package(cereal REQUIRED)
# Iridescence (koide3/iridescence), the OpenGL 4.3 renderer that replaces Pangolin
find_package(iridescence REQUIRED)

aux_source_directory(${CMAKE_CURRENT_SOURCE_DIR}/src/core CORE_SRC_FILES)
aux_source_directory(${CMAKE_CURRENT_SOURCE_DIR}/src/entity ENTITY_SRC_FILES)
aux_source_directory(${CMAKE_CURRENT_SOURCE_DIR}/src/object OBJECT_SRC_FILES)
# the translation units that talk to Iridescence
aux_source_directory(${CMAKE_CURRENT_SOURCE_DIR}/src/backend BACKEND_SRC_FILES)

aux_source_directory(${CMAKE_CURRENT_SOURCE_DIR}/include/tiny-viewer/core CORE_HEADER_FILES)
aux_source_directory(${CMAKE_CURRENT_SOURCE_DIR}/include/tiny-viewer/entity ENTITY_HEADER_FILES)
aux_source_directory(${CMAKE_CURRENT_SOURCE_DIR}/include/tiny-viewer/object OBJECT_HEADER_FILES)

add_library(
        ${LIBRARY_NAME} SHARED
        ${CORE_SRC_FILES} ${ENTITY_SRC_FILES} ${OBJECT_SRC_FILES} ${BACKEND_SRC_FILES}
        ${CORE_HEADER_FILES} ${ENTITY_HEADER_FILES} ${OBJECT_HEADER_FILES}
)

# Eigen's alignment depends on the target ISA, so a class holding fixed-size Eigen members must be
# compiled the same way on both sides of a library boundary:
#  - the entity/viewer code is compiled like its consumers (ctraj, iKalibr: '-march=native');
#  - the back end subclasses Iridescence classes and passes Eigen objects to them, so it is compiled
#    like Iridescence (built without '-march=native' unless BUILD_WITH_MARCH_NATIVE was ON).
# Only plain floats/doubles cross between the two (see src/backend/render_backend.h).
set(TINY_VIEWER_FRONTEND_COMPILE_OPTIONS "-march=native" CACHE STRING
        "compile options of the entity/viewer sources (must match the consumers)")
set(TINY_VIEWER_BACKEND_COMPILE_OPTIONS "" CACHE STRING
        "compile options of the Iridescence back end (must match how Iridescence was built)")
set_source_files_properties(
        ${CORE_SRC_FILES} ${ENTITY_SRC_FILES} ${OBJECT_SRC_FILES}
        PROPERTIES COMPILE_OPTIONS "${TINY_VIEWER_FRONTEND_COMPILE_OPTIONS}"
)
if (TINY_VIEWER_BACKEND_COMPILE_OPTIONS)
    set_source_files_properties(
            ${BACKEND_SRC_FILES}
            PROPERTIES COMPILE_OPTIONS "${TINY_VIEWER_BACKEND_COMPILE_OPTIONS}"
    )
endif ()

target_include_directories(
        ${LIBRARY_NAME} PUBLIC
        # only when building from the source tree
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        # only when using the lib from the install path
        $<INSTALL_INTERFACE:include>
        ${PCL_INCLUDE_DIRS}
)
target_compile_definitions(${LIBRARY_NAME} PUBLIC ${PCL_DEFINITIONS})

target_link_libraries(
        ${LIBRARY_NAME}
        PUBLIC
        Eigen3::Eigen
        cereal::cereal
        ${PCL_LIBRARIES}
        pthread
        # tiny-viewer's public headers do not include Iridescence, but consumers link it through us
        Iridescence::iridescence
)
# find libiridescence (and the other dependencies outside the system paths) at run time
set_target_properties(${LIBRARY_NAME} PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)

# example & smoke test: opens a window with 3 views, see main.cpp
add_executable(${PROJECT_NAME}_prog ${CMAKE_CURRENT_SOURCE_DIR}/main.cpp)
target_compile_options(${PROJECT_NAME}_prog PRIVATE ${TINY_VIEWER_FRONTEND_COMPILE_OPTIONS})
target_link_libraries(
        ${PROJECT_NAME}_prog PRIVATE
        ${LIBRARY_NAME}
)
