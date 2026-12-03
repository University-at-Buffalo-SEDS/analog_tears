cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME analog_tears)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/ad7193.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/htfp_app.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/htfp_board.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/htfp_codec.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/htfp_logic.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/rfd_sik.c
)

# The radio profile both ends check (config/rfd-profile.json) as a header.
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(RFD_PROFILE_JSON ${CMAKE_CURRENT_SOURCE_DIR}/../config/rfd-profile.json)
set(RFD_PROFILE_DIR ${CMAKE_CURRENT_BINARY_DIR}/generated)
file(MAKE_DIRECTORY ${RFD_PROFILE_DIR})
add_custom_command(
    OUTPUT ${RFD_PROFILE_DIR}/rfd_profile.h
    COMMAND Python3::Interpreter ${CMAKE_CURRENT_SOURCE_DIR}/scripts/rfd_profile.py
            ${RFD_PROFILE_JSON} ${RFD_PROFILE_DIR}/rfd_profile.h
    DEPENDS ${RFD_PROFILE_JSON} ${CMAKE_CURRENT_SOURCE_DIR}/scripts/rfd_profile.py
    COMMENT "Generating rfd_profile.h from config/rfd-profile.json")
add_custom_target(rfd_profile DEPENDS ${RFD_PROFILE_DIR}/rfd_profile.h)
add_dependencies(${CMAKE_PROJECT_NAME} rfd_profile)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${RFD_PROFILE_DIR}
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
