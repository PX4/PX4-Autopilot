############################################################################
#
#   Copyright (c) 2025 PX4 Development Team. All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
# 1. Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
# 2. Redistributions in binary form must reproduce the above copyright
#    notice, this list of conditions and the following disclaimer in
#    the documentation and/or other materials provided with the
#    distribution.
# 3. Neither the name PX4 nor the names of its contributors may be
#    used to endorse or promote products derived from this software
#    without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
# OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
# AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#
############################################################################

project(px4_gz_plugins)

if(NOT DEFINED ENV{GZ_DISTRO} OR NOT "$ENV{GZ_DISTRO}"  STREQUAL "harmonic")
    find_package(gz-transport NAMES gz-transport gz-transport15 gz-transport14 gz-transport13)
    find_package(gz-sim NAMES gz-sim gz-sim10 gz-sim9 gz-sim8)
    find_package(gz-sensors NAMES gz-sensors gz-sensors10 gz-sensors9 gz-sensors8)
    find_package(gz-plugin NAMES gz-plugin gz-plugin4 gz-plugin3 gz-plugin2 COMPONENTS register)
else()
    find_package(gz-transport NAMES gz-transport13)
    find_package(gz-sim NAMES gz-sim8)
    find_package(gz-sensors NAMES gz-sensors8)
    find_package(gz-plugin NAMES gz-plugin2 COMPONENTS register)
endif()

if (gz-transport_FOUND)
    # gcc-15 + libstdc++ emits spurious -Wmaybe-uninitialized inside
    # gz-transport15's FullyQualifiedTopic::FullTopic() (std::optional<string>).
    # Keep warning visible but don't make it fatal. will probably be fixed by gazebo in the future
    if (CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_GREATER_EQUAL 15
        AND gz-transport_VERSION VERSION_GREATER_EQUAL 15)
        add_compile_options(-Wno-error=maybe-uninitialized)
    endif()
    if (gz-transport_VERSION VERSION_LESS "15")
        set(GZ_TRANSPORT_TARGET "gz-transport${gz-transport_VERSION_MAJOR}::gz-transport${gz-transport_VERSION_MAJOR}")
        set(GZ_SIM_TARGET "gz-sim${gz-sim_VERSION_MAJOR}::gz-sim${gz-sim_VERSION_MAJOR}")
        set(GZ_SENSORS_TARGET "gz-sensors${gz-sensors_VERSION_MAJOR}::gz-sensors${gz-sensors_VERSION_MAJOR}")
        set(GZ_PLUGIN_TARGET "gz-plugin${gz-plugin_VERSION_MAJOR}::gz-plugin${gz-plugin_VERSION_MAJOR}")
    else()
        set(GZ_TRANSPORT_TARGET "gz-transport::gz-transport")
        set(GZ_SIM_TARGET "gz-sim::gz-sim")
        set(GZ_SENSORS_TARGET "gz-sensors::gz-sensors")
        set(GZ_PLUGIN_TARGET "gz-plugin::gz-plugin")
    endif()
    # Create a flat output directory for all plugin libraries
    set(PX4_GZ_PLUGIN_OUTPUT_DIR "${CMAKE_CURRENT_BINARY_DIR}" CACHE PATH "Directory for all Gazebo plugin libraries")
    file(MAKE_DIRECTORY ${PX4_GZ_PLUGIN_OUTPUT_DIR})
    set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${PX4_GZ_PLUGIN_OUTPUT_DIR})
    # On Windows a plugin DLL is a runtime artifact: keep it out of the top-level runtime directory
    set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${PX4_GZ_PLUGIN_OUTPUT_DIR})
    set(CMAKE_RUNTIME_OUTPUT_DIRECTORY_DEBUG ${PX4_GZ_PLUGIN_OUTPUT_DIR})
    set(CMAKE_RUNTIME_OUTPUT_DIRECTORY_RELEASE ${PX4_GZ_PLUGIN_OUTPUT_DIR})

    # Windows: these are DLLs for Gazebo, which does not have the POSIX functions of px4.exe
    if (WIN32)
        link_libraries(px4_windows_posix)
    endif()

    # Add our plugins as subdirectories
    add_subdirectory(template_plugin)
    add_subdirectory(gstreamer)
    add_subdirectory(moving_platform_controller)
    add_subdirectory(generic_motor)
    add_subdirectory(buoyancy)
    add_subdirectory(spacecraft_thruster)
    add_subdirectory(motor_failure)
    add_subdirectory(airspeed)

    set(px4_gz_plugin_targets MovingPlatformController TemplatePlugin GenericMotorModelPlugin BuoyancySystemPlugin SpacecraftThrusterModelPlugin MotorFailurePlugin AirSpeedPlugin)

    # The optical flow plugin needs OpenCV, which the Gazebo environment for
    # Windows does not bring along. Elsewhere the plugin stops the build without it.
    find_package(OpenCV QUIET COMPONENTS core imgproc)
    if (OpenCV_FOUND OR NOT WIN32)
        add_subdirectory(optical_flow)
        list(APPEND px4_gz_plugin_targets OpticalFlowSystem)
    else()
        message(STATUS "OpenCV not found: the Gazebo optical flow plugin (OpticalFlowSystem) is not built")
    endif()

    if (TARGET GstCameraSystem)
        list(APPEND px4_gz_plugin_targets GstCameraSystem)
    endif()

    # Windows: Gazebo runs inside the ruby.exe that runs the gz command line
    # tool, and ruby.exe reads paths in the ANSI code page, while px4 and its
    # startup scripts use UTF-8 (platforms/posix/src/px4/windows/utf8.manifest).
    # Make a copy of ruby.exe with that manifest merged into its own, which
    # gz_env.sh runs gz with, so that Gazebo opens files in a path that isn't
    # ASCII. mt.exe comes with the Windows SDK, next to rc.exe.
    if (WIN32)
        find_program(PX4_GZ_RUBY_EXE ruby)
        get_filename_component(windows_sdk_bin_dir "${CMAKE_RC_COMPILER}" DIRECTORY)
        find_program(PX4_MT_EXE mt HINTS "${windows_sdk_bin_dir}")
        if (PX4_GZ_RUBY_EXE AND PX4_MT_EXE)
            set(px4_gz_ruby ${PX4_BINARY_DIR}/gz_ruby/ruby.exe)
            set(px4_manifest ${PX4_SOURCE_DIR}/platforms/posix/src/px4/windows/utf8.manifest)
            add_custom_command(OUTPUT ${px4_gz_ruby}
                COMMAND ${CMAKE_COMMAND} -E make_directory ${PX4_BINARY_DIR}/gz_ruby
                COMMAND ${CMAKE_COMMAND} -E copy ${PX4_GZ_RUBY_EXE} ${px4_gz_ruby}
                COMMAND ${PX4_MT_EXE} -nologo -manifest ${px4_manifest} "-updateresource:${px4_gz_ruby}$<SEMICOLON>#1"
                DEPENDS ${PX4_GZ_RUBY_EXE} ${px4_manifest}
                COMMENT "Copying ruby.exe for Gazebo, with UTF-8 as its code page"
            )
            add_custom_target(px4_gz_ruby DEPENDS ${px4_gz_ruby})
            list(APPEND px4_gz_plugin_targets px4_gz_ruby)
        else()
            message(STATUS "ruby.exe or mt.exe not found: Gazebo reads paths in the ANSI code page")
        endif()
    endif()

    # Add an alias target for each plugin
    add_custom_target(px4_gz_plugins ALL DEPENDS ${px4_gz_plugin_targets})
endif()
