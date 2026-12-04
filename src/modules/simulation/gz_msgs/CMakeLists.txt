############################################################################
#
#   Copyright (c) 2025 PX4 Development Team. All rights reserved.
#
############################################################################

# Find required packages
if (WIN32)
    # protobuf's own CMake package: only its targets carry what a protobuf
    # DLL (such as conda-forge's) needs, the PROTOBUF_USE_DLLS definition
    set(protobuf_MODULE_COMPATIBLE ON)
    find_package(Protobuf CONFIG QUIET)
endif()
if (NOT Protobuf_FOUND)
    find_package(Protobuf)
endif()

if (Protobuf_FOUND)
    # Generate protobuf messages
    file(GLOB MSGS_PROTOS "${CMAKE_CURRENT_SOURCE_DIR}/*.proto")
    PROTOBUF_GENERATE_CPP(PROTO_SRCS PROTO_HDRS ${MSGS_PROTOS})

    # Create library
    add_library(px4_gz_msgs STATIC
        ${PROTO_SRCS}
        ${PROTO_HDRS}
    )

    # Disable double-promotion warning for protobuf-generated code
    target_compile_options(px4_gz_msgs PRIVATE -Wno-double-promotion)
    # recent protoc output uses offsetof on its message classes
    target_compile_options(px4_gz_msgs PRIVATE -Wno-invalid-offsetof)

    target_include_directories(px4_gz_msgs
        PUBLIC
            ${CMAKE_CURRENT_BINARY_DIR}
            ${Protobuf_INCLUDE_DIRS}
    )
    if (WIN32 AND TARGET protobuf::libprotobuf)
        target_link_libraries(px4_gz_msgs PUBLIC protobuf::libprotobuf)
    else()
        target_link_libraries(px4_gz_msgs PUBLIC ${PROTOBUF_LIBRARIES})
    endif()
    if (Protobuf_VERSION VERSION_LESS "3.8")
        target_compile_options(px4_gz_msgs PRIVATE -Wno-error=float-equal)
    endif()

    # Export the binary dir for other modules
    set(PX4_GZ_MSGS_BINARY_DIR ${CMAKE_CURRENT_BINARY_DIR} CACHE INTERNAL "")
endif()
