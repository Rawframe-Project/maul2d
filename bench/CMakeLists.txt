# The benchmarks: never a CTest gate, because timings are not
# repeatable. They print their timings, read from bench_clock.h.
#
# bench_clock.h reads clock_gettime, which a strict C build declares
# only when asked for POSIX, on systems other than Windows and Darwin
# (WASI included, where CMake does not set UNIX); asked here for every
# target of this folder, Local.cmake's included.
if(NOT WIN32 AND NOT APPLE)
    add_compile_definitions(_POSIX_C_SOURCE=200809L)
endif()

add_executable(${PROJECT_NAME}_bench bench_main.c)
target_link_libraries(${PROJECT_NAME}_bench PRIVATE ${PROJECT_NAME})
maul_apply_flags(${PROJECT_NAME}_bench)

# A library's further benchmarks, if it has any, in bench/Local.cmake,
# so this file stays the same in every library.
include(${CMAKE_CURRENT_SOURCE_DIR}/Local.cmake OPTIONAL)
