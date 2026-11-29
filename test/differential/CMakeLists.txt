# The differential harness: Box2D v3.1.1 at a pinned commit, so the
# comparison's tolerances hold, fetched for this harness alone and never
# linked into the library. Its samples, unit tests and benchmarks build
# only when it is the top-level project, so nothing else of it builds. A
# local copy stands in with -DFETCHCONTENT_SOURCE_DIR_BOX2D=<dir>.
include(FetchContent)
FetchContent_Declare(box2d
    GIT_REPOSITORY https://github.com/erincatto/box2d.git
    GIT_TAG 8c661469c9507d3ad6fbd2fea3f1aa71669c2fe3) # v3.1.1
# AVX2, as Maul2D picks on the same machine, so the speed comparison
# sets the two libraries' best builds side by side. Box2D's results are
# the same on every SIMD path.
if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
    set(BOX2D_AVX2 ON CACHE BOOL "" FORCE)
endif()
FetchContent_MakeAvailable(box2d)
find_package(Threads REQUIRED)

# differential compares results and is the test; differential_speed times
# the two libraries and is run by hand (docs/internals/performance.md).
foreach(harness differential differential_speed)
    if(harness STREQUAL "differential")
        add_executable(${harness} differential.c)
    else()
        add_executable(${harness} speed.c)
    endif()
    target_sources(${harness} PRIVATE maul_side.c box2d_side.c task_pool.c)
    maul_apply_flags(${harness})
    target_link_libraries(${harness} PRIVATE ${PROJECT_NAME} box2d::box2d Threads::Threads)
    # Box2D's headers as system ones, so the family's warnings stay on this
    # harness's code and off Box2D's inline functions.
    target_include_directories(${harness} SYSTEM PRIVATE
                               $<TARGET_PROPERTY:box2d,INTERFACE_INCLUDE_DIRECTORIES>)
endforeach()
add_test(NAME differential COMMAND differential)
set_tests_properties(differential PROPERTIES LABELS differential)
