# The differential harness: Box2D v3.2.0 at a pinned commit, so the
# comparison's tolerances hold, fetched for this harness alone and never
# linked into the library. Its samples, unit tests and benchmarks build
# only when it is the top-level project, so nothing else of it builds. A
# local copy stands in with -DFETCHCONTENT_SOURCE_DIR_BOX2D=<dir>.
include(FetchContent)
FetchContent_Declare(box2d
    GIT_REPOSITORY https://github.com/erincatto/box2d.git
    GIT_TAG 178495ba35695aefe9c321e569d2277f06db3b90) # v3.2.0
FetchContent_MakeAvailable(box2d)
# Maul2D's own flags, so the speed comparison sets two like builds side by
# side. Box2D's results are the same with either.
if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
    target_compile_options(box2d PRIVATE -mavx2 -mfma)
endif()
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
