# The differential harness: Box2D v3.1.1 at a pinned commit, so the
# comparison's tolerances hold, fetched for this harness alone and never
# linked into the library. Its samples, unit tests and benchmarks build
# only when it is the top-level project, so nothing else of it builds. A
# local copy stands in with -DFETCHCONTENT_SOURCE_DIR_BOX2D=<dir>.
include(FetchContent)
FetchContent_Declare(box2d
    GIT_REPOSITORY https://github.com/erincatto/box2d.git
    GIT_TAG 8c661469c9507d3ad6fbd2fea3f1aa71669c2fe3) # v3.1.1
FetchContent_MakeAvailable(box2d)

add_executable(differential differential.c maul_side.c box2d_side.c)
maul_apply_flags(differential)
target_link_libraries(differential PRIVATE ${PROJECT_NAME} box2d::box2d)
# Box2D's headers as system ones, so the family's warnings stay on this
# harness's code and off Box2D's inline functions.
target_include_directories(differential SYSTEM PRIVATE
                           $<TARGET_PROPERTY:box2d,INTERFACE_INCLUDE_DIRECTORIES>)
add_test(NAME differential COMMAND differential)
set_tests_properties(differential PROPERTIES LABELS differential)
