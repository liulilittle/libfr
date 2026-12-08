cmake_minimum_required(VERSION 3.16)
project(libfr C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

add_library(fr STATIC
    src/fr_grid.c
    src/fr_core.c
    src/fr_fast.c
    src/fr_search.c
    src/fr_jps.c
    src/fr_bidir.c
    src/fr_cstar.c
    src/fr_dstar.c
    src/fr_bstar.c
    src/fr_api.c
)
target_include_directories(fr PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
if(MSVC)
    target_compile_options(fr PRIVATE /W4)
else()
    target_compile_options(fr PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(UNIX)
    find_package(Threads REQUIRED)
    target_link_libraries(fr PUBLIC Threads::Threads m)
endif()

option(FR_BUILD_TESTS "Build the test executables" ON)
option(FR_BUILD_BENCH "Build the benchmark executable" ON)

if(FR_BUILD_TESTS)
    enable_testing()
    add_executable(test_fr tests/test_fr.c)
    target_link_libraries(test_fr PRIVATE fr)
    add_test(NAME correctness COMMAND test_fr)

    if(UNIX)
        add_executable(test_mt tests/test_mt.c)
        target_link_libraries(test_mt PRIVATE fr)
        add_test(NAME concurrency COMMAND test_mt)

        # The seqlock probe includes fr_fast.c to reach the file-local snapshot
        # routine, so it must not also link fr_fast.o through the library.
        add_executable(test_seqlock tests/test_seqlock.c
            src/fr_grid.c src/fr_core.c src/fr_search.c src/fr_jps.c
            src/fr_bidir.c src/fr_cstar.c src/fr_dstar.c src/fr_bstar.c
            src/fr_api.c)
        target_include_directories(test_seqlock PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
        target_link_libraries(test_seqlock PRIVATE Threads::Threads m)
        target_compile_options(test_seqlock PRIVATE -Wall -Wextra -Wpedantic)
        add_test(NAME seqlock COMMAND test_seqlock)
    endif()
endif()

if(FR_BUILD_BENCH)
    add_executable(bench_fr bench/bench_fr.c)
    target_link_libraries(bench_fr PRIVATE fr)
endif()
