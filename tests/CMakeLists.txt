FILE(GLOB TESTS *cpp)

IF(GTest_FOUND)
    ADD_EXECUTABLE(run_tests ${TESTS} ${CMAKE_SOURCE_DIR}/src/cli/parse.cpp)

    TARGET_LINK_LIBRARIES(run_tests
        PRIVATE
        GTest::gtest
        GTest::gtest_main
        fmt::fmt-header-only
        ZLIB::ZLIB
        mcmap_core)
ENDIF()
