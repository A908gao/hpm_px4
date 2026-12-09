include(${PX4_SOURCE_DIR}/platforms/nuttx/cmake/hpm_sdk.cmake)

# Keep XPI NOR MTD support enabled for the Sekorm board.
add_compile_definitions(USE_XPI_MTD)
