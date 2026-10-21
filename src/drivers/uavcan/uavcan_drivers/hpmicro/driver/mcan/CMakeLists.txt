include_directories(
    ./include
    )

add_library(uavcan_hpmicro_mcan_driver STATIC
    ./src/uc_hpmicro_mcan.cpp
    ./src/uc_hpmicro_mcan_clock.cpp
    ./src/uc_hpmicro_mcan_thread.cpp
    )

add_dependencies(uavcan_hpmicro_mcan_driver uavcan)

install(DIRECTORY include/uavcan_hpmicro_mcan DESTINATION include)
install(TARGETS uavcan_hpmicro_mcan_driver DESTINATION lib)

# vim: set et ft=cmake fenc=utf-8 ff=unix sts=4 sw=4 ts=4 :)
