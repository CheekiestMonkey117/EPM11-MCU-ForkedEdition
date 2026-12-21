add_library(usermod_fpga INTERFACE)

target_sources(usermod_fpga INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}/fpga.c
    ${CMAKE_CURRENT_LIST_DIR}/modfpga.c
)

target_include_directories(usermod_fpga INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}
)

target_link_libraries(usermod INTERFACE usermod_fpga)
