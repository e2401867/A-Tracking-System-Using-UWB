cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(dwm1001_rtls)

set(DECA_DIR ${CMAKE_CURRENT_SOURCE_DIR}/third_party/decadriver)
set(PORT_DIR ${CMAKE_CURRENT_SOURCE_DIR}/third_party/decadriver/port)

target_sources(app PRIVATE 


    firmware/tag/src/main.c


    ${DECA_DIR}/deca_device.c
    ${DECA_DIR}/deca_params_init.c
    ${DECA_DIR}/deca_range_tables.c
    ${PORT_DIR}/port_platform_zephyr.c
)

target_include_directories(app PRIVATE 
    firmware/common/include
    ${DECA_DIR}
    ${PORT_DIR}
)