# The following five lines of boilerplate have to be in your project's
# CMakeLists in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.22)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(star_tsp_bridge)

# lwIP default ARP_TABLE_SIZE=10 is too small for our batch scan (8 concurrent
# connects).  Increasing to 24 prevents ARP entries from being evicted between
# the TCP handshake completing and etharp_find_addr() being called.
idf_component_get_property(lwip_component lwip COMPONENT_LIB)
if(lwip_component)
    target_compile_definitions(${lwip_component} PRIVATE ARP_TABLE_SIZE=24)
endif()
