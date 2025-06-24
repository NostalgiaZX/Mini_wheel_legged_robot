project(lib)

aux_source_directory(RTT src)

add_library(lib STATIC ${src})
