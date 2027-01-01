project(lib)

aux_source_directory(RTT src)
aux_source_directory(arm_math src)
aux_source_directory(CmsisView src)

add_library(lib STATIC ${src})
