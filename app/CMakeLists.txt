project(app)
aux_source_directory(. src)
add_library(app STATIC ${src}
        chassis_parameter/regional_gold.h)
