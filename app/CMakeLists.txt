project(app)
aux_source_directory(. src)
aux_source_directory(./chassis_utility/. src)
add_library(app STATIC ${src})
add_library(app STATIC ${src}
        chassis_parameter/balanced_version.h)
