file(MAKE_DIRECTORY "${MODULE_CONFIG_DIRECTORY}")
file(GLOB MODULE_CONFIG_FILES "${MODULE_CONFIG_SOURCE_DIRECTORY}/*.conf")
foreach(source ${MODULE_CONFIG_FILES})
    get_filename_component(name "${source}" NAME)
    set(destination "${MODULE_CONFIG_DIRECTORY}/${name}")
    if(NOT EXISTS "${destination}")
        configure_file("${source}" "${destination}" COPYONLY)
    endif()
endforeach()

# External trigger mappings are maintained beside the module .conf files. They
# are copied unconditionally so edits take effect without deleting the staged
# copy first.
file(GLOB MODULE_TRIGGER_FILES "${MODULE_CONFIG_SOURCE_DIRECTORY}/*.json")
foreach(source ${MODULE_TRIGGER_FILES})
    get_filename_component(name "${source}" NAME)
    configure_file("${source}" "${MODULE_CONFIG_DIRECTORY}/${name}" COPYONLY)
endforeach()

# The hyperparameter metadata translations live beside the .conf files so the
# client can find them through the same config directory.
file(GLOB MODULE_I18N_FILES "${MODULE_CONFIG_SOURCE_DIRECTORY}/i18n/*.json")
if(MODULE_I18N_FILES)
    file(MAKE_DIRECTORY "${MODULE_CONFIG_DIRECTORY}/i18n")
    foreach(source ${MODULE_I18N_FILES})
        get_filename_component(name "${source}" NAME)
        set(destination "${MODULE_CONFIG_DIRECTORY}/i18n/${name}")
        if(NOT EXISTS "${destination}")
            configure_file("${source}" "${destination}" COPYONLY)
        endif()
    endforeach()
endif()
