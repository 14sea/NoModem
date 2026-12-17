set(repo ${CMAKE_CURRENT_LIST_DIR}/../../..)

# The boot and the lab console (app_main.c, on apps/lab_shell.c) and the attach (attach20.c).
idf_component_register(SRCS "app_main.c" "attach20.c" "../../lab_shell.c"
                       INCLUDE_DIRS "." "../.."
                       REQUIRES esp_sdr sdr_os lte_ue lte_phy lte20)
target_include_directories(${COMPONENT_LIB} PRIVATE ${repo}/components/lte_phy ${repo}/components/lte_ue)

# The build stamp (apps/build_stamp.cmake): <build dir>/build_stamp/build_stamp.h, given to app_main.c.
set(stamp_h ${CMAKE_BINARY_DIR}/build_stamp/build_stamp.h)
add_custom_target(lte_build_stamp
  COMMAND ${CMAKE_COMMAND} -DSRC_DIR=${repo} -DOUT=${stamp_h}
          -P ${repo}/apps/build_stamp.cmake
  BYPRODUCTS ${stamp_h}
  COMMENT "Refreshing the build stamp")
add_dependencies(${COMPONENT_LIB} lte_build_stamp)
set_source_files_properties(app_main.c PROPERTIES COMPILE_OPTIONS "-include;${stamp_h}"
                                                  OBJECT_DEPENDS ${stamp_h})
