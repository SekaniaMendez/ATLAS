# ATLAS applications

add_executable(atlas_slam_demo slam_demo/atlas_slam_demo.cpp)
target_link_libraries(atlas_slam_demo PRIVATE atlas_core)

add_executable(atlas_calibration_export calibration_export/atlas_calibration_export.cpp)
target_link_libraries(atlas_calibration_export PRIVATE atlas_core)

add_executable(atlas_capture capture/atlas_capture.cpp)
add_executable(atlas_dense capture/atlas_dense.cpp)
target_link_libraries(atlas_dense PRIVATE atlas_core Eigen3::Eigen)
target_include_directories(atlas_dense PRIVATE
  ${PROJECT_SOURCE_DIR}/core/slam/src ${PROJECT_SOURCE_DIR}/core/preprocessing/src)
if(TARGET atlas_ui_stream)
  target_link_libraries(atlas_capture PRIVATE atlas_ui_stream)
  target_compile_definitions(atlas_capture PRIVATE ATLAS_HAS_UI_STREAM=1)
else()
  target_link_libraries(atlas_capture PRIVATE atlas_core)
endif()

# ----------------------------
# Livox probe
# ----------------------------
# Only build this app when Livox support is enabled.
if(ATLAS_ENABLE_LIVOX)
  add_executable(atlas_livox_probe
    livox_probe/atlas_livox_probe.cpp
  )

  target_link_libraries(atlas_livox_probe
    PRIVATE
      atlas_livox
      livox_lidar_sdk_shared
  )

  if(TARGET atlas_ui_stream)
    target_link_libraries(atlas_livox_probe PRIVATE atlas_ui_stream)
    target_compile_definitions(atlas_livox_probe PRIVATE ATLAS_HAS_UI_STREAM=1)
  endif()
endif()

# ----------------------------
# UI streaming demo
# ----------------------------
if(TARGET atlas_ui_stream)
  add_executable(atlas_geometry_preview geometry_preview/atlas_geometry_preview.cpp)
  target_link_libraries(atlas_geometry_preview PRIVATE atlas_ui_stream)
  add_executable(atlas_ui_demo
    ui_demo/atlas_ui_demo.cpp
  )
  target_link_libraries(atlas_ui_demo PRIVATE atlas_ui_stream)
endif()

# Receives timestamp-associated RGB and measured vertices from the offline replay driver.
add_executable(atlas_photo_replay photo_replay/atlas_photo_replay.cpp)
target_include_directories(atlas_photo_replay PRIVATE ${PROJECT_SOURCE_DIR}/core/slam/src)
target_link_libraries(atlas_photo_replay PRIVATE atlas_core)
