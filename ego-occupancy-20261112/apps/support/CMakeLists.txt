add_library(ego_mapping_options src/options.cpp)
target_include_directories(ego_mapping_options PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")

add_library(ego_odometry_app src/odometry_frame.cpp)
target_include_directories(ego_odometry_app PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(ego_odometry_app PUBLIC ego_odometry ego_pose_bridge)
ego_warnings(ego_odometry_app STRICT)
