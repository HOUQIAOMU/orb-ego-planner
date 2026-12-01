add_library(ego_odometry STATIC src/odometry.cpp)
target_include_directories(ego_odometry PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(ego_odometry PUBLIC Eigen3::Eigen ego_occupancy_headers)
ego_warnings(ego_odometry STRICT)
