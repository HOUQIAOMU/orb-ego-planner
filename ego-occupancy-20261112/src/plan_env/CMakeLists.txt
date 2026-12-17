# 模块仅声明自身源码和依赖；公共头文件命名空间保持兼容。
add_library(ego_occupancy_headers INTERFACE)
target_include_directories(ego_occupancy_headers INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/include")

add_library(ego_occupancy STATIC src/map.cpp src/io.cpp)
target_link_libraries(ego_occupancy PUBLIC ego_occupancy_headers Eigen3::Eigen Threads::Threads)
ego_warnings(ego_occupancy )

# 纯地图目标保持独立，启用 RGB-D 时才构建深度投影和建图线程。
if(EGO_BUILD_RGBD)
  add_library(ego_occupancy_rgbd STATIC src/depth.cpp src/worker.cpp)
  target_link_libraries(ego_occupancy_rgbd PUBLIC ego_occupancy ego_odometry ego_camera_model)
  ego_warnings(ego_occupancy_rgbd)
endif()
