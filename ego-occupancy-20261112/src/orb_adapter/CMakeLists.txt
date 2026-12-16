# 模块仅声明自身源码和依赖；公共头文件命名空间保持兼容。
add_library(ego_pose_bridge SHARED src/pose_bridge.cpp)
target_include_directories(ego_pose_bridge PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(ego_pose_bridge PUBLIC Threads::Threads)
ego_warnings(ego_pose_bridge )

# 记录转换与估速可以脱离 ORB-SLAM3 运行。
add_library(ego_orb_tracking src/odometry_frame.cpp src/orb_odometry.cpp)
target_include_directories(ego_orb_tracking PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(ego_orb_tracking PUBLIC ego_odometry ego_pose_bridge ego_occupancy_headers)
ego_warnings(ego_orb_tracking STRICT)

if(EGO_BUILD_ORB)
  add_library(ego_orb_adapter STATIC src/orb_adapter.cpp)
  target_compile_definitions(ego_orb_adapter PRIVATE COMPILEDWITHC11 ELPP_NO_DEFAULT_LOG_FILE)
  target_include_directories(ego_orb_adapter PRIVATE
    "${ORB_SLAM3_ROOT}" "${ORB_SLAM3_ROOT}/include"
    "${ORB_SLAM3_ROOT}/include/CameraModels" "${ORB_SLAM3_ROOT}/Thirdparty/Sophus"
    ${Pangolin_INCLUDE_DIRS})
  target_link_libraries(ego_orb_adapter PUBLIC ego_orb_tracking ego_occupancy_rgbd
                        PRIVATE "${EGO_ORB_CORE}" ${Pangolin_LIBRARIES})
endif()
