add_library(ego_mapping_options src/options.cpp src/terminal_plan_input.cpp)
target_include_directories(ego_mapping_options PUBLIC
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
  "${PROJECT_SOURCE_DIR}/src/camera/include")
