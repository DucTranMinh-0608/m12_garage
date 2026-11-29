cmake_minimum_required(VERSION 3.8)
project(m12_slam CXX)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)

# posegraph_dump (Phase 4): đọc <prefix>.posegraph/.data của slam_toolbox bằng chính thư viện Karto của
# slam_toolbox, xuất tư thế đã tối ưu, scan thô và cạnh đồ thị ra CSV cho evaluate.py.
find_package(slam_toolbox REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)     # karto_sdk/Mapper.h include header lifecycle node
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED COMPONENTS serialization)
find_package(TBB REQUIRED)
find_library(KARTO_LIBRARY kartoSlamToolbox HINTS ${slam_toolbox_DIR}/../../../lib REQUIRED)

add_executable(posegraph_dump src/posegraph_dump.cpp)
# Header của slam_toolbox/Eigen là của hệ thống: không báo cảnh báo của chúng.
target_include_directories(posegraph_dump SYSTEM PRIVATE ${slam_toolbox_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIRS})
target_link_libraries(posegraph_dump rclcpp_lifecycle::rclcpp_lifecycle ${KARTO_LIBRARY}
                      Boost::serialization TBB::tbb)
install(TARGETS posegraph_dump DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})

# PROGRAMS để --symlink-install tạo symlink tới file nguồn.
install(PROGRAMS scripts/drive_route.py scripts/trajectory_logger.py scripts/save_map.sh
                 scripts/b2_geometry.py scripts/gt_map_from_sdf.py scripts/evaluate.py
                 scripts/export_map.py scripts/initial_pose.py
                 scripts/change_cars.py scripts/smoke_test.py
        DESTINATION lib/${PROJECT_NAME})

ament_package()
