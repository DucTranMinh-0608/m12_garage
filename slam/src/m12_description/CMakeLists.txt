cmake_minimum_required(VERSION 3.8)
project(m12_description NONE)

find_package(ament_cmake REQUIRED)

# Gốc repo m12_garage (slam/src/m12_description -> ../../..). Launch đọc thẳng worlds/, models/,
# config/ ở đây, không chép, không sửa. Dời repo thì build lại, hoặc đặt M12_GARAGE_ROOT bằng tay.
get_filename_component(M12_REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../.." REALPATH)
foreach(_p worlds/parking.sdf config/gui.config models)
  if(NOT EXISTS "${M12_REPO_ROOT}/${_p}")
    message(FATAL_ERROR "Không thấy ${M12_REPO_ROOT}/${_p}: m12_description phải nằm ở slam/src/ của repo m12_garage")
  endif()
endforeach()

install(DIRECTORY config launch rviz urdf DESTINATION share/${PROJECT_NAME})

# PROGRAMS để --symlink-install tạo symlink tới file nguồn.
install(PROGRAMS scripts/gz_guard.py scripts/scan_decimator.py scripts/spawn_robot.py DESTINATION lib/${PROJECT_NAME})

# Đặt M12_GARAGE_ROOT khi source install/setup.bash.
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.dsv.in")

ament_package()
