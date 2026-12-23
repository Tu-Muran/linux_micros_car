
cmake_minimum_required(VERSION 3.14)
project(mybot_navigation2)

set(mybot_navigation2_MAJOR_VERSION 0)
set(mybot_navigation2_MINOR_VERSION 0)
set(mybot_navigation2_PATCH_VERSION 0)
set(mybot_navigation2_VERSION
  ${mybot_navigation2_MAJOR_VERSION}.${mybot_navigation2_MINOR_VERSION}.${mybot_navigation2_PATCH_VERSION})

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ================= 查找依赖 ====================
find_package(ament_cmake REQUIRED)

# ================= 安装资源文件 ====================
install(
  DIRECTORY
    launch
    config
    maps
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
