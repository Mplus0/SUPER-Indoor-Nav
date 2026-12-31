#!/bin/bash
# Run inside the nav container, after the standard build.
set -eo pipefail
source /ws/devel/setup.bash
vendor=/project/outputs/fastlio/vendor
mkdir -p /ws/lio/src/{fast_lio,livox_ros_driver}
cd /ws/lio
rsync -r --exclude=.git --exclude=doc --exclude=resources "$vendor/fast_lio/" src/fast_lio/
mkdir -p src/fast_lio/{Log,PCD}
# Noetic image lacks eigen_conversions. This revision only includes its unused header.
sed -i '/eigen_conversions/d' src/fast_lio/src/IMU_Processing.hpp src/fast_lio/include/common_lib.h
sed -i '/eigen_conversions/d; s/SET(CMAKE_BUILD_TYPE "Debug")/SET(CMAKE_BUILD_TYPE "Release")/' src/fast_lio/CMakeLists.txt
printf '\nadd_dependencies(fastlio_mapping fast_lio_generate_messages_cpp livox_ros_driver_generate_messages_cpp)\n' >> src/fast_lio/CMakeLists.txt
# Only CustomMsg headers are required to compile the unused Avia callback.
cp -r "$vendor/livox/livox_ros_driver/msg" src/livox_ros_driver/
cat > src/livox_ros_driver/package.xml <<'EOF'
<package format="2"><name>livox_ros_driver</name><version>0.0.1</version>
<description>Livox ROS 1 messages only</description><maintainer email="nav@example.org">nav</maintainer>
<license>MIT</license><buildtool_depend>catkin</buildtool_depend>
<build_depend>message_generation</build_depend><exec_depend>message_runtime</exec_depend><depend>std_msgs</depend></package>
EOF
cat > src/livox_ros_driver/CMakeLists.txt <<'EOF'
cmake_minimum_required(VERSION 3.0)
project(livox_ros_driver)
find_package(catkin REQUIRED COMPONENTS std_msgs message_generation)
add_message_files(FILES CustomMsg.msg CustomPoint.msg)
generate_messages(DEPENDENCIES std_msgs)
catkin_package(CATKIN_DEPENDS message_runtime std_msgs)
EOF
ln -sfn /project/docker/fastlio/sim src/duplex_lio
catkin_make -j2 -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=OFF
