cmake_minimum_required(VERSION 3.5)

#SET(CMAKE_C_COMPILER /opt/gcc-linaro-6.5.0-2018.12-x86_64_aarch64-linux-gnu/bin/aarch64-linux-gnu-gcc)
#SET(CMAKE_CXX_COMPILER /opt/gcc-linaro-6.5.0-2018.12-x86_64_aarch64-linux-gnu/bin/aarch64-linux-gnu-g++)

project(hobot_stereonet_new) # Project name

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3 -fsee -fomit-frame-pointer -fno-signed-zeros -fno-math-errno -funroll-loops")
set(CMAKE_BUILD_TYPE "Release")

include_directories(
        include/
)

find_package(OpenCV)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(message_filters REQUIRED)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(SYS_ROOT ${CMAKE_SYSROOT})
message("PREFIX_PATH is " ${PREFIX_PATH})
message("SYS_ROOT is " ${SYS_ROOT})

set(PCL_INCLUDE_DIRS /usr/include/pcl-1.12/
                     /usr/include/eigen3/  
                     /opt/ros/humble/include/
                     /opt/ros/humble/include/pcl_conversions/
                     /opt/ros/humble/include/message_filters/
                     /opt/ros/humble/include/pcl_msgs/)
set(PCL_LIBRARIES 
pcl_common
pcl_kdtree
pcl_octree
pcl_search
pcl_sample_consensus
pcl_filters
pcl_io
pcl_features
pcl_ml
pcl_segmentation
pcl_visualization
pcl_surface
pcl_registration
pcl_keypoints
pcl_tracking
pcl_recognition
pcl_stereo
pcl_apps
pcl_outofcore
pcl_people)

include_directories(
        ${OpenCV_INCLUDE_DIRS}
        ${rclcpp_INCLUDE_DIRS}
        ${cv_bridge_INCLUDE_DIRS}/cv_bridge/
        ${PCL_INCLUDE_DIRS}
        /usr/include
        # /horizon_x5/1016/hbre/include
        /horizon_x5/1014/hbre/include
)

include_directories(${SYS_ROOT}/usr/include)

link_directories(
#   /usr/lib/hbbpu/
  /usr/lib/
  /usr/hobot/lib/
  /usr/lib/aarch64-linux-gnu/
  /horizon_x5/1014/hbre/lib
  /horizon_x5/1014/hbre/hobot/lib
  /horizon_x5/1016/hbre/lib
  /horizon_x5/1016/hbre/hobot/lib
  /usr/lib/hbmedia
  /opt/ros/humble/lib
)

set(DNN_LIBS "")
set(ALOG_LIBRARY alog)
if(EXISTS "/usr/hobot/lib/libalog.so.1")
    set(ALOG_LIBRARY "/usr/hobot/lib/libalog.so.1")
endif()

if(PLATFORM_S100)
    message("hobot_stereonet build platform S100")
    add_definitions(-DPLATFORM_S100)
    list(APPEND DNN_LIBS dnn ucp hbucp)
else()
    message("hobot_stereonet build platform X5")
    add_definitions(-DPLATFORM_X5)
    list(APPEND DNN_LIBS dnn cnn_intf hbrt_bayes_aarch64)
endif()

#include_directories(
#        platform_private/x5/
#        platform_private/x5/dnn
#        platform_private/s100/
#)

add_executable(
        stereonet_model_node
        src/stereonet_component.cpp
        src/stereonet_process.cpp
        src/image_conversion.cpp
        src/reference_visualization.cpp
        src/node.cpp
)

target_link_libraries(stereonet_model_node
        ${rclcpp_LIBRARIES}
        ${sensor_msgs_LIBRARIES}
        ${OpenCV_LIBRARIES}
        #opencv_world
        ${ALOG_LIBRARY}
        gflags
        ${DNN_LIBS}
        pthread
        ${PCL_LIBRARIES})

ament_target_dependencies(stereonet_model_node
        rclcpp
        rclcpp_components
        cv_bridge
        std_msgs
        sensor_msgs
        message_filters)

add_library(stereonet_model SHARED
        src/stereonet_component.cpp
        src/stereonet_process.cpp
        src/image_conversion.cpp
        src/reference_visualization.cpp
        )

ament_target_dependencies(stereonet_model
        rclcpp
        rclcpp_components
        cv_bridge
        std_msgs
        sensor_msgs
        message_filters)

target_link_libraries(stereonet_model
        ${rclcpp_LIBRARIES}
        ${sensor_msgs_LIBRARIES}
        ${OpenCV_LIBRARIES}
        #opencv_world
        ${ALOG_LIBRARY}
        gflags
        ${DNN_LIBS}
        pthread
        ${PCL_LIBRARIES})

rclcpp_components_register_node(stereonet_model
        PLUGIN "stereonet::StereoNetNode"
        EXECUTABLE stereonet_model_component_node)


add_executable(
        stereonet_model_sub_node
        src/stereonet_intra_sub.cpp
        src/stereonet_sub_node.cpp
)
ament_target_dependencies(
        stereonet_model_sub_node
        rclcpp
        rclcpp_components
        std_msgs
        sensor_msgs
        cv_bridge
        message_filters)

target_link_libraries(stereonet_model_sub_node
        ${rclcpp_LIBRARIES}
        ${sensor_msgs_LIBRARIES}
        ${OpenCV_LIBRARIES}
        pthread)

add_library(
        stereonet_model_intra_sub SHARED
        src/stereonet_intra_sub.cpp
)
ament_target_dependencies(stereonet_model_intra_sub
        rclcpp
        rclcpp_components
        std_msgs
        sensor_msgs
        cv_bridge
        message_filters)

target_link_libraries(stereonet_model_intra_sub
        ${rclcpp_LIBRARIES}
        ${sensor_msgs_LIBRARIES}
        ${OpenCV_LIBRARIES}
        pthread)


rclcpp_components_register_node(stereonet_model_intra_sub
        PLUGIN "stereonet::StereoNetSubNode"
        EXECUTABLE stereonet_model_intra_sub_node)

add_executable(
        data_collection
        src/data_collection.cpp
)

ament_target_dependencies(data_collection
        rclcpp
        rclcpp_components
        cv_bridge
        std_msgs
        sensor_msgs)

target_link_libraries(data_collection
        ${rclcpp_LIBRARIES}
        ${sensor_msgs_LIBRARIES}
        ${OpenCV_LIBRARIES}
        pthread)

install(
        TARGETS stereonet_model_node stereonet_model_intra_sub_node data_collection
        RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
        TARGETS stereonet_model stereonet_model_intra_sub
        RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
        config/
        DESTINATION share/${PROJECT_NAME}/config/
        )

install(DIRECTORY
        launch
        DESTINATION share/${PROJECT_NAME}/
        )

install(DIRECTORY
        data/
        DESTINATION share/${PROJECT_NAME}/data/
        )

install(PROGRAMS
        script/start_hobot_stereonet_new.sh
        script/stereonet_live_viewer.py
        script/record_stereonet_outputs.sh
        DESTINATION lib/${PROJECT_NAME}
        )

if(BUILD_TESTING)
  find_package(ament_cmake_gtest QUIET)
  if(ament_cmake_gtest_FOUND)
    ament_add_gtest(test_reference_visualization
      test/test_reference_visualization.cpp
      src/reference_visualization.cpp
    )
    target_include_directories(test_reference_visualization PRIVATE
      ${PROJECT_SOURCE_DIR}/include
      ${OpenCV_INCLUDE_DIRS}
    )
    target_link_libraries(test_reference_visualization ${OpenCV_LIBRARIES})
  else()
    message(WARNING "ament_cmake_gtest not found, skipping test_reference_visualization")
  endif()
endif()

ament_package()        
