if("$ENV{ROS_VERSION}" EQUAL 2)
  cmake_minimum_required(VERSION 3.8)
  project(openai_ros)

  find_package(ament_cmake REQUIRED)
  find_package(ament_cmake_python REQUIRED)
  find_package(rosidl_default_generators REQUIRED)
  find_package(std_msgs REQUIRED)

  rosidl_generate_interfaces(${PROJECT_NAME}
    msg/StringArray.msg
    srv/Embedding.srv
    srv/Completion.srv
    srv/ChatCompletions.srv
    srv/AudioSpeech.srv
    srv/GenerateImage.srv
    DEPENDENCIES std_msgs
  )

  # openai_ros is not a JSK package, so it doesn't use
  # jsk_ros1_ros2_compat: openai==3.60.0 (requirements.txt) is a plain pip
  # install into the ambient Python environment, same as ROS1's
  # pip_requirements export, not an isolated venv.
  install(PROGRAMS scripts/openai_node.py scripts/ros1_node.py scripts/ros2_node.py scripts/impl.py
    DESTINATION lib/${PROJECT_NAME}
  )

  ament_export_dependencies(rosidl_default_runtime)
  ament_package()

else() # if("$ENV{ROS_VERSION}" EQUAL 2)
cmake_minimum_required(VERSION 3.0.2)
project(openai_ros)

find_package(catkin REQUIRED COMPONENTS
   catkin_virtualenv REQUIRED
   rospy
   std_msgs
   message_generation
)

catkin_python_setup()

add_message_files(
  FILES
  StringArray.msg
)

add_service_files(
  FILES
  Embedding.srv
  Completion.srv
  ChatCompletions.srv
  AudioSpeech.srv
  GenerateImage.srv
)

generate_messages(
  DEPENDENCIES
  std_msgs
)

catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES openai_ros
   CATKIN_DEPENDS message_runtime
#  DEPENDS system_lib
)

# openai>=0.11.0 Python module requries >= Python3.7.1 (latest openai module that works on Python3.6 was 0.10.5 (2021/10/2)
# openai==1.58.1 Python module requires >= Python3.8 (2025/1/9)
# openai's own Requires-Python crept up release over release; requirements.txt
# now pins openai==2.0.0 (needs >=3.8) for python3.8/3.9 interpreters and
# openai==3.60.0 (needs >=3.10) for python3.10+, via a python_version marker
# -- see requirements.txt's own comment for the version history (2026-11-30)
# check if python3.8 or later executable found
find_program(PYTHON3_PROGRAM NAMES python3.12 python3.11 python3.10 python3.9 python3.8)
get_filename_component(PYTHON3_PROGRAM_NAME ${PYTHON3_PROGRAM} NAME)

if(PYTHON3_PROGRAM)
  message(STATUS "Python executable found: ${PYTHON3_PROGRAM}")
else()
  message(FATAL_ERROR "Python>=3.8 executable not found, please install 'python3.8' 'python3.8-venv' or later via apt/rpm etc..")
endif()
# generate the virtualenv
catkin_generate_virtualenv(
  INPUT_REQUIREMENTS requirements.txt
  PYTHON_INTERPRETER ${PYTHON3_PROGRAM_NAME}
  USE_SYSTEM_PACKAGES FALSE
  CHECK_VENV FALSE
  )

include_directories(
# include
  ${catkin_INCLUDE_DIRS}
)

catkin_install_python(
  PROGRAMS scripts/openai_node.py scripts/ros1_node.py scripts/ros2_node.py scripts/impl.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  )

endif() # if("$ENV{ROS_VERSION}" EQUAL 2)
