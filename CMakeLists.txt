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
  # jsk_ros1_ros2_compat -- but jsk_ros1_ros2_compat's uv-venv helpers
  # (cmake/catkin_uv.cmake) are themselves ROS2's only alternative to
  # catkin_virtualenv (which has no ROS2 port), so this package gets its own
  # small, standalone copy of the same approach instead of depending on it:
  # pyproject.toml/uv.lock synced into share/${PROJECT_NAME}/venv at build
  # time, with the installed scripts' shebang pointed at that venv's python3.
  set(OPENAI_ROS_UV_VERSION "0.11.28")  # same pin as jsk_ros1_ros2_compat
  set(_uv_dir ${CMAKE_CURRENT_BINARY_DIR}/uv-${OPENAI_ROS_UV_VERSION})
  if(NOT EXISTS ${_uv_dir}/uv)
    # no rosdep key (nor Ubuntu package) for uv -- install a pinned prebuilt
    # binary with uv's own installer, same as jsk_ros1_ros2_compat does
    execute_process(
      COMMAND sh -c "curl -LsSf https://astral.sh/uv/${OPENAI_ROS_UV_VERSION}/install.sh | env UV_UNMANAGED_INSTALL=${_uv_dir} UV_NO_MODIFY_PATH=1 sh"
      RESULT_VARIABLE _ret)
    if(NOT _ret EQUAL 0 OR NOT EXISTS ${_uv_dir}/uv)
      message(FATAL_ERROR "failed to install uv ${OPENAI_ROS_UV_VERSION}")
    endif()
  endif()

  find_program(_python NAMES python3 PATHS /usr/bin NO_DEFAULT_PATH NO_CACHE)
  if(NOT _python)
    find_program(_python NAMES python3 NO_CACHE REQUIRED)
  endif()

  set(_venv ${CMAKE_CURRENT_BINARY_DIR}/venv)
  set(_uv env UV_CACHE_DIR=${CMAKE_CURRENT_BINARY_DIR}/uv_cache UV_PYTHON_DOWNLOADS=never UV_PROJECT_ENVIRONMENT=${_venv} ${_uv_dir}/uv)
  # re-run configure (and so `uv sync`) when the lock file changes
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/pyproject.toml ${CMAKE_CURRENT_SOURCE_DIR}/uv.lock)
  foreach(_cmd
      "venv;--relocatable;--system-site-packages;--python;${_python};--allow-existing;${_venv}"
      "sync;--frozen;--no-dev;--no-install-project")
    execute_process(COMMAND ${_uv} ${_cmd}
      WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR} RESULT_VARIABLE _ret)
    if(NOT _ret EQUAL 0)
      message(FATAL_ERROR "uv ${_cmd} failed for ${PROJECT_NAME}")
    endif()
  endforeach()
  # some wheels ship site-packages modules with an executable
  # "#!/usr/bin/env python" shebang (e.g. protobuf's _parameterized.py),
  # which is wrong for a venv and trips up rpm builds
  execute_process(COMMAND find ${_venv}/lib -name "*.py" -type f -perm /111 -exec chmod a-x {} +)

  install(DIRECTORY ${_venv}/
    DESTINATION share/${PROJECT_NAME}/venv
    USE_SOURCE_PERMISSIONS
    PATTERN ".lock" EXCLUDE)

  # Only openai_node.py is a real entry point (`ros2 run openai_ros
  # openai_node.py`); ros1_node.py/ros2_node.py/impl.py are plain modules it
  # imports (`import ros2_node` et al.) and must stay on disk next to it to
  # be importable, but installing them as non-executable FILES (rather than
  # PROGRAMS) keeps them from showing up as their own `ros2 run` targets.
  foreach(_script openai_node.py ros1_node.py ros2_node.py impl.py
      realtime_node.py realtime_ros1.py realtime_ros2.py realtime_impl.py)
    get_filename_component(_script_abs scripts/${_script} ABSOLUTE)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${_script_abs})
    set(_script_out ${CMAKE_CURRENT_BINARY_DIR}/venv_scripts/${_script})
    file(READ ${_script_abs} _content)
    string(REGEX REPLACE "^#![^\n]*python[^\n]*\n" "#!${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/venv/bin/python3\n" _content "${_content}")
    file(WRITE ${_script_out} "${_content}")
    if(_script STREQUAL "openai_node.py" OR _script STREQUAL "realtime_node.py")
      # colcon --symlink-install symlinks straight to this file rather than
      # going through install()'s own chmod, so it needs +x set directly.
      execute_process(COMMAND chmod +x ${_script_out})
      install(PROGRAMS ${_script_out} DESTINATION lib/${PROJECT_NAME})
    else()
      install(FILES ${_script_out} DESTINATION lib/${PROJECT_NAME})
    endif()
  endforeach()

  # samples/test.py: a runnable manual-test script (not imported by anything),
  # so it's the one other thing that should show up under `ros2 run
  # openai_ros <tab>`. Plain system python3 is enough -- it only talks to
  # openai_node.py over ROS services, never imports the openai SDK itself --
  # so it skips the venv-shebang rewrite above.
  install(PROGRAMS samples/test.py DESTINATION lib/${PROJECT_NAME})

  # openai.launch.xml's local_llm option helpers (plain system bash, no
  # openai SDK import -- same reasoning as test.py above), installed as
  # PROGRAMS so they can be found via $(exec-in-pkg ... openai_ros).
  install(PROGRAMS scripts/serve_local_vlm.sh scripts/launch_openai_node_when_ready.sh
    DESTINATION lib/${PROJECT_NAME})

  # the audio devices of this computer, printed by the launch files (plain python3). It is not executable in the
  # source tree (catkin_virtualenv's catkin_install_python of ROS1 would chmod -x it there, a change to git), so a
  # copy is made executable here, which colcon --symlink-install links to.
  set(_script_out ${CMAKE_CURRENT_BINARY_DIR}/system_scripts/audio_devices.py)
  configure_file(scripts/audio_devices.py ${_script_out} COPYONLY)
  execute_process(COMMAND chmod +x ${_script_out})
  install(PROGRAMS ${_script_out} DESTINATION lib/${PROJECT_NAME})

  install(DIRECTORY launch
    DESTINATION share/${PROJECT_NAME})

  if(BUILD_TESTING)
    # realtime_node.py against a mock of the Realtime API (no network, no key)
    find_package(launch_testing_ament_cmake REQUIRED)
    add_launch_test(test/test_realtime_launch_test.py TIMEOUT 180)
    # ignore_blank, barge_in false and vad_threshold
    add_launch_test(test/test_realtime_ignore_blank_launch_test.py TIMEOUT 180)
    # ~speech_recognition_topic and ~cancel of realtime_node.py, with the mock
    add_launch_test(test/test_speech_realtime_launch_test.py TIMEOUT 180)
    # ~tts_action of realtime_node.py (the text answer read aloud by a fake action, as of VOICEVOX), with the mock
    add_launch_test(test/test_realtime_tts_launch_test.py TIMEOUT 180)
  endif()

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

# catkin_install_python of catkin_virtualenv makes the scripts non-executable in the source tree (chmod -x, so
# that rosrun finds only the relay of devel): they are not executable in git either, not to be changed by a build
catkin_install_python(
  PROGRAMS scripts/openai_node.py scripts/ros1_node.py scripts/ros2_node.py scripts/impl.py
    scripts/realtime_node.py scripts/realtime_ros1.py scripts/realtime_ros2.py scripts/realtime_impl.py
    scripts/audio_devices.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  )

if(CATKIN_ENABLE_TESTING)
  # realtime_node.py against a mock of the Realtime API (no network, no key):
  # the mock needs websockets of the virtualenv, so it is installed (with the
  # shebang of the virtualenv) by catkin_install_python, and is not
  # executable in the source tree, where roslaunch would find it twice
  catkin_install_python(PROGRAMS test/mock_realtime_server.py
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
  find_package(rostest REQUIRED)
  add_rostest(test/test_realtime.test)
  add_rostest(test/test_realtime_ignore_blank.test)
  add_rostest(test/test_speech_realtime.test)
  add_rostest(test/test_realtime_tts.test)
endif()

# launch/openai.launch's local_llm option helpers: plain bash, no
# python/virtualenv involved at all (they only talk to llama-server over
# HTTP, never import the openai SDK), so a plain install(PROGRAMS ...)
# instead of catkin_install_python -- there's no venv shebang for these to
# need rewritten.
install(PROGRAMS scripts/serve_local_vlm.sh scripts/launch_openai_node_when_ready.sh
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  )

endif() # if("$ENV{ROS_VERSION}" EQUAL 2)
