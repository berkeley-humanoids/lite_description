cmake_minimum_required(VERSION 3.16)
project(lite_description)

find_package(ament_cmake REQUIRED)

# Each variant installs to share/lite_description/robots/<variant>/, so package:// URLs
# and $(find ...) do not depend on the source layout. The cad/ inputs stay out.
install(
  DIRECTORY lite_description/robots
  DESTINATION share/${PROJECT_NAME}
  PATTERN cad EXCLUDE
)

# Git holds only the inputs of each stock hand, in lite_description/hands/<hand>/. The build
# downloads the vendor URDF and meshes, generates the hand files in the build directory, and
# installs them to share/lite_description/hands/<hand>/. The download needs network access.
option(LITE_DESCRIPTION_HANDS "Download the stock hands and install their URDF, xacro and meshes" ON)
if(LITE_DESCRIPTION_HANDS)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  file(GLOB generator_sources CONFIGURE_DEPENDS
    lite_description/__init__.py lite_description/compose.py lite_description/workflow/*.py)
  file(GLOB hand_configs CONFIGURE_DEPENDS lite_description/hands/*/config.json)
  foreach(hand_config ${hand_configs})
    get_filename_component(hand_inputs_dir ${hand_config} DIRECTORY)
    get_filename_component(hand ${hand_inputs_dir} NAME)
    file(GLOB hand_inputs CONFIGURE_DEPENDS ${hand_inputs_dir}/*.json)
    set(hand_dir ${CMAKE_CURRENT_BINARY_DIR}/hands/${hand})
    add_custom_command(
      OUTPUT ${hand_dir}/xacro/${hand}.xacro
      COMMAND ${CMAKE_COMMAND} -E env PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
        ${Python3_EXECUTABLE} -m lite_description.workflow.hand ${hand} ${hand_dir}
      DEPENDS ${hand_inputs} ${generator_sources}
      COMMENT "Downloading the ${hand} hand and generating its files"
      VERBATIM
    )
    add_custom_target(${hand}_hand ALL DEPENDS ${hand_dir}/xacro/${hand}.xacro)
    install(DIRECTORY ${hand_dir} DESTINATION share/${PROJECT_NAME}/hands)
  endforeach()
endif()

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # Per-package LICENSE rather than per-file headers.
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
