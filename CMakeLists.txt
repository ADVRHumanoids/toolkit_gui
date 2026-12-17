cmake_minimum_required(VERSION 3.16)
project(toolkit_gui)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(
    -Wall
    -Wextra
)

find_package(ament_cmake REQUIRED)

# imgui is optional: without it (or its GLFW/OpenGL3 backends) the viewer is not built.
# Sources: a CMake package exporting imgui::imgui (vcpkg, conan, own build), else pkg-config
# "imgui" (Ubuntu's libimgui-dev, whose library includes the backends).
find_package(imgui CONFIG QUIET)
if(TARGET imgui::imgui)
    set(VIZ_IMGUI imgui::imgui)
else()
    find_package(PkgConfig QUIET)
    if(PkgConfig_FOUND)
        pkg_check_modules(IMGUI QUIET IMPORTED_TARGET imgui)
        if(IMGUI_FOUND)
            set(VIZ_IMGUI PkgConfig::IMGUI)
        endif()
    endif()
endif()

set(VIZ_BUILD OFF)
if(VIZ_IMGUI)
    set(OpenGL_GL_PREFERENCE GLVND)
    find_package(OpenGL REQUIRED)
    find_package(GLEW REQUIRED)
    find_package(glfw3 REQUIRED)
    if(IMGUI_FOUND)
        # libimgui-dev's static library holds the backends: they need GLFW and GL after it.
        set_property(TARGET PkgConfig::IMGUI APPEND PROPERTY INTERFACE_LINK_LIBRARIES glfw OpenGL::GL)
    endif()
    if(IMGUI_INCLUDE_DIRS)
        set(_imgui_hints ${IMGUI_INCLUDE_DIRS})
    else()
        get_target_property(_imgui_hints imgui::imgui INTERFACE_INCLUDE_DIRECTORIES)
    endif()
    find_path(
        IMGUI_BACKENDS_DIR
        imgui_impl_glfw.h
        HINTS ${_imgui_hints}
        PATH_SUFFIXES
            backends
            imgui/backends
            imgui
    )
    if(IMGUI_BACKENDS_DIR AND EXISTS ${IMGUI_BACKENDS_DIR}/imgui_impl_opengl3.h)
        include(CheckCXXSourceCompiles)
        set(CMAKE_REQUIRED_INCLUDES ${IMGUI_BACKENDS_DIR})
        set(CMAKE_REQUIRED_LIBRARIES ${VIZ_IMGUI})
        check_cxx_source_compiles(
            "#include <imgui.h>
            #include <imgui_impl_glfw.h>
            #include <imgui_impl_opengl3.h>
            int main() { ImGui_ImplGlfw_InitForOpenGL(nullptr, true); ImGui_ImplOpenGL3_Init(nullptr); }"
            VIZ_IMGUI_BACKENDS
        )
        unset(CMAKE_REQUIRED_INCLUDES)
        unset(CMAKE_REQUIRED_LIBRARIES)
        set(VIZ_BUILD ${VIZ_IMGUI_BACKENDS})
    endif()
endif()

if(NOT VIZ_BUILD)
    message(STATUS "imgui (with its GLFW and OpenGL3 backends) not found: toolkit_gui is not built")
    ament_package()
    return()
endif()

find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(map_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(grid_map_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(urdfdom REQUIRED)
find_package(assimp REQUIRED)
find_package(rosidl_typesupport_introspection_cpp REQUIRED)

add_executable(
    toolkit_gui
    src/main.cpp
    src/add_display.cpp
    src/config.cpp
    src/scene.cpp
    src/tf_cache.cpp
    src/recorder.cpp
    src/displays/basic.cpp
    src/displays/point_cloud.cpp
    src/displays/grid_map.cpp
    src/displays/markers.cpp
    src/displays/robot_model.cpp
    src/displays/plot.cpp
    src/displays/map.cpp
    src/displays/set_goal.cpp
    src/displays/image.cpp
    src/displays/augmented_reality.cpp
    third_party/stb/stb_image.cpp
    src/field.cpp
    src/tiling.cpp
    third_party/implot/implot.cpp
    third_party/implot/implot_items.cpp
)
target_include_directories(toolkit_gui PRIVATE src)
# ImPlot v0.16 (MIT, third_party/implot/LICENSE): for imgui 1.90.
target_include_directories(toolkit_gui SYSTEM PRIVATE third_party/implot)
set_source_files_properties(third_party/implot/implot.cpp third_party/implot/implot_items.cpp PROPERTIES COMPILE_OPTIONS "-w")
# stb_image v2.34 (public domain or MIT, third_party/stb/LICENSE; nothings/stb 2186693): JPEG and PNG
# of CompressedImage.
target_include_directories(toolkit_gui SYSTEM PRIVATE third_party/stb)
set_source_files_properties(third_party/stb/stb_image.cpp PROPERTIES COMPILE_OPTIONS "-w")
target_include_directories(toolkit_gui SYSTEM PRIVATE ${IMGUI_BACKENDS_DIR})
target_link_libraries(
    toolkit_gui
    ${VIZ_IMGUI}
    glfw
    GLEW::GLEW
    OpenGL::GL
    Eigen3::Eigen
    yaml-cpp
    urdfdom::urdfdom_model
    assimp::assimp
)
ament_target_dependencies(
    toolkit_gui
    rclcpp
    std_msgs
    sensor_msgs
    nav_msgs
    geometry_msgs
    map_msgs
    visualization_msgs
    grid_map_msgs
    tf2
    tf2_ros
    tf2_msgs
    ament_index_cpp
    rosidl_typesupport_introspection_cpp
)

install(TARGETS toolkit_gui DESTINATION lib/${PROJECT_NAME})
install(
    DIRECTORY
        config
        launch
    DESTINATION share/${PROJECT_NAME}
)

ament_package()
