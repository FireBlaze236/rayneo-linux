cmake_minimum_required(VERSION 3.20)
project(rayneo_driver VERSION 0.1.0 LANGUAGES C CXX)
set(CMAKE_C_STANDARD 11)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

find_package(glm REQUIRED)

add_compile_options(-Wall -Wextra -Wno-missing-field-initializers)

add_executable(rayneod
  src/daemon/main.cpp
  src/daemon/device.cpp
  src/daemon/fusion.cpp)
target_include_directories(rayneod PRIVATE src)
target_link_libraries(rayneod PRIVATE glm::glm)

add_executable(rayneoctl src/ctl/main.cpp)
target_include_directories(rayneoctl PRIVATE src)
target_link_libraries(rayneoctl PRIVATE glm::glm)

add_executable(fusion-replay src/tools/replay.cpp src/daemon/fusion.cpp)
target_include_directories(fusion-replay PRIVATE src)
target_link_libraries(fusion-replay PRIVATE glm::glm)

find_package(PkgConfig REQUIRED)
pkg_check_modules(SCREEN_DEPS REQUIRED IMPORTED_TARGET sdl3 epoxy libpipewire-0.3 gio-2.0 gio-unix-2.0)
add_executable(rayneo-screen
  src/screen/main.cpp
  src/screen/portal.cpp
  src/screen/capture.c)
target_include_directories(rayneo-screen PRIVATE src)
target_link_libraries(rayneo-screen PRIVATE PkgConfig::SCREEN_DEPS glm::glm)

include(GNUInstallDirs)
install(TARGETS rayneod rayneoctl rayneo-screen RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})

# Global KDE shortcuts (optional: needs Qt 6 and KF6 GlobalAccel).
find_package(Qt6 COMPONENTS Gui DBus QUIET)
find_package(KF6GlobalAccel QUIET)
if(Qt6_FOUND AND KF6GlobalAccel_FOUND)
  add_executable(rayneo-shortcuts src/shortcuts/main.cpp)
  target_include_directories(rayneo-shortcuts PRIVATE src)
  target_link_libraries(rayneo-shortcuts PRIVATE Qt6::Gui Qt6::DBus KF6::GlobalAccel)
  install(TARGETS rayneo-shortcuts RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
else()
  message(STATUS "Qt 6 / KF6GlobalAccel not found: rayneo-shortcuts will not be built")
endif()

# rayneo-screen runs rayneo-arrange from its own directory: keep a copy in the build tree.
configure_file(tools/rayneo-arrange ${CMAKE_BINARY_DIR}/rayneo-arrange COPYONLY)
install(PROGRAMS tools/rayneo-arrange DESTINATION ${CMAKE_INSTALL_BINDIR})

# App menu entry; its name matches rayneo-screen's Wayland app id.
configure_file(packaging/rayneo-screen.desktop.in ${CMAKE_BINARY_DIR}/rayneo-screen.desktop @ONLY)
install(FILES ${CMAKE_BINARY_DIR}/rayneo-screen.desktop DESTINATION ${CMAKE_INSTALL_DATADIR}/applications)
