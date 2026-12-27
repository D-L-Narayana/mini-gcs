cmake_minimum_required(VERSION 3.21)
project(mini_gcs VERSION 1.0.0 LANGUAGES CXX
        DESCRIPTION "Multi-vehicle MAVLink ground control station in Qt 6 / QML")

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Qt6 6.8 REQUIRED COMPONENTS Quick Network)
qt_standard_project_setup(REQUIRES 6.8)

# ---- telemetry engine (C++17, no Qt) --------------------------------------------------------------
# A snapshot is vendored under third_party/ so the project builds from a plain clone, offline.
# Point TELEMETRY_ENGINE_DIR at a checkout of the engine repository to develop both together.
set(TELEMETRY_ENGINE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party/telemetry-engine" CACHE PATH
    "Path to the telemetry-engine sources")
set(TE_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(TE_BUILD_BENCH OFF CACHE BOOL "" FORCE)
set(TE_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
add_subdirectory(${TELEMETRY_ENGINE_DIR} telemetry-engine EXCLUDE_FROM_ALL)

# ---- application ----------------------------------------------------------------------------------
qt_add_executable(mini-gcs
  src/main.cpp
  src/GcsController.h src/GcsController.cpp
  src/Vehicle.h src/Vehicle.cpp
  src/Models.h src/Models.cpp
  src/MissionModel.h src/MissionModel.cpp
  src/Links.h src/Links.cpp
  src/TileLayer.h src/TileLayer.cpp
  src/SceneItems.h src/SceneItems.cpp
)

set(QML_FILES
  qml/Main.qml
  qml/Theme.qml
  qml/TText.qml
  qml/Icon.qml
  qml/TopBar.qml
  qml/FleetStrip.qml
  qml/MapPanel.qml
  qml/MapMarker.qml
  qml/Hud.qml
  qml/AttitudeIndicator.qml
  qml/StatTile.qml
  qml/ChartCard.qml
  qml/SidePanel.qml
  qml/ActionPanel.qml
  qml/HoldButton.qml
  qml/MissionPanel.qml
  qml/MessagesPanel.qml
  qml/InspectorPanel.qml
  qml/LinkPanel.qml
  qml/TButton.qml
  qml/TField.qml
  qml/Toast.qml
  qml/ScrollMark.qml
)
set_source_files_properties(qml/Theme.qml PROPERTIES QT_QML_SINGLETON_TYPE TRUE)

qt_add_qml_module(mini-gcs
  URI MiniGcs
  VERSION 1.0
  QML_FILES ${QML_FILES}
  RESOURCES
    assets/fonts/Inter-Regular.otf
    assets/fonts/Inter-Medium.otf
    assets/fonts/Inter-SemiBold.otf
    assets/logs/sitl-survey.tlog
)

target_include_directories(mini-gcs PRIVATE src)
target_link_libraries(mini-gcs PRIVATE Qt6::Quick Qt6::Network telemetry_engine)
target_compile_definitions(mini-gcs PRIVATE MINI_GCS_VERSION="${PROJECT_VERSION}")
if(NOT MSVC AND NOT EMSCRIPTEN)
  target_compile_options(mini-gcs PRIVATE -Wall -Wextra)
endif()

set_target_properties(mini-gcs PROPERTIES
  WIN32_EXECUTABLE TRUE
  MACOSX_BUNDLE TRUE
)

if(EMSCRIPTEN)
  # Single-threaded WebAssembly build: the engine runs in its inline (thread-free) mode.
  target_link_options(mini-gcs PRIVATE -sALLOW_MEMORY_GROWTH=1)
endif()

install(TARGETS mini-gcs BUNDLE DESTINATION . RUNTIME DESTINATION bin)
