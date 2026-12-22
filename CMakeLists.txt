cmake_minimum_required(VERSION 3.21)
project(ChangCAD VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

if(WIN32)
  enable_language(RC)
endif()

find_package(Qt6 REQUIRED COMPONENTS Widgets Svg)
find_package(OpenCASCADE REQUIRED)

add_executable(changcad WIN32 MACOSX_BUNDLE
  src/main.cpp
  src/Model.h src/Model.cpp src/ModelPlace.cpp
  src/Materials.h src/Materials.cpp
  src/Viewer.h src/Viewer.cpp src/ViewerTools.cpp src/ViewerPrs.h
  src/FileIO.h src/FileIO.cpp
  src/Plan.h src/Plan.cpp
  src/Build.h src/Build.cpp
  src/MainWindow.h src/MainWindow.cpp src/MainWindowBuild.cpp
  src/IconArt.h src/IconArt.cpp src/Kits.h src/Kits.cpp src/ViewerKits.cpp
  src/ToyKit.h src/ToyKitIn.h src/ToyKit.cpp src/ToyKitCar.cpp src/ToyKitMore.cpp src/MainWindowKit.cpp
  src/Alu.h src/Alu.cpp src/AluUi.cpp
  src/MeshImport.h src/MeshImport.cpp
  resources/resources.qrc
  $<$<PLATFORM_ID:Windows>:resources/app.rc>
)

target_compile_definitions(changcad PRIVATE
  CHANGCAD_VERSION="${PROJECT_VERSION}"
  CHANGCAD_VER_MAJOR=${PROJECT_VERSION_MAJOR}
  CHANGCAD_VER_MINOR=${PROJECT_VERSION_MINOR}
  CHANGCAD_VER_PATCH=${PROJECT_VERSION_PATCH})
target_include_directories(changcad PRIVATE ${OpenCASCADE_INCLUDE_DIR})
# link every OpenCascade toolkit except the Draw test harness and optional VTK / D3D / GLES bridges
set(OCC_LIBS ${OpenCASCADE_LIBRARIES})
list(FILTER OCC_LIBS EXCLUDE REGEX "Draw|DRAW|Test|TKDCAF|TKIVtk|TKD3DHost|TKOpenGles|TKExpress")
target_link_libraries(changcad PRIVATE Qt6::Widgets Qt6::Svg ${OCC_LIBS})

if(MSVC)
  # /EHa: crashes inside OpenCascade (access violations) become exceptions the program catches
  string(REPLACE "/EHsc" "" CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS}")
  target_compile_options(changcad PRIVATE "$<$<COMPILE_LANGUAGE:CXX>:/utf-8;/bigobj;/permissive-;/W3;/EHa>")
  target_compile_definitions(changcad PRIVATE NOMINMAX WNT _USE_MATH_DEFINES)
else()
  target_compile_options(changcad PRIVATE -Wall -Wno-deprecated-declarations)
  find_package(X11)
  if(X11_FOUND)
    target_link_libraries(changcad PRIVATE ${X11_LIBRARIES})
  endif()
endif()

install(TARGETS changcad RUNTIME DESTINATION .)
