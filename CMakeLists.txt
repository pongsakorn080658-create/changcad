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

# One code base, two programs:
#   changcad   ChangCAD (ช่างแคด): architecture, aluminium, sheet work, mechanical
#   changmaker ChangMaker (ช่างเมกเกอร์): toys and household goods
# Everything is compiled once into changcore; each program adds only its entry point and icon.
add_library(changcore OBJECT
  src/main.cpp src/Edition.h src/Edition.cpp
  src/Model.h src/Model.cpp src/ModelPlace.cpp
  src/Materials.h src/Materials.cpp
  src/Viewer.h src/Viewer.cpp src/ViewerTools.cpp src/ViewerPrs.h
  src/FileIO.h src/FileIO.cpp
  src/Plan.h src/Plan.cpp
  src/Build.h src/Build.cpp
  src/MainWindow.h src/MainWindow.cpp src/MainWindowBuild.cpp src/MainWindowFamily.cpp
  src/IconArt.h src/IconArt.cpp src/Kits.h src/Kits.cpp src/ViewerKits.cpp
  src/ToyKit.h src/ToyKitIn.h src/ToyKit.cpp src/ToyKitCar.cpp src/ToyKitMore.cpp src/ToyKitBody.cpp src/ToyKitPickup.cpp
    src/ToyKitBike.cpp src/MainWindowKit.cpp
  src/Alu.h src/Alu.cpp src/AluUi.cpp src/Fab.h src/Fab.cpp
  src/MeshImport.h src/MeshImport.cpp
  resources/resources.qrc
)
add_executable(changcad WIN32 MACOSX_BUNDLE src/AppCad.cpp $<$<PLATFORM_ID:Windows>:resources/app.rc>)
add_executable(changmaker WIN32 MACOSX_BUNDLE src/AppMaker.cpp $<$<PLATFORM_ID:Windows>:resources/maker.rc>)

# link every OpenCascade toolkit except the Draw test harness and optional VTK / D3D / GLES bridges
set(OCC_LIBS ${OpenCASCADE_LIBRARIES})
list(FILTER OCC_LIBS EXCLUDE REGEX "Draw|DRAW|Test|TKDCAF|TKIVtk|TKD3DHost|TKOpenGles|TKExpress")
target_include_directories(changcore PUBLIC ${OpenCASCADE_INCLUDE_DIR})
target_link_libraries(changcore PUBLIC Qt6::Widgets Qt6::Svg ${OCC_LIBS})
target_link_libraries(changcad PRIVATE changcore)
target_link_libraries(changmaker PRIVATE changcore)

if(MSVC)
  # /EHa: crashes inside OpenCascade (access violations) become exceptions the program catches
  string(REPLACE "/EHsc" "" CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS}")
endif()
foreach(t changcore changcad changmaker)
  target_compile_definitions(${t} PRIVATE
    CHANGCAD_VERSION="${PROJECT_VERSION}"
    CHANGCAD_VER_MAJOR=${PROJECT_VERSION_MAJOR}
    CHANGCAD_VER_MINOR=${PROJECT_VERSION_MINOR}
    CHANGCAD_VER_PATCH=${PROJECT_VERSION_PATCH})
  if(MSVC)
    target_compile_options(${t} PRIVATE "$<$<COMPILE_LANGUAGE:CXX>:/utf-8;/bigobj;/permissive-;/W3;/EHa>")
    target_compile_definitions(${t} PRIVATE NOMINMAX WNT _USE_MATH_DEFINES)
  else()
    target_compile_options(${t} PRIVATE -Wall -Wno-deprecated-declarations)
  endif()
endforeach()
if(NOT MSVC)
  find_package(X11)
  if(X11_FOUND)
    target_link_libraries(changcore PUBLIC ${X11_LIBRARIES})
  endif()
endif()

install(TARGETS changcad changmaker RUNTIME DESTINATION .)
