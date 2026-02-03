project(Lab-2 VERSION 1.0)

set(CMAKE_C_STANDARD 11)

include_directories(main)

file(GLOB SOURCES "main/*.c")

add_executable(${PROJECT_NAME} ${SOURCES})