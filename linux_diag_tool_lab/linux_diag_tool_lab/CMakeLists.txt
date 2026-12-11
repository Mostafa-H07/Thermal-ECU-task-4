cmake_minimum_required(VERSION 3.16)
project(linux_diag_tool_lab LANGUAGES C)

set(CURSES_NEED_NCURSES TRUE)
find_package(Curses REQUIRED)

add_executable(diag_tool src/main.c)
target_include_directories(diag_tool PRIVATE ${CURSES_INCLUDE_DIRS})
target_link_libraries(diag_tool PRIVATE ${CURSES_LIBRARIES})
set_target_properties(diag_tool PROPERTIES
        C_STANDARD 11
        C_STANDARD_REQUIRED ON
        C_EXTENSIONS OFF)
target_compile_definitions(diag_tool PRIVATE _DEFAULT_SOURCE _POSIX_C_SOURCE=200809L
        DIAG_LOG_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
target_compile_options(diag_tool PRIVATE -Wall -Wextra -Wpedantic)
