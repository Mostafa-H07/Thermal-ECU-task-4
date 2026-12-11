# Scan application, driver, board and utility sources. This avoids scanning
# vendor code or compiler-generated C files in build directories.
file(GLOB_RECURSE SRC_FILES CONFIGURE_DEPENDS
        "${PROJECT_PATH}/src/*.c"
        "${PROJECT_PATH}/src/*.s"
        "${PROJECT_PATH}/src/*.S"
        "${PROJECT_PATH}/Drivers/*.c"
        "${PROJECT_PATH}/BSP/*.c"
        "${PROJECT_PATH}/Lib/*.c"
)

set(LAB5_VARIANT "pipeline" CACHE STRING "Lab 5 firmware variant to build")
set_property(CACHE LAB5_VARIANT PROPERTY STRINGS pipeline ownership_bug ordering_bug polling)

# Every variant runs the Lab 4 system (SensorRx + ThermalControl) plus the
# Lab 5 console (diag_console.c). Only the acquisition side changes.
set(pipeline_source "${PROJECT_PATH}/src/diag_pipeline.c")
set(polling_source "${PROJECT_PATH}/src/diag_polling.c")
list(REMOVE_ITEM SRC_FILES "${pipeline_source}" "${polling_source}")
list(APPEND SRC_FILES "${PROJECT_PATH}/runtime/sensor_demo.c")

if(LAB5_VARIANT STREQUAL "pipeline")
    list(APPEND SRC_FILES "${pipeline_source}")
elseif(LAB5_VARIANT STREQUAL "ownership_bug")
    list(APPEND SRC_FILES "${pipeline_source}")
    list(APPEND COMPILER_DEFINE LAB5_OWNERSHIP_BUG)
elseif(LAB5_VARIANT STREQUAL "ordering_bug")
    # Task 4: Ring_Push moves head before it fills the slot (diag_ring.c),
    # and Telemetry runs above DiagProc (diag_config.h).
    list(APPEND SRC_FILES "${pipeline_source}")
    list(APPEND COMPILER_DEFINE LAB5_ORDERING_BUG)
elseif(LAB5_VARIANT STREQUAL "polling")
    list(APPEND SRC_FILES "${polling_source}")
else()
    message(FATAL_ERROR "LAB5_VARIANT must be pipeline, ownership_bug, ordering_bug, or polling")
endif()
message(STATUS "Lab 5 variant: ${LAB5_VARIANT}")

if(USE_HAL)
    # Keep the enabled HAL modules consistent with stm32f1xx_hal_conf.h.
    set(HAL_SOURCE_DIR "${PROJECT_PATH}/STM32-base-STM32Cube/HAL/${SERIES_FOLDER}/src")
    set(SRC_FILES ${SRC_FILES}
            "${HAL_SOURCE_DIR}/stm32f1xx_hal.c"
            "${HAL_SOURCE_DIR}/stm32f1xx_hal_cortex.c"
            "${HAL_SOURCE_DIR}/stm32f1xx_hal_gpio.c"
            "${HAL_SOURCE_DIR}/stm32f1xx_hal_rcc.c"
            "${HAL_SOURCE_DIR}/stm32f1xx_hal_rcc_ex.c"
            "${HAL_SOURCE_DIR}/stm32f1xx_hal_flash.c"
            "${HAL_SOURCE_DIR}/stm32f1xx_hal_flash_ex.c"
    )
endif ()

set(SOURCE_LIST ${SOURCE_LIST} ${SRC_FILES}
        "${PROJECT_PATH}/STM32-base-STM32Cube/CMSIS/${SERIES_FOLDER}/src/system_stm32f1xx.c")
