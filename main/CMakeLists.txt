if (NOT FREERTOS_KERNEL_PATH AND NOT DEFINED ENV{FREERTOS_KERNEL_PATH})
    message("Skipping FreeRTOS examples as FREERTOS_KERNEL_PATH not defined")
    return()
endif()

include(FreeRTOS_Kernel_import.cmake)

# ============================================================================
# Descobre automaticamente todos os .c da Fusion lib
# ----------------------------------------------------------------------------
# Funciona com qualquer versao da biblioteca (com ou sem FusionOffset.c, etc.).
# Se a Fusion estiver em outro lugar, ajuste o caminho abaixo.
# ============================================================================
file(GLOB FUSION_SOURCES ${CMAKE_CURRENT_LIST_DIR}/../Fusion/*.c)

add_executable(pico_emb
    main.c
    ${FUSION_SOURCES}
    )

target_include_directories(pico_emb PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
    ${CMAKE_CURRENT_LIST_DIR}/../Fusion
    )

# ============================================================================
# Bibliotecas linkadas
# ----------------------------------------------------------------------------
# pico_stdlib       -> pico/stdlib.h, pico/time.h, hardware_gpio/irq (transitivo)
# hardware_i2c      -> MPU6050 via I2C
# hardware_pwm      -> LED RGB + audio da buzina
# hardware_clocks   -> audio: clock_get_hz() p/ calcular o clkdiv do PWM
# FreeRTOS-Kernel-Heap4 + pico_async_context_freertos -> RTOS dinamico
# ============================================================================
target_link_libraries(pico_emb PRIVATE
    pico_stdlib
    hardware_i2c
    hardware_pwm
    hardware_clocks
    pico_async_context_freertos
    FreeRTOS-Kernel-Heap4
    )

# ============================================================================
# SMP: 2 cores. Requer no FreeRTOSConfig.h (ou herdado do config de exemplo):
#   configUSE_CORE_AFFINITY = 1
#   configRUN_MULTIPLE_PRIORITIES = 1
# ============================================================================
target_compile_definitions(pico_emb PRIVATE
    configNUMBER_OF_CORES=2
    )

# ============================================================================
# stdio: USB-CDC ligado (pro printf do stack_monitor e pros putchar_raw
# do protocolo do datagrama). UART desligado pra nao competir.
# ============================================================================
pico_enable_stdio_usb(pico_emb 1)
pico_enable_stdio_uart(pico_emb 0)

if(PICO_CYW43_SUPPORTED)
    target_link_libraries(pico_emb PRIVATE
        pico_cyw43_arch_none
        )
endif()

pico_add_extra_outputs(pico_emb)

set_target_properties(pico_emb PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})