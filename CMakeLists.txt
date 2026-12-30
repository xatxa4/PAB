cmake_minimum_required(VERSION 3.5)

# This FORCES all background sub-projects (like elf2uf2) to bypass the error
set(CMAKE_POLICY_VERSION_MINIMUM 3.5 CACHE STRING "" FORCE)
set(ENV{CMAKE_POLICY_VERSION_MINIMUM} 3.5)


if (NOT DEFINED ENV{PICO_SDK_PATH} AND (NOT PICO_SDK_PATH))
    set(PICO_SDK_PATH ${CMAKE_CURRENT_LIST_DIR}/../pico-sdk)
endif ()

if (NOT DEFINED ENV{PICO_BOARD} AND (NOT PICO_BOARD))
    set(PICO_BOARD pico_w)
endif ()

include(pico_sdk_import.cmake)

pico_sdk_init()

# Built and checked against 2.1.1. 1.5.1 still builds, but its CYW43 driver
# can count a gSPI write finished before its DMA is (fixed in 2.1.1, #2206),
# and newer SDKs ship a BTstack whose pairing defaults changed.
if (PICO_SDK_VERSION_STRING VERSION_LESS "2.1.1")
    message(WARNING "PAB is tested with Pico SDK 2.1.1; ${PICO_SDK_VERSION_STRING} lacks CYW43 driver fixes from 2.1.x")
elseif (NOT PICO_SDK_VERSION_STRING VERSION_LESS "2.3.0")
    # 2.2.0 ships the same BTstack as 2.1.1; 2.3 ships a newer one, and a2dp.c
    # reaches into BTstack's A2DP state, which has not been checked against it.
    message(WARNING "PAB is tested with Pico SDK 2.1.1; ${PICO_SDK_VERSION_STRING} ships a newer BTstack that PAB has not been checked against. Use SDK 2.1.1 or 2.2.0 for a known-good build.")
elseif (PICO_SDK_VERSION_STRING VERSION_GREATER "2.1.1")
    message(STATUS "PAB is tested with Pico SDK 2.1.1; building with ${PICO_SDK_VERSION_STRING}")
endif()

project(picow-a2dp CXX C ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

add_executable(${PROJECT_NAME})

# only the PIO programs are used from pico_i2s_pio, not its queue/DMA layer
pico_generate_pio_header(${PROJECT_NAME} ${CMAKE_CURRENT_LIST_DIR}/pico_i2s_pio/i2s.pio)

set(PAB_SOURCES
    src/audio_out.c
    src/app_mode.c
    src/display.c
    src/btstack_audio_pico_i2s.c
    src/mode_button.c
    src/usb_dac.c
    src/main.c
    src/bt.c
    src/sdp.c
    src/a2dp.c
    src/avrcp.c
)

# Vendored USB device stack. Kept out of PAB_SOURCES so -Wall -Wextra applies
# to our files only.
set(PAB_USB_DEVICE_SOURCES
    pico_usb_device/usb_device.c
    pico_usb_device/usb_stream_helper.c
)

target_sources(${PROJECT_NAME} PRIVATE
    ${PICO_SDK_PATH}/lib/btstack/src/btstack_audio.c
    ${PAB_SOURCES}
    ${PAB_USB_DEVICE_SOURCES}
)

# Warnings for our own files only. The SDK's libraries are INTERFACE libraries
# that compile into this target too, and their warnings are not ours to fix.
set_source_files_properties(${PAB_SOURCES} PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra")

# Stamp the binary with the tree it was built from. Runs on every build, not
# just at configure time, and rewrites the header only when the result changes,
# so it never goes stale and never forces a rebuild by itself.
set(PAB_GENERATED_DIR ${CMAKE_CURRENT_BINARY_DIR}/generated)
add_custom_target(pab_version
    COMMAND ${CMAKE_COMMAND}
        -DSOURCE_DIR=${CMAKE_CURRENT_LIST_DIR}
        -DOUTPUT=${PAB_GENERATED_DIR}/pab_version.h
        -P ${CMAKE_CURRENT_LIST_DIR}/cmake/pab_version.cmake
    BYPRODUCTS ${PAB_GENERATED_DIR}/pab_version.h
    COMMENT "Stamping git version"
    VERBATIM
)
add_dependencies(${PROJECT_NAME} pab_version)

# Same wiring as usb_sound_card_hires: i2s_mclk_set_pin(18, 20, 22)
target_compile_definitions(${PROJECT_NAME} PRIVATE
    PICO_AUDIO_I2S_DATA_PIN=18        # DIN
    PICO_AUDIO_I2S_CLOCK_PIN_BASE=20  # =LRCLK/WS, +1=BCK
    # MCLK off: the ES9038Q2M has its own clock, and a 22.5MHz output next to the
    # CYW43 SPI pins is the one electrical difference from joba-1's working build.
    # Set to 22 to drive it on GP22 again.
    # PICO_AUDIO_I2S_MCLK_PIN=22
    PICO_AUDIO_I2S_PIO=pio1
    # ~46ms of audio queued ahead of the DAC. Lower for less delay. Sized in
    # time, so it means the same at every rate up to the maximum.
    PICO_AUDIO_I2S_NUM_BUFFERS=4
    PICO_AUDIO_I2S_BUFFER_US=11610    # 512 frames at 44.1kHz
    PICO_AUDIO_I2S_MAX_SAMPLE_RATE=96000
    # RUN_PIN=22
    CONN_PIN=26
    # SSD1306 OLED, 128x64, on I2C0 at address 0x3C
    DISPLAY_SDA_PIN=4
    DISPLAY_SCL_PIN=5
    DISPLAY_ON_MS=5000                # then it turns off
    # The deepest measured path - a packet that starts the stream, decoding
    # inside the BTstack IRQ with USB and DMA IRQs nested on top - needs ~2.5KB
    # against the default 2KB reservation. It worked only because nothing sits
    # below; reserve all of SCRATCH_Y, which nothing else uses, so stack guards
    # or a future scratch user cannot turn that into a fault. No RAM cost.
    PICO_STACK_SIZE=0x1000
    BT_PIN="0000"
    BT_NAME="PicoW"
)

# These change struct layouts and array sizes in the vendored USB stack's
# headers, so every translation unit must see the same values: target-wide,
# never per file.
target_compile_definitions(${PROJECT_NAME} PRIVATE
    PICO_USBDEV_USE_ZERO_BASED_INTERFACES=1
    PICO_USBDEV_MAX_DESCRIPTOR_SIZE=256
    PICO_USBDEV_ISOCHRONOUS_BUFFER_STRIDE_TYPE=3
)

# Debug output: usb | uart | none.
#   usb   development default. Costs a periodic TinyUSB task on core0 forever,
#         and occupies the USB peripheral.
#   uart  frees USB, e.g. for a future UAC sound-card mode. Needs a probe.
#   none  lowest jitter, no console. What a finished build should ship with.
if (NOT DEFINED PAB_STDIO)
    set(PAB_STDIO usb)
endif()

target_link_libraries(${PROJECT_NAME}
    pico_stdlib
    hardware_clocks
    hardware_dma
    hardware_flash
    hardware_i2c
    hardware_pio
    pico_flash
    pico_btstack_sbc_decoder
    pico_btstack_classic
    pico_btstack_cyw43
    pico_cyw43_arch_none
    pico_fix_rp2040_usb_device_enumeration
    hardware_irq
    pico_unique_id
)

target_include_directories(${PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_LIST_DIR} # For btstack config
    ${PAB_GENERATED_DIR}      # pab_version.h
    ${CMAKE_CURRENT_LIST_DIR}/pico_usb_device/include
)

# Both drivers set explicitly: pico_stdlib enables stdio UART for every target
# unless told otherwise, so linking only the one we want left UART on in all
# three builds - including "none".
if (PAB_STDIO STREQUAL "usb")
    pico_enable_stdio_usb(${PROJECT_NAME} 1)
    pico_enable_stdio_uart(${PROJECT_NAME} 0)
    # printf runs in BTstack's context. With a terminal holding the port open
    # but not reading, the SDK waits this long for room before dropping output
    # - 500 ms by default, ten times the audio queued ahead of the DAC.
    target_compile_definitions(${PROJECT_NAME} PRIVATE PICO_STDIO_USB_STDOUT_TIMEOUT_US=10000)
elseif (PAB_STDIO STREQUAL "uart")
    pico_enable_stdio_usb(${PROJECT_NAME} 0)
    pico_enable_stdio_uart(${PROJECT_NAME} 1)
elseif (PAB_STDIO STREQUAL "none")
    pico_enable_stdio_usb(${PROJECT_NAME} 0)
    pico_enable_stdio_uart(${PROJECT_NAME} 0)
else()
    message(FATAL_ERROR "PAB_STDIO must be usb, uart or none (got '${PAB_STDIO}')")
endif()
message(STATUS "PAB stdio: ${PAB_STDIO}")

pico_add_extra_outputs(${PROJECT_NAME})
