idf_build_get_property(streaming ESP_SDR_STREAMING)
if(streaming)
    idf_component_register(REQUIRES streaming)
    return()
endif()
set(esp_sdr_supported_targets esp32 esp32c2 esp32c3 esp32c5 esp32c6 esp32c61 esp32h2 esp32s2 esp32s3 esp32s31)
if(NOT IDF_TARGET IN_LIST esp_sdr_supported_targets)
    message(FATAL_ERROR "No ESP-SDR RF backend for ${IDF_TARGET}. Supported targets: ${esp_sdr_supported_targets}")
endif()

option(SAMPLE_RATE_PROBE "Build volatile hardware sample-rate diagnostics (never package)" OFF)

set(target_dir "targets/${IDF_TARGET}")
set(target_includes "${target_dir}")
if(IDF_TARGET STREQUAL "esp32s31")
    set(target_dir "${target_dir}/burst")
    list(APPEND target_includes "${target_dir}")
endif()
set(receiver "${target_dir}/receiver.c")
set(sources "common/burst_serial.c" "common/burst_gpio.c" "common/burst_version.c" "common/spectrum_stats.c" "common/rx_recalibration.c" "common/rx_calibration_state.c")
set(dependencies esp_driver_ledc esp_driver_gpio esp_hw_support esp_phy esp_wifi nvs_flash esp_timer esp_driver_uart esp-dsp)
option(RING_PROBE "Build bounded experimental ring diagnostics (never package)" OFF)
if(IDF_TARGET STREQUAL "esp32c61" OR IDF_TARGET STREQUAL "esp32c6")
    list(APPEND sources "common/ring_capture.c")
endif()
if(IDF_TARGET STREQUAL "esp32c2")
    list(APPEND sources "${target_dir}/heap_guard.c")
endif()
set(probes RING_PROBE)
set(fragments)
if(NOT IDF_TARGET STREQUAL "esp32s3")
    list(APPEND sources "common/spectrum.c")
endif()

if(IDF_TARGET STREQUAL "esp32s2")
    list(APPEND dependencies esp_usb_cdc_rom_console)
    list(APPEND probes S2_RF_PROBE)
elseif(NOT IDF_TARGET STREQUAL "esp32" AND NOT IDF_TARGET STREQUAL "esp32c2")
    list(APPEND dependencies esp_driver_usb_serial_jtag)
endif()

if(IDF_TARGET STREQUAL "esp32" OR IDF_TARGET STREQUAL "esp32c3" OR IDF_TARGET STREQUAL "esp32s3")
    list(APPEND sources "elrs/elrs_lora.c")
    list(APPEND dependencies esp_http_server esp_netif)
    list(APPEND target_includes "elrs")
endif()
if(IDF_TARGET STREQUAL "esp32s3" OR IDF_TARGET STREQUAL "esp32c3")
    list(APPEND sources "common/rx_gain_verify.c")
endif()
if(IDF_TARGET STREQUAL "esp32s3")
    list(APPEND sources "${target_dir}/s3_fft_rnd.S" "${target_dir}/s3_unpack.S" "${target_dir}/s3_firdot.S" "${target_dir}/s3_blank.S" "${target_dir}/s3_fast_ddc.S" "${target_dir}/s3_fine.S")
    # SPEC-mode FFT; pinned submodule, the component manager stays disabled.
    list(APPEND dependencies esp-dsp app_update esp_app_format esp_bootloader_format)
    list(APPEND sources "${target_dir}/usb_joystick.c")
    list(APPEND target_includes "targets/esp32")
    list(APPEND dependencies espressif__tinyusb)
    list(APPEND fragments "${target_dir}/linker.lf")
    list(APPEND probes SAMPLE_RATE_PROBE FILTER_REGISTER_PROBE S3_RF_PROBE)
elseif(IDF_TARGET STREQUAL "esp32c5" OR IDF_TARGET STREQUAL "esp32c6" OR IDF_TARGET STREQUAL "esp32c61")
    set(receiver "families/c5_c6_c61/receiver.c")
    if(IDF_TARGET STREQUAL "esp32c6" AND FILTER_REGISTER_PROBE)
        message(FATAL_ERROR "Filter register diagnostics are not characterized for C6")
    endif()
    list(APPEND probes SAMPLE_RATE_PROBE FILTER_REGISTER_PROBE C5_TUNE_PROBE)
endif()

if(IDF_TARGET STREQUAL "esp32s31")
    list(APPEND sources "${target_dir}/s31_fft_rnd.S" "${target_dir}/s31_unpack.S")
    list(APPEND fragments "${target_dir}/linker.lf")
endif()

if(IDF_TARGET STREQUAL "esp32c61" OR IDF_TARGET STREQUAL "esp32s31")
    list(APPEND sources "common/burst_gain_table.c")
endif()

idf_component_register(SRCS "${receiver}" ${sources}
    LDFRAGMENTS ${fragments}
    PRIV_INCLUDE_DIRS "common" ${target_includes} "diagnostics"
    REQUIRES ${dependencies} esp_driver_gptimer)

if(IDF_TARGET STREQUAL "esp32s3")   # TinyUSB reads our tusb_config.h
    idf_component_get_property(tinyusb_lib espressif__tinyusb COMPONENT_LIB)
    target_include_directories(${tinyusb_lib} PUBLIC "${CMAKE_CURRENT_LIST_DIR}/${target_dir}")
endif()

# Regenerate at build time (not only CMake configure time). The embedded record
# is also the artifact exporter's source of revision and UTC build time.
idf_build_get_property(version_python PYTHON)
set(version_header "${CMAKE_CURRENT_BINARY_DIR}/generated/build_version.h")
add_custom_target(esp_sdr_build_version
    COMMAND "${version_python}" "${PROJECT_DIR}/tools/generate_version.py"
        --root "${PROJECT_DIR}" --profile "${IDF_TARGET}" --output "${version_header}"
    BYPRODUCTS "${version_header}"
    VERBATIM)
add_dependencies(${COMPONENT_LIB} esp_sdr_build_version)
target_include_directories(${COMPONENT_LIB} PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/generated")

# Keep the linker guard beside the backend whose SRAM aperture it protects.
target_link_options(${COMPONENT_LIB} INTERFACE
    "-T${CMAKE_CURRENT_LIST_DIR}/${target_dir}/sram_guard.ld")
if(IDF_TARGET STREQUAL "esp32c61" OR IDF_TARGET STREQUAL "esp32s31")
    target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=phy_write_gain_mem")
endif()
if(IDF_TARGET STREQUAL "esp32c2")
    target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=soc_get_available_memory_regions")
endif()
if(IDF_TARGET STREQUAL "esp32c3")   # no FPU: the integer decoder path
    set(ELRS_FIXED ON)
endif()
if(IDF_TARGET STREQUAL "esp32s3" AND CONFIG_SPIRAM)   # ring build: whole-packet windows, buffers in PSRAM
    set_source_files_properties(elrs/elrs_lora.c PROPERTIES COMPILE_DEFINITIONS "ELRS_CHBUF_PSRAM=1;ELRS_MAX_CH_SAMP=3840")
elseif(IDF_TARGET STREQUAL "esp32s3")   # little heap: channel buffer in ring bank 1 (CPU-owned in burst mode)
    set_source_files_properties(elrs/elrs_lora.c PROPERTIES COMPILE_DEFINITIONS "ELRS_CHBUF_ADDR=0x3fcc0000u;ELRS_SC16=1;ELRS_SC16_SCALE=2048.0f;ELRS_STAGE1_SIMD_ADDR=0x3fccb000u")
endif()
if((IDF_TARGET STREQUAL "esp32" OR IDF_TARGET STREQUAL "esp32c3") AND ELRS_FIXED)
    # integer-only DDC/FFT path (the decoder variant for FPU-less ESP32-C3/C6/C5)
    set_source_files_properties(elrs/elrs_lora.c PROPERTIES COMPILE_DEFINITIONS "ELRS_FIXED=1")
endif()
foreach(probe IN LISTS probes)
    if(${probe})
        target_compile_definitions(${COMPONENT_LIB} PRIVATE "${probe}=1")
    endif()
endforeach()

if(IDF_TARGET STREQUAL "esp32c5")
    target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=phy_chip_set_chan_ana")
elseif(IDF_TARGET STREQUAL "esp32c61" OR IDF_TARGET STREQUAL "esp32s31")
    target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=phy_set_channel_rfpll_freq")
else()
    target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=chip_v7_set_chan_ana")
endif()

include("common/rx_calibration_link.cmake")

if(IDF_TARGET STREQUAL "esp32s3" OR IDF_TARGET STREQUAL "esp32c3")
    target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=set_rx_gain_table")
endif()

if(IDF_TARGET STREQUAL "esp32h2")
    target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=write_gain_mem")
endif()
