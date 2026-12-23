file(GLOB_RECURSE APP_SOURCES
     "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp"
     "${CMAKE_CURRENT_SOURCE_DIR}/src/*.c")

idf_component_register(
  SRCS ${APP_SOURCES}
  INCLUDE_DIRS "src"
  REQUIRES
    esp_timer
    esp_driver_gpio
    esp_driver_spi
    esp_driver_mcpwm
    esp_driver_ledc
    esp_driver_usb_serial_jtag
    vfs
)

target_compile_options(${COMPONENT_LIB} PRIVATE
  -Wno-unused-variable
  -Wno-unused-but-set-variable
  -Wno-sign-compare
  -Wno-reorder
  -Wno-missing-field-initializers
  -Wno-volatile
)
