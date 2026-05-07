# Gerado automaticamente pelo PlatformIO — mantido compatível.
# Coloque portaSerial.h, portaSerial.cpp e main.cpp dentro de src/.

FILE(GLOB_RECURSE app_sources ${CMAKE_SOURCE_DIR}/src/*.*)

idf_component_register(
    SRCS ${app_sources}
    INCLUDE_DIRS "."
    REQUIRES driver esp_timer freertos
)
