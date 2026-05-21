#
# MIT License
# Copyright (c) 2025 Bastl Instruments
#

create_kastle2_app(
    APP_NAME "fx-witch"
    APP_USB_NAME "Kastle 2 FX Witch"
    APP_USB_PREFIX "K2FW_"
    APP_SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/AppFxWitch.cpp
)
