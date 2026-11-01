idf_component_register(SRCS "heartbeat.c" INCLUDE_DIRS ".")

# Single source of truth for the wire format, shared with the Flipper app.
target_include_directories(${COMPONENT_LIB} PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../flipper")
