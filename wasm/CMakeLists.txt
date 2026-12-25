# With the Emscripten toolchain this builds the browser receiver and gathers the static page.
# With a native compiler it builds the reference program the parity test compares against.
if(NOT EMSCRIPTEN)
  add_executable(ft_native_reference native_reference.cpp)
  target_link_libraries(ft_native_reference PRIVATE ft_core)
  return()
endif()

set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_SOURCE_DIR}/params/tuned.txt")
file(READ "${CMAKE_SOURCE_DIR}/params/tuned.txt" FT_TUNED_PARAMS)
configure_file(tuned_params.hpp.in generated/tuned_params.hpp @ONLY)

add_executable(ft_wasm binding.cpp)
target_include_directories(ft_wasm PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/generated")
target_link_libraries(ft_wasm PRIVATE ft_core)
set_target_properties(ft_wasm PROPERTIES OUTPUT_NAME ft_receiver)
target_link_options(ft_wasm PRIVATE
  --no-entry
  -sMODULARIZE=1 -sEXPORT_ES6=1 -sENVIRONMENT=web,node
  -sFILESYSTEM=0 -sALLOW_MEMORY_GROWTH=1
  -sEXPORTED_RUNTIME_METHODS=HEAPF64,HEAPU8
  -sEXPORTED_FUNCTIONS=_ft_reset,_ft_set_channel,_ft_burst,_ft_fault,_ft_abort,_ft_advance,_ft_samples,_ft_sample_count,_ft_readings,_ft_reading_count,_ft_state,_ft_state_size,_ft_transitions,_ft_transition_count,_ft_bytes,_ft_byte_marks,_ft_byte_count)

# The deployable folder. docs/ is not part of it.
set(FT_SITE_DIR "${CMAKE_BINARY_DIR}/site")
add_custom_target(site
  COMMAND ${CMAKE_COMMAND} -E make_directory "${FT_SITE_DIR}"
  COMMAND ${CMAKE_COMMAND} -E copy_directory "${CMAKE_SOURCE_DIR}/web" "${FT_SITE_DIR}"
  COMMAND ${CMAKE_COMMAND} -E copy "$<TARGET_FILE:ft_wasm>" "$<TARGET_FILE_DIR:ft_wasm>/ft_receiver.wasm" "${FT_SITE_DIR}"
  DEPENDS ft_wasm)
