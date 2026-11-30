register_fprime_module(
  AUTOCODER_INPUTS "${CMAKE_CURRENT_LIST_DIR}/Recorder.fpp"
  SOURCES "${CMAKE_CURRENT_LIST_DIR}/Recorder.cpp"
  HEADERS "${CMAKE_CURRENT_LIST_DIR}/Recorder.hpp"
  DEPENDS Components_Ports
)
