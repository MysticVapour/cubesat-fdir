register_fprime_module(
  AUTOCODER_INPUTS "${CMAKE_CURRENT_LIST_DIR}/UplinkGate.fpp"
  SOURCES "${CMAKE_CURRENT_LIST_DIR}/UplinkGate.cpp"
  HEADERS "${CMAKE_CURRENT_LIST_DIR}/UplinkGate.hpp"
  DEPENDS Components_Ports
)
