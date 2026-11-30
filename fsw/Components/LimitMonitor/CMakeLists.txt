register_fprime_module(
  AUTOCODER_INPUTS "${CMAKE_CURRENT_LIST_DIR}/LimitMonitor.fpp"
  SOURCES "${CMAKE_CURRENT_LIST_DIR}/LimitMonitor.cpp"
  HEADERS "${CMAKE_CURRENT_LIST_DIR}/LimitMonitor.hpp"
  DEPENDS Components_Ports
)
