register_fprime_module(
  AUTOCODER_INPUTS "${CMAKE_CURRENT_LIST_DIR}/ModeManager.fpp"
  SOURCES "${CMAKE_CURRENT_LIST_DIR}/ModeManager.cpp"
  HEADERS "${CMAKE_CURRENT_LIST_DIR}/ModeManager.hpp"
  DEPENDS Components_Ports
)
