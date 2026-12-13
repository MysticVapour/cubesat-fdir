register_fprime_module(
  AUTOCODER_INPUTS "${CMAKE_CURRENT_LIST_DIR}/Adcs.fpp"
  SOURCES "${CMAKE_CURRENT_LIST_DIR}/Adcs.cpp" "${CMAKE_CURRENT_LIST_DIR}/AdcsFdi.cpp"
  HEADERS "${CMAKE_CURRENT_LIST_DIR}/Adcs.hpp"
  DEPENDS Components_Ports
)
