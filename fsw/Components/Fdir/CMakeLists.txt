register_fprime_module(
  AUTOCODER_INPUTS "${CMAKE_CURRENT_LIST_DIR}/Fdir.fpp"
  SOURCES "${CMAKE_CURRENT_LIST_DIR}/Fdir.cpp"
  HEADERS "${CMAKE_CURRENT_LIST_DIR}/Fdir.hpp"
  DEPENDS Components_Ports Os
)
