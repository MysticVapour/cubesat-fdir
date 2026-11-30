# Cooperative OSAL for deterministic, sim-driven execution of stock F Prime.
register_os_implementation(Task Coop)
register_os_implementation(RawTime Coop)
register_fprime_module(
    Os_Coop_Scheduler
  SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/Scheduler.cpp"
  HEADERS
    "${CMAKE_CURRENT_LIST_DIR}/Scheduler.hpp"
  DEPENDS
    Os
    Fw_Types
)
