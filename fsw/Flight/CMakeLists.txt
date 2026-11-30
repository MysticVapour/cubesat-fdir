add_fprime_subdirectory("${CMAKE_CURRENT_LIST_DIR}/Top/")

register_fprime_deployment(
    SOURCES
        "${CMAKE_CURRENT_LIST_DIR}/Main.cpp"
    DEPENDS
        ${FPRIME_CURRENT_MODULE}_Top
        Os_Coop_Scheduler
    # Thread-virtualised, sim-time OSAL (see fsw/Os/Coop): deterministic lockstep execution
    CHOOSES_IMPLEMENTATIONS
        Os_Task_Coop
        Os_RawTime_Coop
)
