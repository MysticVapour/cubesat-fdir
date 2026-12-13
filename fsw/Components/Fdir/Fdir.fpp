module Components {

  @ Phase 2 FDIR supervisor (1 Hz). Collects self-assessments, declares faults,
  @ grants accommodation permits, takes short protective excursions to SAFE, and
  @ resumes operations without waiting for the ground. It runs on top of the
  @ baseline limit monitor, which stays armed. Disabled or silent = baseline.
  passive component Fdir {

    sync input port run: Svc.Sched
    output port adcsHealth: Sim.AdcsHealthGet
    output port adcsPermit: Sim.AdcsPermit
    output port epsHealth: Sim.EpsHealthGet
    output port modeCtl: Sim.ModeCtl
    output port limitCtl: Sim.LimitCtl
    output port scrub: [3] Sim.Scrub

    time get port timeCaller
    telemetry port tlmOut
    event port logOut
    text event port logTextOut
    command recv port cmdIn
    command reg port cmdRegOut
    command resp port cmdResponseOut

    @ Enable or disable the whole supervisor. Disabled = baseline behavior.
    sync command FDIR_ENABLE(enable: bool)
    @ Clear latched faults, the wheel exclusion and the action budgets
    sync command FDIR_RESET()

    telemetry FaultMask: U32
    telemetry Permits: U8
    telemetry WheelExcluded: U8
    telemetry VirtualGyro: bool
    telemetry Excursion: U8
    telemetry ResumesLeft: U8

    event FaultDeclared(fault: Sim.FdirFault, detail: U32, value: F32) severity warning high \
      format "Fault declared: {} (detail {}, value {})"
    event FaultCleared(fault: Sim.FdirFault) severity activity high format "Fault cleared: {}"
    event Excursion(cause: Sim.FdirFault, value: F32) severity activity high \
      format "Protective safe excursion: {} (value {})"
    event Resume(attempt: U8) severity activity high format "Autonomous return to NOMINAL (budget used {})"
    event ResumeBudgetSpent() severity warning high format "Autonomous resume budget spent: waiting for ground"
    event WheelExcluded(mask: U8) severity activity high format "Wheel set reconfigured, excluded mask {}"
    event AccommodationFailed(value: F32) severity warning high \
      format "Pointing {} deg after accommodation: baseline limits re-armed"
  }
}
