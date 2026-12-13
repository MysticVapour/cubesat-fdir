module Components {

  @ Spacecraft mode manager (1 Hz). BOOT -> DETUMBLE/SAFE autonomously;
  @ SAFE -> NOMINAL only by ground command; NOMINAL <-> DOWNLINK on uplink
  @ carrier lock. Requests loads (payload, transmitter, star tracker) from the EPS.
  passive component ModeManager {

    sync input port run: Svc.Sched
    output port modeOut: [2] Sim.ModeSet
    output port loadReq: Sim.LoadRequest
    output port adcsStatus: Sim.AdcsStatus
    output port devRead: Sim.DevRead
    sync input port fdirCtl: Sim.ModeCtl

    time get port timeCaller
    telemetry port tlmOut
    event port logOut
    text event port logTextOut
    command recv port cmdIn
    command reg port cmdRegOut
    command resp port cmdResponseOut

    @ Command a mode. NOMINAL is accepted from SAFE/NOMINAL/DOWNLINK; SAFE is always accepted.
    sync command SET_MODE(mode: Sim.Mode)
    @ Enable/disable payload imaging while in NOMINAL
    sync command PAYLOAD_ENABLE(enable: bool)

    telemetry Mode: Sim.Mode
    telemetry TimeInModeS: U32
    telemetry SafeEntries: U32
    telemetry CarrierLock: bool
    telemetry TxOn: bool
    telemetry PayloadOn: bool

    event ModeChange(fromMode: Sim.Mode, toMode: Sim.Mode, reason: U8) severity activity high \
      format "Mode {} -> {} (reason {})"
    event ModeRejected(req: Sim.Mode, current: Sim.Mode) severity warning low \
      format "Mode request {} rejected in {}"
  }
}
