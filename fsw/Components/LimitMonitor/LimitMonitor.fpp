module Components {

  @ Baseline FDIR: classical limit checking (cFS Limit Checker style).
  @ Each table entry watches one telemetry channel (read back from the
  @ telemetry database), with red low/high limits, a persistence count and a
  @ mode mask. A persistent red violation with action SAFE starts the stored
  @ safe-mode sequence on the command sequencer.
  passive component LimitMonitor {

    sync input port run: Svc.Sched
    sync input port modeIn: Sim.ModeSet
    output port tlmGet: Fw.TlmGet
    output port seqRun: Svc.CmdSeqIn
    sync input port seqDone: Fw.CmdResponse
    sync input port fdirCtl: Sim.LimitCtl
    sync input port scrub: Sim.Scrub

    time get port timeCaller
    telemetry port tlmOut
    event port logOut
    text event port logTextOut
    command recv port cmdIn
    command reg port cmdRegOut
    command resp port cmdResponseOut

    sync command LIMIT_ENABLE(idx: U8, enable: bool)
    sync command LIMITS_ENABLE_ALL(enable: bool)

    telemetry Trips: U32
    telemetry LastTrip: U8
    telemetry ViolationMask: U32

    event LimitViolation(idx: U8, chanId: U32, value: F32, lo: F32, hi: F32) severity warning high \
      format "Limit {} (chan 0x{x}) violated: {} not in [{}, {}]"
    event LimitYellow(idx: U8, chanId: U32, value: F32, lo: F32, hi: F32) severity warning low \
      format "Limit {} (chan 0x{x}) yellow: {} not in [{}, {}]"
    event SafeSequenceDone(status: Fw.CmdResponse) severity activity high format "Safe-mode sequence finished: {}"
    event SafeSequenceStarted(idx: U8) severity warning high format "Limit {} -> safe-mode sequence started"
  }
}
