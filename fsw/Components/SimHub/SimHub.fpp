module Components {

  @ Simulation interface board. Owns the lockstep link to the simulator: it is the
  @ topology's time source, drives the rate groups once per tick, holds raw device
  @ frames (sample-and-hold), collects actuator command frames, and acts as the
  @ radio modem (Svc.Com adapter) with flow control set by the modem's free space.
  @ It carries only device bytes: there is no path for simulator truth.
  passive component SimHub {

    import Svc.Com

    @ Time source for the whole topology (on-board clock)
    sync input port timeGetPort: Fw.Time

    @ Drives the rate group driver once per tick
    output port cycleOut: Svc.Cycle

    @ Device bus
    sync input port devRead: Sim.DevRead
    sync input port devWrite: Sim.DevWrite

    @ Test-harness tap (EGSE umbilical): copies of every telemetry/event packet,
    @ logged by the simulator for analysis only (never seen by the ground model)
    sync input port egseIn: Fw.Com

    @ Watchdog stroke (forwarded to the hardware watchdog on the sim side)
    sync input port wdogStroke: Svc.WatchDog

    @ Buffers for uplinked bytes handed to the frame accumulator
    output port allocate: Fw.BufferGet
    output port deallocate: Fw.BufferSend

    time get port timeCaller
    command recv port cmdIn
    command reg port cmdRegOut
    command resp port cmdResponseOut

    @ Ground time correlation: add deltaUs to the on-board clock (software correction)
    sync command CLOCK_ADJUST(deltaUs: I64)

    telemetry port tlmOut
    event port logOut
    text event port logTextOut

    telemetry TickCount: U32
    telemetry RadioFramesTx: U32
    telemetry RadioBytesRx: U32
    telemetry RadioFreeSlots: U32
    telemetry WdogStrokes: U32
    telemetry ClockAdjUs: I64

    event TimeMark(tick: U64) severity activity low format "Time mark at tick {}"
    event SimLinkUp(tick: U64) severity activity high format "Simulation link up at tick {}"
    event UplinkAllocFailed(nbytes: U32) severity warning high format "Could not allocate {} B for uplink data"
  }
}
