module Flight {

  # Base IDs: 0xDSSCCxxx (D = deployment 1, SS = subtopology, CC = component)
  module Default {
    constant QUEUE_SIZE = 64
    constant STACK_SIZE = 64 * 1024
  }

  # ---------------------------------------------------------------- active
  # Rate groups off a 10 Hz base tick: 10 Hz, 1 Hz, 0.1 Hz
  instance rg10Hz: Svc.ActiveRateGroup base id 0x10001000 \
    queue size Default.QUEUE_SIZE stack size Default.STACK_SIZE priority 50
  instance rg1Hz: Svc.ActiveRateGroup base id 0x10002000 \
    queue size Default.QUEUE_SIZE stack size Default.STACK_SIZE priority 49
  instance rg0_1Hz: Svc.ActiveRateGroup base id 0x10003000 \
    queue size Default.QUEUE_SIZE stack size Default.STACK_SIZE priority 48
  instance cmdSeq: Svc.CmdSequencer base id 0x10004000 \
    queue size Default.QUEUE_SIZE stack size Default.STACK_SIZE priority 40

  # ---------------------------------------------------------------- passive
  instance rateGroupDriver: Svc.RateGroupDriver base id 0x10011000
  instance simHub: Components.SimHub base id 0x10012000
  instance adcs: Components.Adcs base id 0x10013000
  instance modeMgr: Components.ModeManager base id 0x10014000
  instance eps: Components.Eps base id 0x10015000
  instance limitMon: Components.LimitMonitor base id 0x10016000
  instance tlmSplit: Svc.ComSplitter base id 0x10017000
  instance evtSplit: Svc.ComSplitter base id 0x10018000
  instance recorder: Components.Recorder base id 0x10019000
  instance uplinkGate: Components.UplinkGate base id 0x1001A000
  instance fdir: Components.Fdir base id 0x1001B000
}
