module Components {

  @ On-board data recorder (store-and-forward). Every housekeeping/event packet is
  @ written to a ring buffer (overwrite-oldest) and forwarded in real time while the
  @ downlink is up. During passes the oldest un-downlinked HK is played back, then
  @ science data, paced by the radio modem's free space. Science data volume comes
  @ from the payload device; its content is synthetic filler (only volume matters).
  @ The recorder is RAM-backed: an OBC reset loses its contents (see fidelity ledger).
  passive component Recorder {

    sync input port tlmIn: Fw.Com
    sync input port evtIn: Fw.Com
    output port tlmOut: Fw.Com
    output port evtOut: Fw.Com
    sync input port run: Svc.Sched
    output port devRead: Sim.DevRead

    time get port timeCaller
    telemetry port tlmOut2
    event port logOut
    text event port logTextOut
    command recv port cmdIn
    command reg port cmdRegOut
    command resp port cmdResponseOut

    @ Enable/disable automatic playback (HK then science) whenever the link is up
    sync command AUTO_DUMP(enable: bool)
    @ Enable/disable real-time forwarding
    sync command RT_ENABLE(enable: bool)
    @ Discard all recorded data
    sync command CLEAR()

    telemetry HkBytes: U32
    telemetry HkPendingBytes: U32
    telemetry HkOverwrittenBytes: U32
    telemetry SciBytes: U32
    telemetry SciLostBytes: U32
    telemetry SciDownBytes: U32
    telemetry RtPackets: U32
    telemetry PlaybackPackets: U32
    telemetry LinkUp: bool

    event HkOverflow() severity warning low format "HK recorder full: overwriting oldest data"
    event SciOverflow() severity warning low format "Science partition full: new data discarded"
  }
}
