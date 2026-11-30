module Components {

  @ Uplink command gate (simplified COP-1 FARM). Sits between the radio and the
  @ TC frame accumulator. Each TC frame carries one Space Packet; the gate checks
  @ the packet sequence count against the expected value and rejects duplicates /
  @ replays / out-of-order packets (count behind expected), accepting forward gaps
  @ up to WINDOW (lost frames). After an OBC boot the first valid count is learned.
  @ Malformed frames are passed on so the CCSDS deframers reject and report them.
  passive component UplinkGate {

    import Svc.Com

    time get port timeCaller
    telemetry port tlmOut
    event port logOut
    text event port logTextOut

    telemetry Accepted: U32
    telemetry Rejected: U32
    telemetry ExpectedSeq: U16

    event UplinkRejected(got: U16, expected: U16) severity warning high \
      format "Uplink frame rejected: sequence {} (expected {})"
    event UplinkGap(got: U16, expected: U16) severity warning low \
      format "Uplink sequence gap: got {} expected {}"
  }
}
