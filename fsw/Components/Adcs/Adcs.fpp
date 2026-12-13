module Components {

  @ Attitude determination and control (10 Hz). Sensors are read as raw device
  @ frames and calibrated here. Determination: gyro propagation + star-tracker
  @ complementary filter with gyro-bias estimation; CSS sun vector; GPS orbit.
  @ Control: B-dot detumble (MTQ), sun-safe (RW), nadir MRP-PD (RW),
  @ MTQ momentum management with magnetometer/MTQ time-sharing.
  passive component Adcs {

    sync input port run: Svc.Sched
    sync input port modeIn: Sim.ModeSet
    sync input port statusGet: Sim.AdcsStatus
    @ FDIR interface: self-assessment out, permits in, memory scrub
    sync input port healthGet: Sim.AdcsHealthGet
    sync input port permitIn: Sim.AdcsPermit
    sync input port scrub: Sim.Scrub
    output port devRead: Sim.DevRead
    output port devWrite: Sim.DevWrite

    time get port timeCaller
    telemetry port tlmOut
    event port logOut
    text event port logTextOut
    command recv port cmdIn
    command reg port cmdRegOut
    command resp port cmdResponseOut

    @ Set a control/estimation gain: 0 Kp_nadir, 1 Kd_nadir, 2 K_sun, 3 Kd_sun, 4 K_bdot, 5 K_dump, 6 dump_on_mNms, 7 dump_off_mNms
    sync command SET_GAIN(idx: U8, value: F32)
    @ Force re-initialisation of the attitude estimate at the next star tracker fix
    sync command RESET_ESTIMATE()

    telemetry Mode: Sim.Mode
    telemetry RateEstDeg: Sim.F32x3
    telemetry RateNormDeg: F32
    telemetry BiasEstDegHr: Sim.F32x3
    telemetry QBN: Sim.F32x4
    telemetry AttValid: bool
    telemetry AttUncertDeg: F32
    telemetry StStatus: U8
    telemetry StAgeS: F32
    telemetry SunVecB: Sim.F32x3
    telemetry SunValid: bool
    telemetry MagBnT: Sim.F32x3
    telemetry WheelRpm: Sim.F32x4
    telemetry WheelRpmMax: F32
    telemetry WheelFailMask: U8
    telemetry HWheelsmNms: F32
    telemetry PointErrDeg: F32
    telemetry RwTorqueCmdmNm: Sim.F32x4
    telemetry MtqCmdAm2: Sim.F32x3
    telemetry Dumping: bool
    telemetry GpsValid: bool
    telemetry GyroValid: bool

    event StLost(status: U8) severity warning low format "Star tracker solution lost (status {})"
    event StAcquired() severity activity high format "Star tracker solution acquired"
    event EstimateInit() severity activity high format "Attitude estimate initialised from star tracker"
    event GyroStale(ticks: U32) severity warning high format "Gyro data stale for {} ticks"
  }
}
