module Components {

  @ Electrical power & thermal control (1 Hz): EPS/thermal housekeeping decode,
  @ coulomb-counting SOC estimate, battery heater thermostat, load switching.
  passive component Eps {

    sync input port run: Svc.Sched
    sync input port loadReq: Sim.LoadRequest
    sync input port healthGet: Sim.EpsHealthGet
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

    @ Heater control: 0 = thermostat, 1 = forced on, 2 = forced off
    sync command HEATER_MODE(mode: U8)
    @ Override the SOC estimate
    sync command SOC_SET(soc: F32)

    telemetry BattVoltage: F32
    telemetry BattCurrent: F32
    telemetry SocEstimate: F32
    telemetry PanelCurrent: Sim.F32x3
    telemetry SolarPowerW: F32
    telemetry BattTemp: F32
    telemetry ObcTemp: F32
    telemetry WheelTemp: F32
    telemetry StructTemp: F32
    telemetry WingTemp: Sim.F32x3
    telemetry HeaterOn: bool
    telemetry SwitchCmd: U16
    telemetry SwitchReadback: U16
    telemetry EpsValid: bool

    event HeaterChange(heaterOn: bool) severity activity low format "Battery heater {}"
    event EpsStale() severity warning high format "EPS housekeeping stale"
  }
}
