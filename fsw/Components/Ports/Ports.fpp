module Sim {
  @ Maximum raw device frame payload (bytes)
  constant DEV_FRAME_MAX = 64

  array DevBytes = [64] U8

  @ A raw device frame, exactly as the device delivered it on its bus
  struct DevFrame {
    valid: bool     @< a frame has ever been received from this device
    age: U32        @< FSW ticks since this frame arrived (sample-and-hold age)
    len: U16        @< number of valid bytes in data
    data: DevBytes
  }

  @ Device IDs on the simulated avionics bus (must match src/fdirsim/bridge/protocol.py)
  enum DevId : U8 {
    GYRO = 1
    STAR_TRACKER = 2
    CSS = 3
    MAG = 4
    RW_TACH = 5
    EPS = 6
    THERMAL = 7
    RADIO_STATUS = 9
    PAYLOAD = 10
    GPS = 12
    RW_CMD = 32
    MTQ_CMD = 33
    SWITCHES = 34
  }

  @ Read the latest frame from a device
  port DevRead(dev: U8) -> DevFrame

  @ Write a command frame to a device (sent to the device at end of tick)
  port DevWrite(dev: U8, frame: DevFrame)
}

module Sim {
  @ Spacecraft operating mode
  enum Mode : U8 {
    BOOT = 0
    DETUMBLE = 1
    SAFE = 2
    NOMINAL = 3
    DOWNLINK = 4
  }

  @ Mode broadcast from the mode manager
  port ModeSet(mode: Mode)

  @ Load requests from the mode manager to the EPS
  port LoadRequest(payload: bool, tx: bool, starTracker: bool)

  @ ADCS state summary for the mode manager (sync pull)
  port AdcsStatus(ref rateNormDeg: F32, ref sunlit: bool, ref attValid: bool) -> bool
}

module Sim {
  array F32x3 = [3] F32
  array F32x4 = [4] F32
}

# ---------------------------------------------------------------- Phase 2 FDIR
module Sim {
  @ Component named by an FDIR declaration
  enum FdirFault : U8 {
    NONE = 0
    REACTION_WHEEL = 1
    GYRO = 2
    STAR_TRACKER = 3
    MAGNETOMETER = 4
    SUN_SENSOR = 5
    SOLAR_ARRAY = 6
    BATTERY = 7
    HEATER = 8
    TRANSMITTER = 9
    COMPUTER_RESET = 10
    MEMORY = 11
  }

  @ ADCS self-assessment, evaluated from raw sensor frames only
  struct AdcsHealth {
    gyroBad: bool        @< gyro unusable (no data, or stuck output)
    gyroJumps: U32       @< bias steps found and absorbed
    stBad: bool          @< star tracker stuck, silent, or inconsistent
    magBad: bool         @< magnetometer stuck or inconsistent with the field model
    cssBad: U8           @< bit per sun-sensor head
    wheelStatus: U8      @< drive-reported failure bits
    wheelStalled: U8     @< bit per wheel: drag so high the wheel is useless
    wheelDrag: U8        @< bit per wheel: friction far above nominal
    virtualGyro: bool    @< rate comes from the dynamics observer
    attValid: bool
    attFine: bool        @< attitude known well enough to judge other sensors by it
    orbitValid: bool
    sunlit: I8           @< model: 1 sunlit, -1 eclipse, 0 unsure
    sunCosY: F32         @< model cosine between the Sun and the +Y solar face
    rateDeg: F32
    pointErrDeg: F32
  }
  port AdcsHealthGet(ref h: AdcsHealth)

  @ Accommodation permits, refreshed every second; they lapse after 5 s without refresh.
  @ bit 0 gyro substitution, 1 star tracker rejection, 2 magnetometer substitution,
  @ 3 sun vector substitution, 4 bias step absorption
  port AdcsPermit(permits: U8, wheelExclude: U8)

  @ FDIR -> mode manager: read state and optionally request SAFE / NOMINAL (reason 6)
  port ModeCtl(req: Mode, ref current: Mode, ref timeInMode: U32, ref lastReason: U8) -> bool

  @ FDIR -> limit monitor: mask entries already accommodated (only wheel status and gyro validity can be masked)
  port LimitCtl(inhibit: U32, ref trips: U32, ref violations: U32)

  @ EPS state for FDIR
  struct EpsHealth {
    valid: bool
    volts: F32
    soc: F32
    socVolt: F32      @< charge judged from voltage alone: coarse, but immune to a wrong assumed capacity
    battTemp: F32
    panelW: F32x3
    switchCmd: U16
    switchReadback: U16
  }
  port EpsHealthGet(ref h: EpsHealth)

  @ Compare protected memory with its golden copy, restore it, return the number of bytes corrected
  port Scrub() -> U32
}
