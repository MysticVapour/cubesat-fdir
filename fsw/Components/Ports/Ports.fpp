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
