"""No ground segment: the receiver never locks and the modem never has room."""
import struct

from fdirsim.bridge.protocol import DeviceFrame


class NullRadio:
    def step(self, t, truth, tx_frames, switches):
        return [], DeviceFrame(struct.pack("<HBBI", 0, int(switches.get("tx", False)), 0, 0))

    def finish(self, out_dir):
        pass
