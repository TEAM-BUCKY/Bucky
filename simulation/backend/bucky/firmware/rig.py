"""The robot's real sensor drivers, booted on the simulated board."""
from __future__ import annotations


class SensorRig:
    def __init__(self, fw) -> None:
        self.fw = fw
        self.bus = fw.make_sensor_bus()
        self.compass = fw.Compass()
        self.compass.begin(self.bus)
        while not self.compass.tick():
            fw.sim.advance_ns(1_000_000)
        self.compass.update()
        self.compass.reset()
        self.accel = fw.Accelerometer()
        self.accel.begin(self.bus)
        self.sonar = fw.Sonar()
        self.sonar.begin(fw.board.SONAR)
        for i in range(3):
            fw.encoder_init(i)
        ir_hw = fw.board.G_PORT1 if fw.board.G_PORT1_KIND == int(fw.GSensorKind.IR) \
            else fw.board.G_PORT2
        self.ir = fw.GPort()
        self.ir.begin(ir_hw, fw.GSensorKind.IR)
        self.ir_seq = self.ir.frameSequence()
        fw.sim.usb_read()

    def new_ir_frame(self):
        """The next 16-channel IR frame, or None when there is none yet."""
        if not self.ir.hasNewFrame(self.ir_seq):
            return None
        self.ir_seq = self.ir.frameSequence()
        return self.ir.readIR() or None
