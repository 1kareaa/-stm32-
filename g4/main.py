from machine import ADC, Pin, SPI, SoftI2C
import time
from rf_core import LoRa, UI, Ctrl

adcs = tuple(ADC(Pin(p)) for p in ("A0", "A1", "B0", "B1"))
spi = SPI(1, baudrate=8_000_000, polarity=0, phase=0)
lora = LoRa(spi=spi, cs="A4", rst="A3", busy="A2", dio1="B9")
lora.init(freq=868.0, sf=5, bw=500.0, pwr=14)

i2c = SoftI2C(scl=Pin("B10"), sda=Pin("B3"), freq=400_000)
ui = UI(i2c=i2c, btns=("B12", "B13", "B14", "B15"))
ctrl = Ctrl(ui, lora, ((25800, 40500), (27800, 44200), (15800, 58300), (10000, 59000)))

while True:
    pkt4 = ctrl.read_sticks(adcs)
    ctrl.step_tx(pkt4)
    ctrl.keys()
    ctrl.draw()
    time.sleep_us(200)