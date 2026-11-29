from machine import Pin, SPI, PWM
import time, stm
from rf_core import (
    LoRa, MODES, RX_HZ, FREQS, CMD_CFG, CMD_CTR,
    unpack_cfg, parse_cmd, parse_sw, make_ack,
)

pwms = tuple(PWM(Pin(p), freq=50) for p in ("B6", "B7", "B8", "B9"))
stm.mem32[0x40020404] |= 0x03C0

spi = SPI(1, baudrate=8_000_000, polarity=0, phase=0)
lora = LoRa(spi=spi, cs="A4", rst="A3", busy="A2", dio1="A1")

fi = mi = 0
ri = 2
smin, smax, trim = [500] * 4, [2400] * 4, [0] * 4

_, sf, bw = MODES[mi]
lora.init(freq=FREQS[fi], sf=sf, bw=bw)
lora.start_rx(6)

t_telem = rx_cnt = tx_telem_cnt = 0

while True:
    pkt = lora.recv()
    if pkt:
        sw = parse_sw(pkt)
        if sw is not None:
            nfi, nmi, nri, seq = sw
            if 0 <= nfi < len(FREQS) and 0 <= nmi < len(MODES) and 0 <= nri < len(RX_HZ):
                ack = make_ack(nfi, nmi, nri, seq)
                for _ in range(2):
                    lora.send(ack, 250)
                    time.sleep_ms(5)
                fi, mi, ri = nfi, nmi, nri
                _, sf, bw = MODES[mi]
                lora.set_rf(FREQS[fi], sf, bw)
                lora.start_rx(6)
            continue

        cmd = parse_cmd(pkt)
        if cmd is not None:
            op, ch, v1, v2 = cmd
            if 0 <= ch < 4:
                if op == CMD_CFG:
                    smin[ch] = 500 + min(20, v1) * 100
                    smax[ch] = 500 + min(20, v2) * 100
                elif op == CMD_CTR:
                    trim[ch] = (v2 - 20) * 10
            continue

        if len(pkt) == 5:
            rx_cnt = (rx_cnt + 1) & 0xFF
            for i in range(4):
                us = max(500, min(2500, smin[i] + (pkt[i] * max(100, smax[i] - smin[i])) // 255 + trim[i]))
                pwms[i].duty_ns(us * 1000)

            cfg = unpack_cfg(pkt[4])
            if cfg is not None:
                _, _, ri = cfg

            rhz = RX_HZ[ri]
            now = time.ticks_ms()
            if rhz > 0 and time.ticks_diff(now, t_telem) >= (1000 // rhz):
                t_telem = now
                tx_telem_cnt = (tx_telem_cnt + 1) & 0xFF
                lora.send(bytes((rx_cnt, tx_telem_cnt, 0, 0)), 160)
                lora.start_rx(6)

    time.sleep_us(200)