from machine import Pin
import framebuf, time

MODES = (("FAST", 5, 500.0), ("MED", 7, 250.0), ("LONG", 9, 125.0), ("MAX", 12, 125.0))
TX_HZ = (20, 50, 100, 200)
RX_HZ = (0, 1, 2, 5, 10)
FREQS = (868.0, 865.0, 869.5, 915.0)
CMD_CFG, CMD_CTR = 1, 2
HDR_CMD, HDR_SW, HDR_ACK = 0xA5, 0xA6, 0xA7


def crc8(b):
    c = 0
    for v in b:
        c ^= v
        for _ in range(8):
            c = ((c << 1) ^ 7) & 255 if c & 128 else (c << 1) & 255
    return c


def pack_cfg(fi, mi, ri):
    p = ((fi & 3) << 5) | ((mi & 3) << 3) | (ri & 7)
    x, par = p, 0
    while x:
        par ^= x & 1
        x >>= 1
    return (p << 1) | par


def unpack_cfg(b):
    par, p = b & 1, (b >> 1) & 127
    x, calc = p, 0
    while x:
        calc ^= x & 1
        x >>= 1
    if calc != par:
        return None
    fi, mi, ri = (p >> 5) & 3, (p >> 3) & 3, p & 7
    return (fi, mi, ri) if fi < len(FREQS) and mi < len(MODES) and ri < len(RX_HZ) else None


def make_pkt6(hdr, a, b, c, d):
    body = bytes((hdr & 255, a & 255, b & 255, c & 255, d & 255))
    return body + bytes((crc8(body),))


def parse_pkt6(pkt, hdr):
    if not pkt or len(pkt) != 6 or pkt[0] != hdr or crc8(pkt[:5]) != pkt[5]:
        return None
    return pkt[1], pkt[2], pkt[3], pkt[4]


def make_cmd(cmd, ch, v1, v2):
    return make_pkt6(HDR_CMD, cmd, ch, v1, v2)


def parse_cmd(pkt):
    return parse_pkt6(pkt, HDR_CMD)


def make_sw(fi, mi, ri, seq):
    return make_pkt6(HDR_SW, fi, mi, ri, seq)


def parse_sw(pkt):
    return parse_pkt6(pkt, HDR_SW)


def make_ack(fi, mi, ri, seq):
    return make_pkt6(HDR_ACK, fi, mi, ri, seq)


def parse_ack(pkt):
    return parse_pkt6(pkt, HDR_ACK)


class LoRa:
    def __init__(self, spi, cs, rst, busy, dio1):
        self.spi = spi
        self.cs, self.rst = Pin(cs, Pin.OUT, value=1), Pin(rst, Pin.OUT, value=1)
        self.busy, self.dio1 = Pin(busy, Pin.IN), Pin(dio1, Pin.IN)
        self.irq = False
        self.plen = 6
        self.dio1.irq(trigger=Pin.IRQ_RISING, handler=lambda _: setattr(self, "irq", True))

    def _wait(self, to=60):
        t0 = time.ticks_ms()
        while self.busy.value():
            if time.ticks_diff(time.ticks_ms(), t0) > to:
                self.cs(1)
                return False
        return True

    def cmd(self, op, data=b""):
        if not self._wait():
            return False
        self.cs(0)
        self.spi.write(bytes((op,)) + bytes(data))
        self.cs(1)
        return True

    def read(self, op, n):
        if not self._wait():
            return bytes(n)
        self.cs(0)
        self.spi.write(bytes((op, 0)))
        r = self.spi.read(n)
        self.cs(1)
        return r

    def _pkt(self, n):
        self.cmd(0x8C, bytes((0, 8, 0, n, 1, 0)))

    def init(self, freq=868.0, sf=5, bw=500.0, pwr=14):
        self.rst(0); time.sleep_ms(10); self.rst(1); time.sleep_ms(20)
        for op, d in (
            (0x97, b"\x02" + (5000 * 64 // 1000).to_bytes(3, "big")),
            (0x80, b"\x00"), (0x9D, b"\x01"), (0x96, b"\x01"), (0x8A, b"\x01"),
            (0x98, b"\xd7\xdb"), (0x95, b"\x04\x07\x00\x01"), (0x8F, b"\x00\x00"),
        ):
            self.cmd(op, d)
        self.set_rf(freq, sf, bw)
        self.set_pwr(pwr)

    def set_rf(self, freq, sf, bw):
        self.cmd(0x80, b"\x00")
        self.cmd(0x86, int(freq * (1 << 20)).to_bytes(4, "big"))
        b = {125.0: 4, 250.0: 5, 500.0: 6}.get(bw, 6)
        self.cmd(0x8B, bytes((sf, b, 1, 1 if sf >= 11 and bw <= 125.0 else 0)))

    def set_pwr(self, dbm):
        self.cmd(0x8E, bytes((max(-9, min(22, dbm)), 4)))

    def send(self, pkt, to=220):
        self.cmd(0x80, b"\x00")
        self._pkt(len(pkt))
        self.cmd(0x0E, b"\x00" + bytes(pkt))
        self.cmd(0x02, b"\xff\xff")
        self.cmd(0x08, b"\x00\x01\x00\x01\x00\x00\x00\x00")
        self.irq = False
        self.cmd(0x83, b"\x00\x00\x00")
        t0 = time.ticks_ms()
        while not self.irq:
            if time.ticks_diff(time.ticks_ms(), t0) > to:
                self.cmd(0x02, b"\xff\xff")
                self.cmd(0x80, b"\x00")
                return False
        self.cmd(0x02, b"\xff\xff")
        return True

    def start_rx(self, plen=6):
        self.plen = plen
        self.cmd(0x80, b"\x00")
        self._pkt(plen)
        self.cmd(0x02, b"\xff\xff")
        self.cmd(0x08, b"\x00\x02\x00\x02\x00\x00\x00\x00")
        self.irq = False
        self.cmd(0x82, b"\xff\xff\xff")

    def recv(self):
        if not self.irq:
            return None
        self.irq = False
        st = self.read(0x12, 2)
        self.cmd(0x02, b"\xff\xff")
        pkt = None
        if st[1] & 2:
            n, off = self.read(0x13, 2)
            if 0 < n <= 64 and self._wait():
                self.cs(0)
                self.spi.write(bytes((0x1E, off, 0)))
                pkt = self.spi.read(n)
                self.cs(1)
        self.start_rx(self.plen)
        return pkt


class UI(framebuf.FrameBuffer):
    def __init__(self, i2c, btns, addr=0x3C, deb=35):
        self.i2c, self.addr, self.deb = i2c, addr, deb
        self.buf = bytearray(128 * 8)
        super().__init__(self.buf, 128, 64, framebuf.MONO_VLSB)
        self.pins = [Pin(p, Pin.IN, Pin.PULL_UP) for p in btns]
        k = len(self.pins)
        self._raw, self._st, self._t, self._ev = [1] * k, [1] * k, [0] * k, [False] * k
        for c in (
            0xAE, 0x20, 0x00, 0xB0, 0xC8, 0x00, 0x10, 0x40, 0x81, 0xCF, 0xA1, 0xA6,
            0xA8, 0x3F, 0xA4, 0xD3, 0x00, 0xD5, 0x80, 0xD9, 0xF1, 0xDA, 0x12, 0xDB, 0x40, 0x8D, 0x14, 0xAF,
        ):
            self._cmd(c)
        self.fill(0); self.show()

    def _cmd(self, c):
        try:
            self.i2c.writeto(self.addr, bytes((0, c)))
        except OSError:
            pass

    def show(self):
        try:
            self._cmd(0x21); self._cmd(0); self._cmd(127)
            self._cmd(0x22); self._cmd(0); self._cmd(7)
            self.i2c.writeto(self.addr, b"\x40" + self.buf)
        except OSError:
            pass

    def poll(self):
        now = time.ticks_ms()
        for i, p in enumerate(self.pins):
            v = p.value()
            if v != self._raw[i]:
                self._raw[i], self._t[i] = v, now
            if time.ticks_diff(now, self._t[i]) >= self.deb and v != self._st[i]:
                self._st[i] = v
                if v == 0:
                    self._ev[i] = True

    def pressed(self, i):
        if 0 <= i < len(self._ev) and self._ev[i]:
            self._ev[i] = False
            return True
        return False


class Ctrl:
    def __init__(self, ui, lora, bounds):
        self.ui, self.lora = ui, lora
        self.bounds = [[lo, hi] for lo, hi in bounds]
        self.page = self.nav = self.item = 0
        self.tx_i, self.rx_i, self.f_i, self.m_i = 2, 2, 0, 0
        self._sw_seq = 0
        self.sw_state = "IDLE"
        self.cal = False
        self._cmin, self._cmax = [65535] * 4, [0] * 4
        self.ch = 0
        self.smin, self.smax, self.trim = [0] * 4, [19] * 4, [0] * 4
        self._cmd_q = []
        self.last_pkt = (0, 0, 0, 0)
        self.tx_ok = False
        self.tx_cnt = self.rx_cnt = self.last_rx = 0
        self.rx_in_total = self.tx_telem_total = 0
        self._prev_rx_b0 = self._prev_tx_b1 = None
        self._t_tx = self._t_rx = self._t_ui = 0
        self._dirty = True
        _, sf, bw = MODES[self.m_i]
        self.lora.set_rf(FREQS[self.f_i], sf, bw)

    def _wait_ack(self, t_fi, t_mi, t_ri, seq, win_ms):
        self.lora.start_rx(6)
        dl = time.ticks_add(time.ticks_ms(), win_ms)
        while time.ticks_diff(dl, time.ticks_ms()) > 0:
            resp = self.lora.recv()
            ack = parse_ack(resp)
            if ack and ack == (t_fi, t_mi, t_ri, seq):
                return True
            time.sleep_ms(2)
        return False

    def request_rf_switch(self, t_fi, t_mi):
        # Не меняем радио на пульте, пока приёмник не подтвердит приём команды переключения
        if t_fi == self.f_i and t_mi == self.m_i:
            return
        self._sw_seq = (self._sw_seq + 1) & 0xFF
        seq = self._sw_seq
        pkt = make_sw(t_fi, t_mi, self.rx_i, seq)
        tx_to = 650 if max(self.m_i, t_mi) >= 2 else 200
        ack_win = 500 if max(self.m_i, t_mi) >= 2 else 180
        ok = False
        for _ in range(5):
            if self.lora.send(pkt, tx_to) and self._wait_ack(t_fi, t_mi, self.rx_i, seq, ack_win):
                ok = True
                break
            time.sleep_ms(15)
        if ok:
            self.f_i, self.m_i = t_fi, t_mi
            _, sf, bw = MODES[self.m_i]
            self.lora.set_rf(FREQS[self.f_i], sf, bw)
            self.rx_cnt = self.rx_in_total = self.tx_telem_total = 0
            self._prev_rx_b0 = self._prev_tx_b1 = None
            self.sw_state = "SW OK"
        else:
            self.sw_state = "SW FAIL"
        self._t_tx = time.ticks_ms()
        self._dirty = True

    def read_sticks(self, adcs):
        out = []
        for i in range(4):
            r = adcs[i].read_u16()
            if self.cal:
                self._cmin[i] = min(self._cmin[i], r)
                self._cmax[i] = max(self._cmax[i], r)
            lo, hi = self.bounds[i]
            n = max(0.0, min(1.0, (r - lo) / (hi - lo))) if hi > lo else 0.0
            out.append(int(n * 255))
        return bytes(out)

    def _toggle_cal(self):
        if not self.cal:
            self._cmin, self._cmax, self.cal = [65535] * 4, [0] * 4, True
        else:
            self.cal = False
            for i in range(4):
                if self._cmax[i] - self._cmin[i] > 1000:
                    self.bounds[i] = [self._cmin[i], self._cmax[i]]
        self._dirty = True

    def _q_cmd(self, cmd):
        c = self.ch
        v2 = self.smax[c] if cmd == CMD_CFG else (self.trim[c] + 20)
        pkt = make_cmd(cmd, c, self.smin[c], v2)
        self._cmd_q = [pkt, pkt]

    def keys(self):
        self.ui.poll()
        u, d, back, ok = (self.ui.pressed(i) for i in range(4))
        n_items = 5 if self.page == 3 else 4
        if self.nav == 0:
            if u or d:
                self.page = (self.page + (-1 if u else 1)) % 5; self._dirty = True
            elif ok and self.page in (3, 4):
                self.item, self.nav, self._dirty = 0, 1, True
        elif self.nav == 1:
            if back:
                self.cal, self.nav, self._dirty = False, 0, True
            elif u or d:
                self.item = (self.item + (-1 if u else 1)) % n_items; self._dirty = True
            elif ok:
                if self.page == 3 and self.item == 4:
                    self._toggle_cal()
                else:
                    self.nav, self._dirty = 2, True
        else:
            if back or ok:
                self.nav, self._dirty = 1, True
            elif u or d:
                s = 1 if u else -1
                if self.page == 3:
                    if self.item == 0: self.tx_i = (self.tx_i + s) % len(TX_HZ)
                    elif self.item == 1: self.rx_i = (self.rx_i + s) % len(RX_HZ)
                    elif self.item == 2: self.request_rf_switch((self.f_i + s) % len(FREQS), self.m_i)
                    elif self.item == 3: self.request_rf_switch(self.f_i, (self.m_i + s) % len(MODES))
                elif self.page == 4:
                    c = self.ch
                    if self.item == 0: self.ch = (c + s) % 4
                    elif self.item == 1: self.trim[c] = max(-20, min(20, self.trim[c] + s)); self._q_cmd(CMD_CTR)
                    elif self.item == 2: self.smin[c] = max(0, min(self.smax[c] - 1, self.smin[c] + s)); self._q_cmd(CMD_CFG)
                    elif self.item == 3: self.smax[c] = max(self.smin[c] + 1, min(20, self.smax[c] + s)); self._q_cmd(CMD_CFG)
                self._dirty = True

    def step_tx(self, pkt4):
        now = time.ticks_ms()
        if time.ticks_diff(now, self._t_tx) < max(1, 1000 // TX_HZ[self.tx_i]):
            return
        self._t_tx = now
        self.last_pkt = pkt4
        out = self._cmd_q.pop(0) if self._cmd_q else (pkt4 + bytes((pack_cfg(self.f_i, self.m_i, self.rx_i),)))
        self.tx_ok = self.lora.send(out, 600 if self.m_i >= 2 else 180)
        if self.tx_ok:
            self.tx_cnt += 1

        rhz = RX_HZ[self.rx_i]
        if rhz > 0 and time.ticks_diff(now, self._t_rx) >= (1000 // rhz):
            self._t_rx = now
            self.lora.start_rx(6)
            dl = time.ticks_add(time.ticks_ms(), 220 if self.m_i >= 2 else 50)
            while time.ticks_diff(dl, time.ticks_ms()) > 0:
                resp = self.lora.recv()
                if resp and len(resp) == 4:
                    b0, b1 = resp[0], resp[1]
                    if self._prev_rx_b0 is None:
                        self.rx_in_total = b0
                        self.tx_telem_total = b1
                    else:
                        self.rx_in_total += (b0 - self._prev_rx_b0) & 0xFF
                        self.tx_telem_total += (b1 - self._prev_tx_b1) & 0xFF
                    self._prev_rx_b0, self._prev_tx_b1 = b0, b1
                    self.rx_cnt += 1
                    self.last_rx = time.ticks_ms()
                    self._dirty = True
                    break

    def draw(self):
        now = time.ticks_ms()
        if not self._dirty and time.ticks_diff(now, self._t_ui) < 80:
            return
        self._t_ui, self._dirty = now, False
        d = self.ui
        d.fill(0)
        p = self.page
        if p == 0:
            for y, s in enumerate((
                "TX STATUS",
                "State: " + ("SENDING" if self.tx_ok else "NO TX"),
                f"Rate : {TX_HZ[self.tx_i]}Hz",
                f"Freq : {FREQS[self.f_i]:.1f}",
                f"Mode : {MODES[self.m_i][0]} {self.sw_state}",
            )):
                d.text(s, 0, 0 if y == 0 else 2 + y * 12, 1)
        elif p == 1:
            d.text("STICKS 0-100%", 0, 0, 1)
            for i in range(4):
                pct = min(100, max(0, (self.last_pkt[i] * 100) // 255))
                x, fh = i * 32 + 4, (pct * 36) // 100
                d.rect(x, 12, 14, 38, 1)
                if fh > 0:
                    d.fill_rect(x + 1, 49 - fh, 12, fh, 1)
                d.text(str(pct), x - 2, 54, 1)
        elif p == 2:
            d.text("RX STATUS", 0, 0, 1)
            rhz = RX_HZ[self.rx_i]
            if rhz == 0:
                d.text("RX back: OFF", 0, 16, 1)
            else:
                st = "ONLINE" if (self.rx_cnt and time.ticks_diff(now, self.last_rx) < 3500) else "WAIT"
                tx_loss = max(0, self.tx_cnt - self.rx_in_total)
                rx_loss = max(0, self.tx_telem_total - self.rx_cnt)
                for y, s in enumerate((
                    f"Link : {st}",
                    f"Pkts : {self.rx_cnt} IN:{self.rx_in_total}",
                    f"TXL  : {tx_loss}",
                    f"RXL  : {rx_loss}",
                )):
                    d.text(s, 0, 14 + y * 12, 1)
        elif p == 3:
            d.text("VAL [1/2 *#]" if self.nav == 2 else ("SET [*1/2 #]" if self.nav == 1 else "RF/CAL [*]"), 0, 0, 1)
            lines = (
                f"TX:{TX_HZ[self.tx_i]}Hz",
                f"RX:{'OFF' if RX_HZ[self.rx_i] == 0 else str(RX_HZ[self.rx_i]) + 'Hz'}",
                f"FQ:{FREQS[self.f_i]:.1f}",
                f"MD:{MODES[self.m_i][0]}",
                f"STK:{'SAVE*' if self.cal else 'CAL*'}",
            )
            for idx, txt in enumerate(lines):
                pr = "[" + txt + "]" if self.nav == 2 and self.item == idx else (">" + txt if self.nav == 1 and self.item == idx else " " + txt)
                d.text(pr, 0, 12 + idx * 10, 1)
        else:
            c = self.ch
            d.text("VAL [1/2 *#]" if self.nav == 2 else ("SRV [*1/2 #]" if self.nav == 1 else "SERVO [*]"), 0, 0, 1)
            lines = (f"CH : {c + 1}", f"CTR: {self.trim[c]:+d}", f"MIN: {500 + self.smin[c] * 100}us", f"MAX: {500 + self.smax[c] * 100}us")
            for idx, txt in enumerate(lines):
                pr = "[" + txt + "]" if self.nav == 2 and self.item == idx else (">" + txt if self.nav == 1 and self.item == idx else " " + txt)
                d.text(pr, 0, 14 + idx * 12, 1)
        d.show()