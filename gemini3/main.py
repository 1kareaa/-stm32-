from machine import ADC, Pin, SPI
import time
from sx1262mini import SX1262Mini

# Настройка АЦП и радио
adcs = tuple(ADC(Pin(p)) for p in ('A0', 'A1', 'B0', 'B1'))
spi = SPI(1, baudrate=8_000_000, polarity=0, phase=0)

print("--- Инициализация Передатчика ---")
try:
    lora = SX1262Mini(spi=spi, cs='A4', rst='A3', busy='A2', dio1='B9')
    # Инициализация с выводом параметров
    lora.init(freq=868.0, sf=5, bw_khz=500.0, power_dbm=14)
    print("[OK] SX1262 успешно инициализирован.")
except Exception as e:
    print(f"[ERROR] Ошибка инициализации LoRa: {e}")

BOUNDS = ((25800, 40500), (27800, 44200), (15800, 58300), (10000, 59000))
last_log = time.ticks_ms()
packet_count = 0

while True:
    bytes_list = []
    for i in range(4):
        raw = adcs[i].read_u16()
        lo, hi = BOUNDS[i]
        val = (raw - lo) / (hi - lo) if hi > lo else 0.0
        val = max(0.0, min(1.0, val))
        bytes_list.append(int(val * 255))
    
    payload = bytes(bytes_list)
    
    try:
        lora.send(payload)
        packet_count += 1
    except Exception as e:
        print(f"[ERROR] Ошибка при отправке пакета: {e}")
    
    # Каждую секунду выводим лог, чтобы не забивать консоль
    if time.ticks_diff(time.ticks_ms(), last_log) > 1000:
        print(f"[LOG] Отправлено пакетов: {packet_count} | Текущие данные: {bytes_list}")
        last_log = time.ticks_ms()
        
    time.sleep_ms(10)

