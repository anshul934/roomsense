import time
from roomsense.config import load_config
from roomsense.sources import RadarTcpSource

source = RadarTcpSource(load_config("config.json")["radars"][0])
try:
    while True:
        for frame in source.read(time.monotonic()):
            for t in frame:
                print(f"y={t.y:5.2f} m   speed={t.speed:+.2f} m/s")
        time.sleep(0.1)
except KeyboardInterrupt:
    source.close()