import csv
import importlib
from datetime import datetime
from pathlib import Path

import rd3x.driver

importlib.reload(rd3x.driver)

from rd3x.driver import RD3X


CMD_TRIGGER_HARMONIC = 0x28
CMD_READ_HARMONIC = 0x0F
BYTES_PER_VALUE = 4
VALUES_PER_HARMONIC = 3
BYTES_PER_HARMONIC = 12
MAX_RESPONSE_BYTES = 252

voltage = False
phases = ("A", "B", "C")
phases = ("A")

# with RD3X("COM3") as rd:
with RD3X("/dev/ttyUSB0") as rd:

    print(rd.identity())

    spectrum = rd.read_harmonic_spectrum(
        voltage=voltage,
        phases=phases,
        timeout=5.0,
    )

measurement = "voltage" if voltage else "current"
output_path = Path(
    f"harmonic_spectrum_{measurement}_{datetime.now():%Y%m%d_%H%M%S}.csv"
)
with output_path.open("w", newline="", encoding="utf-8") as csv_file:
    columns = (
        "measurement",
        "phase",
        "harmonic",
        "amplitude",
        "amplitude_unit",
        "phase_angle_deg",
        "distortion",
    )
    writer = csv.DictWriter(csv_file, fieldnames=columns)
    writer.writeheader()

    for phase in phases:
        for harmonic, values in spectrum[phase].items():
            writer.writerow({
                "measurement": measurement,
                "phase": phase,
                "harmonic": harmonic,
                "amplitude": values["amplitude"],
                "amplitude_unit": "V" if voltage else "A",
                "phase_angle_deg": values["phase"],
                "distortion": values["distortion"],
            })

print(f"Wrote {len(phases) * len(spectrum[phases[0]])} rows to {output_path}")

