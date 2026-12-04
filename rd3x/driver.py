import struct
import time

from .constants import *
from .datatypes import *
from .exceptions import *
from .protocol import *
from .serial_transport import *
from .ti_float import decode_ti_float

class Metric(IntEnum):
    VOLTAGE = 0
    CURRENT = 1
    POWER = 2
    VA = 3
    VAR = 4
    FREQUENCY = 5
    PHASE_ANGLE = 6
    PF = 7
    ANALOG_SENSE = 8
    DELTA_PHASE = 9
    DELTA_VOLTS = 10
    DELTA_WATTS = 11
    DELTA_VA = 12
    DELTA_VAR = 13
    X_DELTA_VAR = 14
    X_WYE_VAR = 15

class RD3X:

    def __init__(self, port):

        self.transport = SerialTransport(port)

    def close(self):
        self.transport.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


    def transact(self,command,payload=b""):

        packet = build_packet(command,payload)

        print(
            f"[RD3X TX] command=0x{command:02X} "
            f"payload={payload.hex(' ').upper()} "
            f"frame={packet.hex(' ').upper()}"
        )

        with self.transport.lock:

            self.transport.serial.reset_input_buffer()

            self.transport.serial.write(packet)

            self.transport.serial.flush()

            try:
                head = self.transport.read_exact(2)
            except RD3XTimeout:
                print(
                    f"[RD3X RX TIMEOUT] command=0x{command:02X} "
                    f"waiting for response header; "
                    f"bytes_waiting={self.transport.serial.in_waiting}"
                )
                raise

            print(f"[RD3X RX] command=0x{command:02X} header={head.hex(' ').upper()}")

            ack = head[0] & 0x0F

            if ack == Ack.DELAY:

                time.sleep(0.25)

                head = self.transport.read_exact(2)
                print(f"[RD3X RX] command=0x{command:02X} delayed_header={head.hex(' ').upper()}")

                ack = head[0] & 0x0F

            if ack == Ack.NO_DATA:

                frame = head + self.transport.read_exact(2)
                print(f"[RD3X RX] command=0x{command:02X} no_data_frame={frame.hex(' ').upper()}")

                return b""

            length_bytes = self.transport.read_exact(2)

            length = struct.unpack(">H",length_bytes)[0]

            payload = self.transport.read_exact(length)

            crc = self.transport.read_exact(2)

            frame = (head + length_bytes + payload + crc)

            print(
                f"[RD3X RX] command=0x{command:02X} "
                f"length={length} payload={payload.hex(' ').upper()} "
                f"frame={frame.hex(' ').upper()}"
            )

            if (struct.unpack(">H", crc)[0] != checksum(frame[:-2])):
                raise RD3XChecksumError()

            if ack == Ack.ERROR:

                code = struct.unpack(">H",payload[:2])[0]

                raise RD3XCommandError(command,code)

            return payload


    def identity(self):

        payload = self.transact(
            Command.IDENTITY,
            b""
        )

        fields = [

            x.replace("\x00", "").strip()

            for x in
            payload.decode(
                "latin-1"
            ).split(",")
        ]

        while len(fields) < 4:
            fields.append("")

        return Identity(
            model=fields[0],
            serial=fields[1],
            name=fields[2],
            firmware=fields[3]
        )


    def read_metric(
        self,
        metric
    ):

        payload = self.transact(

            Command.READ_INSTANTANEOUS,

            struct.pack(
                ">HH",
                metric,
                0xFFFD
            )
        )

        values = [

            decode_ti_float(
                payload[i:i+4]
            )

            for i in range(
                0,
                len(payload),
                4
            )
        ]

        return ThreePhaseValue(
            A=values[0],
            B=values[1],
            C=values[2],
            total=values[3]
        )


# ------------------------------------------------------------------
# Harmonics
# ------------------------------------------------------------------

    def start_voltage_harmonics(self):

        # payload = self.transact(CMD_TRIGGER_HARMONIC,bytes([0x02, 1]))
        payload = self.transact(CMD_TRIGGER_HARMONIC,bytes([0x02, 1,1,0]))

        while payload[0] != 2:
            
            time.sleep(0.05)

            payload = self.transact(CMD_TRIGGER_HARMONIC,bytes([0x00, 0x00]))

        print("Voltage Harmonics Ready")

    def start_current_harmonics(self):
        payload = self.transact(CMD_TRIGGER_HARMONIC,bytes([0x03, 1]))

        while payload[0] != 3:

            time.sleep(0.05)

            payload = self.transact(CMD_TRIGGER_HARMONIC,bytes([0x00, 0x00]))

        print("Current Harmonics Ready")

    def read_harmonic(
        self,
        harmonic: int,
        voltage: bool = True,
        phases=("A",),
        timeout: float = 5.0,
    ):
        """
        Read a single harmonic.

        Parameters
        ----------
        harmonic : int
            Harmonic number 1..50

        voltage : bool
            True  = voltage harmonic
            False = current harmonic

        phases : tuple
            Example:
                ("A",)
                ("A","B")
                ("A","B","C")

        timeout : float
            Timeout in seconds

        Returns
        -------
        dict
        """

        if not 2 <= harmonic <= 50:
            raise ValueError("harmonic must be 2..50 (the fundamental is excluded)")


        phases = tuple(phase.upper() for phase in phases)
        if not phases or len(set(phases)) != len(phases) or any(
            phase not in ("A", "B", "C") for phase in phases
        ):
            raise ValueError("phases must contain unique values from 'A', 'B', and 'C'")

        # RD-33 firmware 07.05.31 responds to command 28h with the requested
        # harmonic's status and data. In this response, each phase occupies
        # 14 bytes: status (1), harmonic number (1), then three TI floats.
        control = 0x02 if voltage else 0x03
        # On this RD-33/firmware, the requested data order is one less than
        # the harmonic index sent to command 28h (e.g. request 6 returns 5th).
        trigger_harmonic = harmonic + 1
        trigger = bytes((control, trigger_harmonic, 1, 0))
        payload = self.transact(CMD_TRIGGER_HARMONIC, trigger)

        wanted_status = HarmonicStatus.VOLTAGE_READY if voltage else HarmonicStatus.CURRENT_READY
        phase_offsets = {"A": 0, "B": 14, "C": 28}
        deadline = time.monotonic() + timeout

        while True:
            if all(
                len(payload) > phase_offsets[phase]
                and payload[phase_offsets[phase]] == wanted_status
                for phase in phases
            ):
                break

            if time.monotonic() >= deadline:
                raise TimeoutError(f"Harmonic {harmonic} analysis timed out")

            time.sleep(0.05)
            payload = self.transact(CMD_TRIGGER_HARMONIC, bytes((0x00, 0x00)))

        results = {}
        for phase in phases:
            data_start = phase_offsets[phase] + 1
            data_end = data_start + 13
            if len(payload) < data_end:
                raise RD3XProtocolError(
                    f"Expected at least {data_end} bytes for phase {phase}, "
                    f"received {len(payload)}"
                )

            device_harmonic = payload[data_start]
            if device_harmonic != trigger_harmonic:
                raise RD3XProtocolError(
                    f"Phase {phase}: requested device harmonic index "
                    f"{trigger_harmonic}, received {device_harmonic}"
                )

            results[phase] = {
                "harmonic": harmonic,
                "device_harmonic": device_harmonic,
                "amplitude": decode_ti_float(payload[data_start + 1:data_start + 5]),
                "phase": decode_ti_float(payload[data_start + 5:data_start + 9]),
                "distortion": decode_ti_float(payload[data_start + 9:data_start + 13]),
            }

        return results

    def read_harmonic_spectrum(
        self,
        voltage: bool = True,
        phases=("A",),
        harmonics=range(2, 51),
        timeout: float = 5.0,
    ):
        """Read a sequence of harmonic orders (2..50) one at a time.

        Returns a mapping of phase to harmonic order to measurement, e.g.
        {"A": {2: {"amplitude": ..., "phase": ..., "distortion": ...}}}.
        Each harmonic is triggered and read separately by command 28h.
        """
        harmonics = tuple(harmonics)
        if not harmonics:
            raise ValueError("harmonics must contain at least one order")
        if any(not 2 <= harmonic <= 50 for harmonic in harmonics):
            raise ValueError("all harmonic orders must be 2..50")

        phases = tuple(phase.upper() for phase in phases)
        spectrum = {phase: {} for phase in phases}
        for harmonic in harmonics:
            reading = self.read_harmonic(
                harmonic=harmonic,
                voltage=voltage,
                phases=phases,
                timeout=timeout,
            )
            for phase, values in reading.items():
                spectrum[phase][harmonic] = values
        return spectrum
