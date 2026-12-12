"""Board packet format shared by the monitor, recorder and offline analysis."""

import json
import struct
import warnings
from pathlib import Path

# Packet header from firmware/common/stream/stream_packet.h, little-endian:
#   uint32 magic, uint16 source, uint16 length, uint32 seq
MAGIC = 0xC0DEC0DE
STREAM_MAGIC = struct.pack("<I", MAGIC)
STREAM_HEADER = struct.Struct("<IHHI")
STREAM_SRC_EMULATOR = 1
STREAM_SRC_LSM6DS3TRC = 2

# LSM6DS3TR-C payload (imu_payload_t in the XIAO's imu_sampler.h): uint8 CTRL1_XL,
# uint8 CTRL2_G, int16 temperature, then frames of [gx gy gz ax ay az] int16
IMU_HEADER = struct.Struct("<BBh")
IMU_AXES = 6
# Decoded from the register values each packet carries, per the datasheet's Tables 3, 51, 54
IMU_ODR_HZ = {1: 12.5, 2: 26, 3: 52, 4: 104, 5: 208, 6: 416, 7: 833, 8: 1660, 9: 3330, 10: 6660}
IMU_GYRO_DPS_PER_LSB = {0x2: 4.375e-3, 0x0: 8.75e-3, 0x4: 17.5e-3, 0x8: 35e-3, 0xC: 70e-3}  # CTRL2_G & 0x0E
IMU_ACCEL_G_PER_LSB = {0x0: 0.061e-3, 0x8: 0.122e-3, 0xC: 0.244e-3, 0x4: 0.488e-3}  # CTRL1_XL & 0x0C
IMU_TEMP_LSB_PER_DEGC = 256  # 0 LSB = 25 degC


def read_packets(ser):
    """Yield (source, seq, payload) for each stream packet, or None after a read that timed out.

    A packet only counts once the next magic follows its payload, so a magic that
    happens to appear inside the payload is not taken for a packet start.
    """
    buf = bytearray()
    while True:
        chunk = ser.read(ser.in_waiting or 1)
        if not chunk:
            yield None
            continue
        buf += chunk
        while True:
            start = buf.find(STREAM_MAGIC)
            if start < 0:
                del buf[:-3]  # keep a magic that may be split across reads
                break
            del buf[:start]
            if len(buf) < STREAM_HEADER.size:
                break
            _, source, length, seq = STREAM_HEADER.unpack_from(buf)
            end = STREAM_HEADER.size + length
            if len(buf) < end + len(STREAM_MAGIC):
                break
            if buf[end:end + len(STREAM_MAGIC)] != STREAM_MAGIC:
                del buf[:1]
                continue
            yield source, seq, bytes(buf[STREAM_HEADER.size:end])
            del buf[:end]


def block_settings(source: int, payload: bytes):
    """Return sample rate, scales, frames per block and temperature."""
    if source == STREAM_SRC_EMULATOR:
        if not payload or len(payload) % 4:
            raise ValueError("Invalid emulator block size")
        return 1000, None, None, len(payload) // 4, None
    if source != STREAM_SRC_LSM6DS3TRC:
        raise ValueError(f"Unknown packet source {source}")
    size = len(payload) - IMU_HEADER.size
    if size <= 0 or size % (2 * IMU_AXES):
        raise ValueError("Invalid IMU block size")
    xl, gyro, temp = IMU_HEADER.unpack_from(payload)
    try:
        fs = IMU_ODR_HZ[gyro >> 4]
        if IMU_ODR_HZ[xl >> 4] != fs:
            raise ValueError("Gyro and accelerometer sample rates differ")
        dps = IMU_GYRO_DPS_PER_LSB[gyro & 0x0E]
        g = IMU_ACCEL_G_PER_LSB[xl & 0x0C]
    except KeyError as e:
        raise ValueError(f"Unknown IMU settings {xl:#04x}, {gyro:#04x}") from e
    return fs, dps, g, size // (2 * IMU_AXES), 25 + temp / IMU_TEMP_LSB_PER_DEGC


def decode_imu(payload: bytes) -> dict | None:
    """Decode a single packet for the live monitor."""
    try:
        odr, dps, g, n, temperature = block_settings(STREAM_SRC_LSM6DS3TRC, payload)
    except ValueError:
        return None
    raw = struct.unpack_from(f"<{n * IMU_AXES}h", payload, IMU_HEADER.size)
    return {
        "fs": odr,
        "frames": n,
        "gyro_dps": [[raw[k * IMU_AXES + a] * dps for k in range(n)] for a in range(3)],
        "accel_g": [[raw[k * IMU_AXES + 3 + a] * g for k in range(n)] for a in range(3)],
        "temp_c": temperature,
    }


def decode_window(path: Path, window_s=(0, float("inf"))) -> tuple[dict, bytearray]:
    """Keep whole blocks. Missing sequence numbers still take up time."""
    samples, seqs, temperatures = bytearray(), [], []
    previous = None
    with path.open("rb") as f:
        while header := f.read(STREAM_HEADER.size):
            if len(header) < STREAM_HEADER.size:
                warnings.warn(f"{path.name}: incomplete final header ignored")
                break
            magic, source, length, seq = STREAM_HEADER.unpack(header)
            if magic != MAGIC:
                raise ValueError(f"{path.name}: invalid packet header")
            payload = f.read(length)
            if len(payload) < length:
                warnings.warn(f"{path.name}: incomplete final payload ignored")
                break

            imu = source == STREAM_SRC_LSM6DS3TRC
            settings = (source, length, payload[:2] if imu else None)
            if previous is None:
                first, expected = seq, settings
            elif seq <= previous or settings != expected:
                raise ValueError(f"{path.name}: sequence restarted or packet settings changed at block {seq}")
            previous = seq
            fs, dps, g, frames, temp = block_settings(source, payload)
            start = (seq - first) * frames
            if start >= window_s[0] * fs and start + frames <= window_s[1] * fs:
                seqs.append(seq)
                if imu:
                    temperatures.append(temp)
                    payload = payload[IMU_HEADER.size:]
                samples.extend(payload)

    if not seqs:
        raise ValueError(f"{path.name}: no complete blocks in the requested window")
    t0 = (seqs[0] - first) * frames / fs
    end = (seqs[-1] - first + 1) * frames / fs
    header = dict(columns=["gx", "gy", "gz", "ax", "ay", "az"] if imu else ["clean", "noisy"],
                  samples=frames * len(seqs), fs=fs, t0_s=t0, window_s=f"{t0:g}-{end:g}",
                  seq=seqs, frames_per_block=frames, lost_blocks=seqs[-1] - seqs[0] + 1 - len(seqs))
    if imu:
        header.update(gyro_scale=dps, accel_scale=g, temp=temperatures)
    return header, samples


def write_dataset(path: Path, output: Path, window_s, *, dataset=None, source_sha256=None):
    """Write a JSON header and interleaved little-endian samples for MATLAB and R."""
    header, samples = decode_window(path, window_s)
    imu = "gyro_scale" in header
    if dataset and not imu:
        raise ValueError("This experiment expects an IMU log")
    raw = output.with_suffix(".i16" if imu else ".u16")
    if path.resolve() in (raw.resolve(), output.resolve()) or output.suffix != ".json":
        raise ValueError("Choose a separate .json destination")
    if dataset is None and (raw.exists() or output.exists()):
        raise FileExistsError("Choose a new name for the decoded dataset")
    header.update(dataset=dataset or path.stem, source_sha256=source_sha256, samples_file=raw.name)
    output.parent.mkdir(parents=True, exist_ok=True)
    raw.write_bytes(samples)
    output.write_text(json.dumps(header) + "\n", encoding="utf-8")
