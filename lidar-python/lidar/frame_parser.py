"""
Step 2: Parse AA55 packets and extract distance + angle data.

The M1C1_Mini sends frames with header AA 55 00 19 (standard scan).
Each frame contains 14 distance measurements and angle info.
"""
from __future__ import annotations

from dataclasses import dataclass


@dataclass
class LidarPoint:
    """A single distance measurement with its angle."""
    angle_deg: float
    distance_mm: int


@dataclass
class LidarFrame:
    """One complete AA55 packet decoded."""
    points: list[LidarPoint]
    start_angle_deg: float
    end_angle_deg: float
    raw_bytes: bytes


class FrameParser:
    """
    Feeds raw bytes, returns complete AA55 frames when detected.
    
    Protocol (CSPC / M1C1_MiniV2):
    - Bytes 0-1: AA 55         (header)
    - Byte  2:   00            (packet type indicator)
    - Byte  3:   N             (number of measurement points, e.g. 0x19 = 25)
    - Bytes 4-5: Start angle   (little-endian, 0.01° units)
    - Bytes 6-7: End angle     (little-endian, 0.01° units)
    - Bytes 8-9: Checksum      (not validated)
    - Bytes 10..: N × 3-byte points → [quality, dist_lo, dist_hi]
    - Total frame size: 10 + N*3  (e.g. 85 bytes for N=25, 70 bytes for N=20)
    """

    HEADER = bytes.fromhex("AA 55")
    PACKET_TYPE_STATUS = bytes.fromhex("01 01")
    HEADER_LEN = 10
    BYTES_PER_POINT = 3
    MAX_FRAME_LENGTH = HEADER_LEN + 255 * BYTES_PER_POINT

    def __init__(self):
        self.buffer = bytearray()
        self.frames_decoded = 0
        self.frames_skipped = 0

    def feed_byte(self, byte: int) -> LidarFrame | None:
        """
        Feed a single byte. Returns a LidarFrame when one is complete, else None.
        """
        self.buffer.append(byte)

        # Keep buffer bounded (don't let garbage accumulate)
        if len(self.buffer) > self.MAX_FRAME_LENGTH * 4:
            idx = self.buffer.find(self.HEADER)
            if idx > 0:
                del self.buffer[:idx]
            elif idx < 0:
                self.buffer.clear()

        # Try to decode frames
        while len(self.buffer) >= self.HEADER_LEN:
            if self.buffer[0:2] != self.HEADER:
                del self.buffer[0]
                continue

            # byte 2: packet-type flag, byte 3: point count (for scan packets)
            num_points = self.buffer[3]
            frame_len = self.HEADER_LEN + num_points * self.BYTES_PER_POINT

            # Sanity check — scan packets carry 1..~64 points
            if self.buffer[2] != 0x00 or not (1 <= num_points <= 64):
                # Non-scan / status packet — shift past this header and keep looking
                del self.buffer[0]
                self.frames_skipped += 1
                continue

            if len(self.buffer) < frame_len:
                # Need more bytes
                return None

            frame = self._decode_frame(bytes(self.buffer[:frame_len]))
            del self.buffer[:frame_len]
            if frame:
                self.frames_decoded += 1
                return frame

        return None

    def _decode_frame(self, packet: bytes) -> LidarFrame | None:
        """Decode a single 40-byte packet into angle + distance points.
        
        Format (from datasheet):
        [0-1]   AA 55           (header)
        [2]     00              (packet type indicator)
        [3]     19              (number of measurements, in this case 0x19=25, but variable)
        [4-5]   Start angle (little-endian, in 0.01 degree units)
        [6-7]   Stop angle (little-endian, in 0.01 degree units)
        [8-9]   Checksum (2 bytes, not validated here)
        [10-39] Distance measurements (3 bytes each normally, but variable)
        
        Distance formula: distance = (Si_L + Si_H<<8)>>2
        """
        if len(packet) < 10:
            return None

        try:
            # Byte 3: Number of sampling points
            num_points = packet[3]
            
            # Bytes 4-5: Start angle (little-endian, in 0.01 degree units)
            start_angle_raw = packet[4] | (packet[5] << 8)
            start_angle_deg = start_angle_raw / 100.0

            # Bytes 6-7: Stop angle (little-endian, in 0.01 degree units)
            stop_angle_raw = packet[6] | (packet[7] << 8)
            stop_angle_deg = stop_angle_raw / 100.0

            # Handle wrap-around (e.g., 359° to 1°)
            angle_diff = stop_angle_deg - start_angle_deg
            if angle_diff < 0:
                angle_diff += 360.0

            points = []
            step = angle_diff / (num_points - 1) if num_points > 1 else 0

            # Distance data starts at byte 10
            # Each measurement is 3 bytes: [quality, dist_lo, dist_hi]
            for i in range(num_points):
                current_angle = (start_angle_deg + i * step) % 360

                idx = self.HEADER_LEN + i * self.BYTES_PER_POINT
                if idx + 2 >= len(packet):
                    break

                # byte 0: quality/intensity (unused), bytes 1-2: distance LE in mm
                distance_mm = packet[idx + 1] | (packet[idx + 2] << 8)

                # Filter: > 100mm excludes zero/near-zero markers, < 8000mm is sensor max
                if 100 < distance_mm < 8000:
                    points.append(LidarPoint(angle_deg=current_angle, distance_mm=distance_mm))

            if points:
                return LidarFrame(
                    points=points,
                    start_angle_deg=start_angle_deg,
                    end_angle_deg=stop_angle_deg,
                    raw_bytes=packet,
                )

        except Exception as e:
            print(f"[WARN] Frame decode error: {e}")

        return None

    def get_stats(self) -> dict:
        """Return parser statistics."""
        return {
            "frames_decoded": self.frames_decoded,
            "frames_skipped": self.frames_skipped,
            "buffer_size": len(self.buffer),
        }
