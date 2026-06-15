#!/usr/bin/env python3
"""
Debug script - shows raw angles and distances to verify angle interpolation.
Place hand in front of LIDAR and run this - all points should have SAME angle.
"""
import argparse
from lidar.serial_reader import SerialReader
from lidar.frame_parser import FrameParser


def debug_angles(port: str, baud: int, num_frames: int = 10):
    """Collect N frames and show angles for each point."""
    
    reader = SerialReader(port, baud)
    parser = FrameParser()
    
    frame_count = 0
    
    print("Place hand in front of LIDAR and keep it still...")
    print("=" * 80)
    
    try:
        reader.open()
        
        while frame_count < num_frames:
            chunk = reader.read(100)
            if not chunk:
                continue
            
            for byte_val in chunk:
                frame = parser.feed_byte(byte_val)
                if frame:
                    frame_count += 1
                    
                    print(f"\n📊 FRAME {frame_count}")
                    print(f"   Start angle: {frame.start_angle_deg:.2f}°")
                    print(f"   End angle:   {frame.end_angle_deg:.2f}°")
                    print(f"   Points: {len(frame.points)}")
                    print(f"   {'Angle':<10} {'Distance':>10} {'X':>10} {'Y':>10}")
                    print("   " + "-" * 42)
                    
                    import math
                    for point in frame.points:
                        dist_m = point.distance_mm / 1000.0
                        angle_rad = math.radians(point.angle_deg)
                        x = dist_m * math.cos(angle_rad)
                        y = dist_m * math.sin(angle_rad)
                        print(f"   {point.angle_deg:7.2f}°  {dist_m:9.3f}m  {x:9.3f}m  {y:9.3f}m")
        
        reader.close()
    except KeyboardInterrupt:
        reader.close()
    
    print("\n" + "=" * 80)
    print("✅ Analysis complete")
    print("\n🔍 What to look for:")
    print("   - If hand is straight ahead: all angles should be SIMILAR (e.g., 270-290°)")
    print("   - If angles vary wildly: angle interpolation is WRONG")
    print("   - If distances cluster: that's CORRECT (surface of hand)")


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description="Debug LIDAR angle assignment")
    parser.add_argument('--port', default='COM14', help='Serial port (default: COM14)')
    parser.add_argument('--baud', type=int, default=153600, help='Baud rate (default: 153600)')
    parser.add_argument('--frames', type=int, default=10, help='Number of frames to collect (default: 10)')
    
    args = parser.parse_args()
    debug_angles(args.port, args.baud, args.frames)
