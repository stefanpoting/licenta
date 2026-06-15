#!/usr/bin/env python3
"""
Data validation tool - exports LIDAR data and analyzes it to verify it's real.
"""
import argparse
import csv
import statistics
from lidar.serial_reader import SerialReader
from lidar.frame_parser import FrameParser


def validate_lidar_data(port: str, baud: int, duration_sec: int = 10):
    """Collect LIDAR data and validate it's real (not synthetic)."""
    
    reader = SerialReader(port, baud)
    parser = FrameParser()
    
    all_distances = []
    all_angles = []
    frame_count = 0
    point_count = 0
    
    print(f"Collecting data for {duration_sec} seconds...")
    print("=" * 60)
    
    try:
        reader.open()
        import time
        start = time.time()
        
        while time.time() - start < duration_sec:
            chunk = reader.read(100)
            if not chunk:
                continue
            
            for byte_val in chunk:
                frame = parser.feed_byte(byte_val)
                if frame:
                    frame_count += 1
                    for point in frame.points:
                        dist_mm = point.distance_mm
                        
                        # Only count valid distances
                        if 100 < dist_mm < 8000:  # Reasonable LIDAR range
                            all_distances.append(dist_mm / 1000.0)
                            all_angles.append(point.angle_deg)
                            point_count += 1
        
        reader.close()
    except KeyboardInterrupt:
        reader.close()
    
    print(f"\n✅ COLLECTION COMPLETE")
    print(f"   Frames: {frame_count}")
    print(f"   Valid points: {point_count}")
    
    # === ANALYSIS ===
    if point_count == 0:
        print("❌ No valid data collected!")
        return
    
    print(f"\n📊 DISTANCE ANALYSIS (Real data should cluster, not scatter randomly)")
    print(f"   Min distance:  {min(all_distances):.3f} m")
    print(f"   Max distance:  {max(all_distances):.3f} m")
    print(f"   Mean distance: {statistics.mean(all_distances):.3f} m")
    print(f"   Median distance: {statistics.median(all_distances):.3f} m")
    print(f"   Stdev:         {statistics.stdev(all_distances):.3f} m")
    
    # Check if distances cluster (real) vs scatter (synthetic)
    stdev = statistics.stdev(all_distances)
    mean = statistics.mean(all_distances)
    cv = stdev / mean  # Coefficient of variation
    
    print(f"\n🔍 REALITY CHECK")
    print(f"   Coefficient of Variation: {cv:.3f}")
    if cv < 0.5:
        print(f"   ✅ REAL DATA - distances cluster well (walls at consistent distance)")
    else:
        print(f"   ⚠️  CHECK - distances scattered (might be noise or unusual room)")
    
    print(f"\n📐 ANGLE ANALYSIS (0°-360° sweep)")
    angle_counts = {}
    for angle in all_angles:
        bucket = int(angle / 45) * 45  # Group by 45° sectors
        angle_counts[bucket] = angle_counts.get(bucket, 0) + 1
    
    print(f"   Point distribution by angle:")
    for angle in sorted(angle_counts.keys()):
        count = angle_counts[angle]
        bar = "█" * (count // 20)
        print(f"      {angle:3d}°: {bar} ({count} points)")
    
    # Export to CSV for inspection
    csv_file = 'lidar_validation_data.csv'
    with open(csv_file, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['distance_m', 'angle_deg'])
        for dist, angle in zip(all_distances, all_angles):
            writer.writerow([f'{dist:.3f}', f'{angle:.2f}'])
    
    print(f"\n💾 Exported to: {csv_file}")
    print("=" * 60)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description="Validate LIDAR data is real")
    parser.add_argument('--port', default='COM14', help='Serial port (default: COM14)')
    parser.add_argument('--baud', type=int, default=153600, help='Baud rate (default: 153600)')
    parser.add_argument('--duration', type=int, default=10, help='Collection duration in seconds (default: 10)')
    
    args = parser.parse_args()
    validate_lidar_data(args.port, args.baud, args.duration)
