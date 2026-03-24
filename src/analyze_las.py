"""
纯 Python LAS 文件读取器
不依赖任何外部库
"""

import struct
from pathlib import Path


def read_las_header(file_path: str):
    """读取 LAS 文件头信息"""
    with open(file_path, 'rb') as f:
        header = {}
        
        # File Signature (4 bytes)
        header['signature'] = f.read(4).decode('ascii')
        print(f"文件签名: {header['signature']}")
        
        # File Source ID (2 bytes)
        header['source_id'] = struct.unpack('<H', f.read(2))[0]
        
        # Global Encoding (2 bytes)
        header['global_encoding'] = struct.unpack('<H', f.read(2))[0]
        
        # Project ID GUID (16 bytes) - skip
        f.read(16)
        
        # Version Major/Minor (2 bytes)
        header['version_major'] = struct.unpack('<B', f.read(1))[0]
        header['version_minor'] = struct.unpack('<B', f.read(1))[0]
        print(f"LAS 版本: {header['version_major']}.{header['version_minor']}")
        
        # System Identifier (32 bytes)
        header['system_id'] = f.read(32).decode('ascii', errors='ignore').strip()
        print(f"系统标识: {header['system_id']}")
        
        # Generating Software (32 bytes)
        header['software'] = f.read(32).decode('ascii', errors='ignore').strip()
        print(f"生成软件: {header['software']}")
        
        # File Creation Day/Year (4 bytes)
        header['creation_day'] = struct.unpack('<H', f.read(2))[0]
        header['creation_year'] = struct.unpack('<H', f.read(2))[0]
        print(f"创建日期: {header['creation_year']}年 第{header['creation_day']}天")
        
        # Header Size (2 bytes)
        header['header_size'] = struct.unpack('<H', f.read(2))[0]
        
        # Offset to point data (4 bytes)
        header['offset_to_points'] = struct.unpack('<I', f.read(4))[0]
        print(f"点数据偏移: {header['offset_to_points']} bytes")
        
        # Number of Variable Length Records (4 bytes)
        header['num_vlrs'] = struct.unpack('<I', f.read(4))[0]
        
        # Point Data Record Format (1 byte)
        f.seek(104)
        header['point_format'] = struct.unpack('<B', f.read(1))[0]
        print(f"点记录格式: {header['point_format']}")
        
        # Point Data Record Length (2 bytes)
        header['point_length'] = struct.unpack('<H', f.read(2))[0]
        print(f"点记录长度: {header['point_length']} bytes")
        
        # Legacy Number of point records (4 bytes)
        f.seek(107)
        header['num_points_legacy'] = struct.unpack('<I', f.read(4))[0]
        
        # Skip to scale factors
        f.seek(131)
        header['x_scale'] = struct.unpack('<d', f.read(8))[0]
        header['y_scale'] = struct.unpack('<d', f.read(8))[0]
        header['z_scale'] = struct.unpack('<d', f.read(8))[0]
        print(f"缩放因子: X={header['x_scale']:.6f}, Y={header['y_scale']:.6f}, Z={header['z_scale']:.6f}")
        
        # X/Y/Z offsets (24 bytes)
        header['x_offset'] = struct.unpack('<d', f.read(8))[0]
        header['y_offset'] = struct.unpack('<d', f.read(8))[0]
        header['z_offset'] = struct.unpack('<d', f.read(8))[0]
        print(f"偏移量: X={header['x_offset']:.2f}, Y={header['y_offset']:.2f}, Z={header['z_offset']:.2f}")
        
        # Max/Min X/Y/Z (48 bytes)
        header['x_max'] = struct.unpack('<d', f.read(8))[0]
        header['x_min'] = struct.unpack('<d', f.read(8))[0]
        header['y_max'] = struct.unpack('<d', f.read(8))[0]
        header['y_min'] = struct.unpack('<d', f.read(8))[0]
        header['z_max'] = struct.unpack('<d', f.read(8))[0]
        header['z_min'] = struct.unpack('<d', f.read(8))[0]
        
        print(f"\n空间范围:")
        print(f"  X: [{header['x_min']:.2f}, {header['x_max']:.2f}] ({header['x_max'] - header['x_min']:.2f} m)")
        print(f"  Y: [{header['y_min']:.2f}, {header['y_max']:.2f}] ({header['y_max'] - header['y_min']:.2f} m)")
        print(f"  Z: [{header['z_min']:.2f}, {header['z_max']:.2f}] ({header['z_max'] - header['z_min']:.2f} m)")
        
        # 对于 LAS 1.4，读取扩展的点数记录
        if header['version_major'] == 1 and header['version_minor'] >= 4:
            f.seek(247)
            header['num_points'] = struct.unpack('<Q', f.read(8))[0]
        else:
            header['num_points'] = header['num_points_legacy']
        
        print(f"\n点记录总数: {header['num_points']:,}")
        
        # 估算文件大小
        estimated_size = header['offset_to_points'] + header['num_points'] * header['point_length']
        print(f"估算数据大小: {estimated_size / 1024 / 1024:.1f} MB")
        
        return header


def sample_points(file_path: str, header: dict, sample_size: int = 1000):
    """采样部分点数据"""
    offset_to_points = header['offset_to_points']
    point_length = header['point_length']
    num_points = header['num_points']
    
    x_scale, y_scale, z_scale = header['x_scale'], header['y_scale'], header['z_scale']
    x_offset, y_offset, z_offset = header['x_offset'], header['y_offset'], header['z_offset']
    
    # 计算采样间隔
    step = max(1, num_points // sample_size)
    
    points = []
    
    with open(file_path, 'rb') as f:
        for i in range(0, min(num_points, sample_size * step), step):
            f.seek(offset_to_points + i * point_length)
            point_data = f.read(point_length)
            
            if len(point_data) < point_length:
                break
            
            # 解析 XYZ
            x_raw = struct.unpack('<i', point_data[0:4])[0]
            y_raw = struct.unpack('<i', point_data[4:8])[0]
            z_raw = struct.unpack('<i', point_data[8:12])[0]
            
            x = x_raw * x_scale + x_offset
            y = y_raw * y_scale + y_offset
            z = z_raw * z_scale + z_offset
            
            points.append((x, y, z))
    
    return points


def save_sample_xyz(points: list, output_path: str):
    """保存采样点为 XYZ 格式"""
    with open(output_path, 'w') as f:
        for p in points:
            f.write(f"{p[0]:.3f} {p[1]:.3f} {p[2]:.3f}\n")
    print(f"\n已保存 {len(points)} 个采样点到: {output_path}")


def main():
    """主程序"""
    las_file = r"C:\Users\cjy\Documents\WeChat Files\huangqqchenjy\FileStorage\File\2023-09\DJI_202309021106_026_Zenmuse-L1-mission.las"
    
    print("=" * 60)
    print("DJI Zenmuse L1 激光雷达数据分析")
    print("=" * 60)
    
    # 读取文件头
    header = read_las_header(las_file)
    
    # 采样部分点
    print("\n采样点数据...")
    sample_points_data = sample_points(las_file, header, sample_size=5000)
    
    # 计算采样点的统计信息
    if sample_points_data:
        xs = [p[0] for p in sample_points_data]
        ys = [p[1] for p in sample_points_data]
        zs = [p[2] for p in sample_points_data]
        
        print(f"\n采样点统计 (n={len(sample_points_data)}):")
        print(f"  X: [{min(xs):.2f}, {max(xs):.2f}]")
        print(f"  Y: [{min(ys):.2f}, {max(ys):.2f}]")
        print(f"  Z: [{min(zs):.2f}, {max(zs):.2f}]")
    
    # 保存采样点
    output_dir = Path(r"C:\Users\cjy\.openclaw\workspace\projects\forest-qsm-pro\data")
    output_dir.mkdir(parents=True, exist_ok=True)
    output_file = output_dir / "sample_5000.xyz"
    
    save_sample_xyz(sample_points_data, str(output_file))
    
    print("\n" + "=" * 60)
    print("分析完成!")
    print("=" * 60)
    print(f"\n你可以使用以下软件打开采样数据:")
    print(f"  - CloudCompare (推荐)")
    print(f"  - MeshLab")
    print(f"  - ParaView")
    print(f"\n文件位置: {output_file}")


if __name__ == "__main__":
    main()
