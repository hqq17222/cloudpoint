"""
简化版 LAS 文件读取和可视化
使用基本的 Python 库，不依赖 Open3D
"""

import struct
import numpy as np
from pathlib import Path
import logging

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)


def read_las_header(file_path: str):
    """
    手动读取 LAS 文件头信息
    LAS 1.4 格式规范
    """
    with open(file_path, 'rb') as f:
        # 读取公共文件头 (375 bytes for LAS 1.4)
        header = {}
        
        # File Signature (4 bytes)
        header['signature'] = f.read(4).decode('ascii')
        logger.info(f"文件签名: {header['signature']}")
        
        # File Source ID (2 bytes)
        header['source_id'] = struct.unpack('<H', f.read(2))[0]
        
        # Global Encoding (2 bytes)
        header['global_encoding'] = struct.unpack('<H', f.read(2))[0]
        
        # Project ID GUID (16 bytes)
        f.read(16)
        
        # Version Major/Minor (2 bytes)
        header['version_major'] = struct.unpack('<B', f.read(1))[0]
        header['version_minor'] = struct.unpack('<B', f.read(1))[0]
        logger.info(f"LAS 版本: {header['version_major']}.{header['version_minor']}")
        
        # System Identifier (32 bytes)
        header['system_id'] = f.read(32).decode('ascii', errors='ignore').strip()
        logger.info(f"系统标识: {header['system_id']}")
        
        # Generating Software (32 bytes)
        header['software'] = f.read(32).decode('ascii', errors='ignore').strip()
        logger.info(f"生成软件: {header['software']}")
        
        # File Creation Day/Year (4 bytes)
        header['creation_day'] = struct.unpack('<H', f.read(2))[0]
        header['creation_year'] = struct.unpack('<H', f.read(2))[0]
        
        # Header Size (2 bytes)
        header['header_size'] = struct.unpack('<H', f.read(2))[0]
        
        # Offset to point data (4 bytes)
        header['offset_to_points'] = struct.unpack('<I', f.read(4))[0]
        logger.info(f"点数据偏移: {header['offset_to_points']}")
        
        # Number of Variable Length Records (4 bytes)
        header['num_vlrs'] = struct.unpack('<I', f.read(4))[0]
        
        # Point Data Record Format (1 byte)
        f.seek(104)
        header['point_format'] = struct.unpack('<B', f.read(1))[0]
        logger.info(f"点记录格式: {header['point_format']}")
        
        # Point Data Record Length (2 bytes)
        header['point_length'] = struct.unpack('<H', f.read(2))[0]
        logger.info(f"点记录长度: {header['point_length']}")
        
        # Legacy Number of point records (4 bytes)
        f.seek(107)
        header['num_points_legacy'] = struct.unpack('<I', f.read(4))[0]
        
        # Legacy Number of points by return (20 bytes)
        f.read(20)
        
        # X/Y/Z scale factors (24 bytes)
        f.seek(131)
        header['x_scale'] = struct.unpack('<d', f.read(8))[0]
        header['y_scale'] = struct.unpack('<d', f.read(8))[0]
        header['z_scale'] = struct.unpack('<d', f.read(8))[0]
        logger.info(f"缩放因子: X={header['x_scale']}, Y={header['y_scale']}, Z={header['z_scale']}")
        
        # X/Y/Z offsets (24 bytes)
        header['x_offset'] = struct.unpack('<d', f.read(8))[0]
        header['y_offset'] = struct.unpack('<d', f.read(8))[0]
        header['z_offset'] = struct.unpack('<d', f.read(8))[0]
        logger.info(f"偏移量: X={header['x_offset']}, Y={header['y_offset']}, Z={header['z_offset']}")
        
        # Max/Min X/Y/Z (48 bytes)
        header['x_max'] = struct.unpack('<d', f.read(8))[0]
        header['x_min'] = struct.unpack('<d', f.read(8))[0]
        header['y_max'] = struct.unpack('<d', f.read(8))[0]
        header['y_min'] = struct.unpack('<d', f.read(8))[0]
        header['z_max'] = struct.unpack('<d', f.read(8))[0]
        header['z_min'] = struct.unpack('<d', f.read(8))[0]
        
        logger.info(f"X 范围: [{header['x_min']:.2f}, {header['x_max']:.2f}]")
        logger.info(f"Y 范围: [{header['y_min']:.2f}, {header['y_max']:.2f}]")
        logger.info(f"Z 范围: [{header['z_min']:.2f}, {header['z_max']:.2f}]")
        
        # 对于 LAS 1.4，读取扩展的点数记录
        if header['version_major'] == 1 and header['version_minor'] >= 4:
            f.seek(247)
            header['num_points'] = struct.unpack('<Q', f.read(8))[0]  # 8 bytes for 1.4
        else:
            header['num_points'] = header['num_points_legacy']
        
        logger.info(f"点记录数: {header['num_points']:,}")
        
        return header


def read_las_points_simple(file_path: str, max_points: int = 100000):
    """
    简化版 LAS 点读取
    只读取 XYZ 坐标
    """
    header = read_las_header(file_path)
    
    point_format = header['point_format']
    point_length = header['point_length']
    offset_to_points = header['offset_to_points']
    num_points = min(header['num_points'], max_points)
    
    x_scale, y_scale, z_scale = header['x_scale'], header['y_scale'], header['z_scale']
    x_offset, y_offset, z_offset = header['x_offset'], header['y_offset'], header['z_offset']
    
    points = []
    
    with open(file_path, 'rb') as f:
        # 跳到点数据开始位置
        f.seek(offset_to_points)
        
        # 根据点格式读取数据
        for i in range(num_points):
            try:
                point_data = f.read(point_length)
                if len(point_data) < point_length:
                    break
                
                # 解析 XYZ (所有格式都有)
                # X, Y, Z 都是 4 字节有符号整数 (long)
                x_raw = struct.unpack('<i', point_data[0:4])[0]
                y_raw = struct.unpack('<i', point_data[4:8])[0]
                z_raw = struct.unpack('<i', point_data[8:12])[0]
                
                # 转换为实际坐标
                x = x_raw * x_scale + x_offset
                y = y_raw * y_scale + y_offset
                z = z_raw * z_scale + z_offset
                
                points.append([x, y, z])
                
                if (i + 1) % 100000 == 0:
                    logger.info(f"已读取 {i+1:,} 点...")
                    
            except Exception as e:
                logger.warning(f"读取点 {i} 时出错: {e}")
                break
    
    points = np.array(points)
    logger.info(f"成功读取 {len(points):,} 点")
    
    return points, header


def analyze_point_cloud(points: np.ndarray):
    """分析点云基本统计信息"""
    logger.info("\n点云统计信息:")
    logger.info(f"  总点数: {len(points):,}")
    logger.info(f"  X 范围: [{points[:,0].min():.2f}, {points[:,0].max():.2f}]")
    logger.info(f"  Y 范围: [{points[:,1].min():.2f}, {points[:,1].max():.2f}]")
    logger.info(f"  Z 范围: [{points[:,2].min():.2f}, {points[:,2].max():.2f}]")
    logger.info(f"  高度范围: {points[:,2].max() - points[:,2].min():.2f} m")
    
    # 估算面积
    x_range = points[:,0].max() - points[:,0].min()
    y_range = points[:,1].max() - points[:,1].min()
    logger.info(f"  覆盖面积: ~{x_range * y_range:.0f} m²")


def save_to_xyz(points: np.ndarray, output_path: str):
    """保存为简单的 XYZ 格式"""
    logger.info(f"保存到: {output_path}")
    np.savetxt(output_path, points, fmt='%.3f', delimiter=' ')
    logger.info(f"已保存 {len(points):,} 点")


def main():
    """主程序"""
    las_file = r"C:\Users\cjy\Documents\WeChat Files\huangqqchenjy\FileStorage\File\2023-09\DJI_202309021106_026_Zenmuse-L1-mission.las"
    
    logger.info("=" * 60)
    logger.info("LAS 文件分析工具")
    logger.info("=" * 60)
    
    # 读取文件头
    header = read_las_header(las_file)
    
    # 读取部分点数据
    logger.info("\n读取点数据...")
    points, header = read_las_points_simple(las_file, max_points=50000)
    
    # 分析
    analyze_point_cloud(points)
    
    # 保存为 XYZ 格式（方便其他软件打开）
    output_file = r"C:\Users\cjy\.openclaw\workspace\projects\forest-qsm-pro\data\sample_points.xyz"
    Path(output_file).parent.mkdir(parents=True, exist_ok=True)
    save_to_xyz(points, output_file)
    
    logger.info("\n完成!")
    logger.info(f"样本数据已保存到: {output_file}")
    logger.info("你可以用 CloudCompare、MeshLab 等软件打开查看")


if __name__ == "__main__":
    main()
