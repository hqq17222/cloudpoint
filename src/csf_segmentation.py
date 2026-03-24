"""
CSF (Cloth Simulation Filter) 地面分割实现
基于布料模拟算法，适合林业点云的地面分割

算法原理:
1. 将点云翻转 (Z轴反向)
2. 在上方放置一块"布料"网格
3. 布料在重力作用下下落，遇到点云时停止
4. 最终布料形状即为地面近似

参考: https://github.com/jianboqi/CSF
"""

import struct
import math
from pathlib import Path
from typing import List, Tuple, Optional
import logging

logging.basicConfig(level=logging.INFO, format='%(asctime)s - %(levelname)s - %(message)s')
logger = logging.getLogger(__name__)


class CSF:
    """
    Cloth Simulation Filter 实现
    
    参数:
        cloth_resolution: 布料网格分辨率 (默认 0.5m)
        max_iterations: 最大迭代次数 (默认 500)
        classification_threshold: 分类阈值 (默认 0.5m)
    """
    
    def __init__(self, cloth_resolution: float = 0.5, 
                 max_iterations: int = 500,
                 classification_threshold: float = 0.5):
        self.cloth_resolution = cloth_resolution
        self.max_iterations = max_iterations
        self.classification_threshold = classification_threshold
        
    def filter(self, points: List[Tuple[float, float, float]]) -> Tuple[List[int], List[int]]:
        """
        执行地面分割
        
        返回:
            ground_indices: 地面点索引列表
            non_ground_indices: 非地面点索引列表
        """
        if not points:
            return [], []
        
        logger.info(f"CSF 地面分割开始...")
        logger.info(f"  输入点数: {len(points)}")
        logger.info(f"  布料分辨率: {self.cloth_resolution}m")
        
        # 1. 计算边界框
        xs = [p[0] for p in points]
        ys = [p[1] for p in points]
        zs = [p[2] for p in points]
        
        min_x, max_x = min(xs), max(xs)
        min_y, max_y = min(ys), max(ys)
        min_z, max_z = min(zs), max(zs)
        
        logger.info(f"  范围: X[{min_x:.1f}, {max_x:.1f}], Y[{min_y:.1f}, {max_y:.1f}], Z[{min_z:.1f}, {max_z:.1f}]")
        
        # 2. 创建布料网格
        width = max_x - min_x
        height = max_y - min_y
        
        n_cols = max(2, int(width / self.cloth_resolution) + 1)
        n_rows = max(2, int(height / self.cloth_resolution) + 1)
        
        logger.info(f"  布料网格: {n_rows} x {n_cols} = {n_rows * n_cols} 个节点")
        
        # 3. 初始化布料 (在最高点上方)
        cloth_z = max_z + 1.0  # 在最高点上方 1m
        
        # 布料节点: (x, y, z, is_fixed)
        cloth = []
        for i in range(n_rows):
            row = []
            for j in range(n_cols):
                x = min_x + j * self.cloth_resolution
                y = min_y + i * self.cloth_resolution
                row.append([x, y, cloth_z, False])
            cloth.append(row)
        
        # 4. 将点云分配到网格
        grid_points = [[[] for _ in range(n_cols)] for _ in range(n_rows)]
        
        for idx, (x, y, z) in enumerate(points):
            col = min(int((x - min_x) / self.cloth_resolution), n_cols - 1)
            row = min(int((y - min_y) / self.cloth_resolution), n_rows - 1)
            grid_points[row][col].append((idx, z))
        
        # 5. 布料模拟 (简化版)
        # 每个布料节点下落到最近的点或地面
        for iteration in range(self.max_iterations):
            moved = False
            
            for i in range(n_rows):
                for j in range(n_cols):
                    if cloth[i][j][3]:  # 已固定
                        continue
                    
                    # 获取当前网格内的最低点
                    cell_points = grid_points[i][j]
                    if cell_points:
                        min_cell_z = min(z for _, z in cell_points)
                        
                        # 布料下落
                        current_z = cloth[i][j][2]
                        if current_z > min_cell_z:
                            # 下落到最低点
                            cloth[i][j][2] = min_cell_z
                            cloth[i][j][3] = True  # 固定
                            moved = True
            
            if not moved:
                logger.info(f"  布料模拟在 {iteration} 次迭代后收敛")
                break
            
            if (iteration + 1) % 100 == 0:
                logger.info(f"  迭代 {iteration + 1}/{self.max_iterations}...")
        
        # 6. 分类点云
        ground_indices = []
        non_ground_indices = []
        
        for idx, (x, y, z) in enumerate(points):
            col = min(int((x - min_x) / self.cloth_resolution), n_cols - 1)
            row = min(int((y - min_y) / self.cloth_resolution), n_rows - 1)
            
            cloth_z = cloth[row][col][2]
            
            # 如果点接近布料，则为地面点
            if abs(z - cloth_z) < self.classification_threshold:
                ground_indices.append(idx)
            else:
                non_ground_indices.append(idx)
        
        logger.info(f"  地面点: {len(ground_indices)} ({len(ground_indices)/len(points)*100:.1f}%)")
        logger.info(f"  非地面点: {len(non_ground_indices)} ({len(non_ground_indices)/len(points)*100:.1f}%)")
        
        return ground_indices, non_ground_indices


def read_las_points(file_path: str, max_points: Optional[int] = None) -> Tuple[List[Tuple[float, float, float]], dict]:
    """读取 LAS 文件的点坐标"""
    logger.info(f"读取 LAS 文件: {file_path}")
    
    with open(file_path, 'rb') as f:
        # 读取文件头
        signature = f.read(4).decode('ascii')
        if signature != 'LASF':
            raise ValueError(f"无效的 LAS 文件签名: {signature}")
        
        f.seek(24)  # 跳过到版本号
        version_major = struct.unpack('<B', f.read(1))[0]
        version_minor = struct.unpack('<B', f.read(1))[0]
        
        f.read(32)  # 跳过系统标识
        f.read(32)  # 跳过生成软件
        f.read(4)   # 跳过创建日期
        
        header_size = struct.unpack('<H', f.read(2))[0]
        offset_to_points = struct.unpack('<I', f.read(4))[0]
        
        f.read(4)   # 跳过 VLR 数量
        
        f.seek(104)
        point_format = struct.unpack('<B', f.read(1))[0]
        point_length = struct.unpack('<H', f.read(2))[0]
        
        f.seek(107)
        num_points_legacy = struct.unpack('<I', f.read(4))[0]
        
        # 读取缩放因子和偏移
        f.seek(131)
        x_scale = struct.unpack('<d', f.read(8))[0]
        y_scale = struct.unpack('<d', f.read(8))[0]
        z_scale = struct.unpack('<d', f.read(8))[0]
        x_offset = struct.unpack('<d', f.read(8))[0]
        y_offset = struct.unpack('<d', f.read(8))[0]
        z_offset = struct.unpack('<d', f.read(8))[0]
        
        # 对于 LAS 1.4，读取扩展点数
        if version_major == 1 and version_minor >= 4:
            f.seek(247)
            num_points = struct.unpack('<Q', f.read(8))[0]
        else:
            num_points = num_points_legacy
        
        if max_points and max_points < num_points:
            logger.info(f"将读取前 {max_points:,} 点 (总共 {num_points:,})")
            num_points = max_points
        else:
            logger.info(f"点数: {num_points:,}")
        
        # 读取点数据
        points = []
        f.seek(offset_to_points)
        
        for i in range(num_points):
            point_data = f.read(point_length)
            if len(point_data) < point_length:
                break
            
            x_raw = struct.unpack('<i', point_data[0:4])[0]
            y_raw = struct.unpack('<i', point_data[4:8])[0]
            z_raw = struct.unpack('<i', point_data[8:12])[0]
            
            x = x_raw * x_scale + x_offset
            y = y_raw * y_scale + y_offset
            z = z_raw * z_scale + z_offset
            
            points.append((x, y, z))
            
            if (i + 1) % 1000000 == 0:
                logger.info(f"  已读取 {i+1:,} 点...")
    
    header = {
        'version': f"{version_major}.{version_minor}",
        'point_format': point_format,
        'num_points': num_points,
        'x_scale': x_scale, 'y_scale': y_scale, 'z_scale': z_scale,
        'x_offset': x_offset, 'y_offset': y_offset, 'z_offset': z_offset
    }
    
    logger.info(f"成功读取 {len(points):,} 点")
    return points, header


def save_las_file(file_path: str, all_points: List[Tuple[float, float, float]], 
                  indices: List[int], header: dict):
    """保存 LAS 文件 (简化版，只保存 XYZ)"""
    logger.info(f"保存 LAS 文件: {file_path}")
    
    # 提取选中的点
    selected_points = [all_points[i] for i in indices]
    
    # 转换为原始坐标
    x_scale, y_scale, z_scale = header['x_scale'], header['y_scale'], header['z_scale']
    x_offset, y_offset, z_offset = header['x_offset'], header['y_offset'], header['z_offset']
    
    with open(file_path, 'wb') as f:
        # 写入简化版 LAS 1.2 文件头
        # File Signature
        f.write(b'LASF')
        # File Source ID
        f.write(struct.pack('<H', 0))
        # Global Encoding
        f.write(struct.pack('<I', 0))
        # GUID
        f.write(b'\x00' * 16)
        # Version
        f.write(struct.pack('<B', 1))  # Major
        f.write(struct.pack('<B', 2))  # Minor
        # System Identifier
        f.write(b'ForestQSM Pro        ')
        # Generating Software
        f.write(b'CSF Filter           ')
        # Creation Date
        f.write(struct.pack('<H', 84))   # Day
        f.write(struct.pack('<H', 2026)) # Year
        # Header Size
        f.write(struct.pack('<H', 227))
        # Offset to point data
        f.write(struct.pack('<I', 227))
        # Number of VLRs
        f.write(struct.pack('<I', 0))
        # Point Data Record Format
        f.write(struct.pack('<B', 0))  # Format 0 (minimal)
        # Point Data Record Length
        f.write(struct.pack('<H', 20))  # XYZ only
        # Legacy Number of point records
        f.write(struct.pack('<I', len(selected_points)))
        # Legacy Number of points by return
        f.write(struct.pack('<I', len(selected_points)))
        f.write(struct.pack('<I', 0))
        f.write(struct.pack('<I', 0))
        f.write(struct.pack('<I', 0))
        f.write(struct.pack('<I', 0))
        # Scale factors
        f.write(struct.pack('<d', x_scale))
        f.write(struct.pack('<d', y_scale))
        f.write(struct.pack('<d', z_scale))
        # Offsets
        f.write(struct.pack('<d', x_offset))
        f.write(struct.pack('<d', y_offset))
        f.write(struct.pack('<d', z_offset))
        # Max/Min
        xs = [p[0] for p in selected_points]
        ys = [p[1] for p in selected_points]
        zs = [p[2] for p in selected_points]
        f.write(struct.pack('<d', max(xs)))
        f.write(struct.pack('<d', min(xs)))
        f.write(struct.pack('<d', max(ys)))
        f.write(struct.pack('<d', min(ys)))
        f.write(struct.pack('<d', max(zs)))
        f.write(struct.pack('<d', min(zs)))
        
        # 写入点数据
        for x, y, z in selected_points:
            x_raw = int((x - x_offset) / x_scale)
            y_raw = int((y - y_offset) / y_scale)
            z_raw = int((z - z_offset) / z_scale)
            
            f.write(struct.pack('<i', x_raw))
            f.write(struct.pack('<i', y_raw))
            f.write(struct.pack('<i', z_raw))
            f.write(struct.pack('<H', 0))  # Intensity
            f.write(struct.pack('<B', 0))  # Flags
            f.write(struct.pack('<B', 0))  # Classification
            f.write(struct.pack('<B', 0))  # Scan Angle
            f.write(struct.pack('<B', 0))  # User Data
            f.write(struct.pack('<H', 0))  # Point Source ID
    
    logger.info(f"已保存 {len(selected_points):,} 点")


def save_xyz_file(file_path: str, points: List[Tuple[float, float, float]], indices: List[int]):
    """保存为 XYZ 文本格式"""
    logger.info(f"保存 XYZ 文件: {file_path}")
    
    with open(file_path, 'w') as f:
        for i in indices:
            x, y, z = points[i]
            f.write(f"{x:.3f} {y:.3f} {z:.3f}\n")
    
    logger.info(f"已保存 {len(indices):,} 点")


def main():
    """主程序"""
    # 文件路径
    input_file = r"C:\Users\cjy\Documents\WeChat Files\huangqqchenjy\FileStorage\File\2023-09\DJI_202309021106_026_Zenmuse-L1-mission.las"
    output_dir = Path(r"C:\Users\cjy\.openclaw\workspace\projects\forest-qsm-pro\data\segmented")
    output_dir.mkdir(parents=True, exist_ok=True)
    
    logger.info("=" * 60)
    logger.info("CSF 地面分割工具")
    logger.info("ForestQSM Pro - 黄青青教授")
    logger.info("=" * 60)
    
    try:
        # 1. 读取点云 (限制点数以避免内存问题)
        # 对于 1100万点，我们先处理 50万点作为测试
        max_points = 500000  # 可以根据内存调整
        points, header = read_las_points(input_file, max_points=max_points)
        
        # 2. 执行 CSF 地面分割
        csf = CSF(
            cloth_resolution=0.5,      # 0.5m 网格分辨率
            max_iterations=500,         # 最大迭代 500 次
            classification_threshold=0.3  # 0.3m 分类阈值
        )
        
        ground_indices, non_ground_indices = csf.filter(points)
        
        # 3. 保存结果
        logger.info("\n保存分割结果...")
        
        # 保存地面点
        ground_xyz = output_dir / "ground_points.xyz"
        save_xyz_file(str(ground_xyz), points, ground_indices)
        
        # 保存植被点
        vegetation_xyz = output_dir / "vegetation_points.xyz"
        save_xyz_file(str(vegetation_xyz), points, non_ground_indices)
        
        # 4. 保存 LAS 格式 (可选)
        # ground_las = output_dir / "ground_points.las"
        # save_las_file(str(ground_las), points, ground_indices, header)
        
        logger.info("\n" + "=" * 60)
        logger.info("地面分割完成!")
        logger.info("=" * 60)
        logger.info(f"\n输出文件:")
        logger.info(f"  地面点: {ground_xyz}")
        logger.info(f"  植被点: {vegetation_xyz}")
        logger.info(f"\n可以用 CloudCompare 打开查看:")
        logger.info(f"  1. 先打开 ground_points.xyz (灰色/棕色)")
        logger.info(f"  2. 再打开 vegetation_points.xyz (绿色)")
        logger.info(f"  3. 对比查看分割效果")
        
    except Exception as e:
        logger.error(f"处理失败: {e}", exc_info=True)


if __name__ == "__main__":
    main()
