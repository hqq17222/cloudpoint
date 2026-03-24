"""
单木分割 - 基于欧氏距离聚类
从植被点云中分割出单株树木

算法步骤:
1. 高度过滤 - 去除低矮植被
2. 欧氏距离聚类 - 分割单木
3. 过滤小聚类 - 去除噪声
4. 提取单木点云
"""

import struct
import math
from pathlib import Path
from typing import List, Tuple, Dict
import logging
from collections import defaultdict

logging.basicConfig(level=logging.INFO, format='%(asctime)s - %(levelname)s - %(message)s')
logger = logging.getLogger(__name__)


class Point3D:
    """3D 点类"""
    def __init__(self, x: float, y: float, z: float, idx: int = 0):
        self.x = x
        self.y = y
        self.z = z
        self.idx = idx
    
    def distance_to(self, other: 'Point3D') -> float:
        return math.sqrt((self.x - other.x)**2 + 
                        (self.y - other.y)**2 + 
                        (self.z - other.z)**2)
    
    def distance_to_2d(self, other: 'Point3D') -> float:
        return math.sqrt((self.x - other.x)**2 + (self.y - other.y)**2)
    
    def __repr__(self):
        return f"Point3D({self.x:.2f}, {self.y:.2f}, {self.z:.2f})"


class TreeSegmentation:
    """单木分割器"""
    
    def __init__(self, 
                 min_tree_height: float = 3.0,      # 最小树高
                 max_tree_height: float = 50.0,     # 最大树高
                 cluster_distance: float = 0.5,      # 聚类距离阈值
                 min_points_per_tree: int = 100,     # 单木最小点数
                 max_points_per_tree: int = 50000):  # 单木最大点数
        self.min_tree_height = min_tree_height
        self.max_tree_height = max_tree_height
        self.cluster_distance = cluster_distance
        self.min_points_per_tree = min_points_per_tree
        self.max_points_per_tree = max_points_per_tree
    
    def segment(self, points: List[Point3D], ground_z: float = None) -> Dict[int, List[Point3D]]:
        """
        执行单木分割
        
        返回:
            字典: {tree_id: [points]}
        """
        logger.info("=" * 60)
        logger.info("单木分割开始")
        logger.info("=" * 60)
        logger.info(f"输入点数: {len(points)}")
        
        # 1. 高度归一化
        if ground_z is None:
            ground_z = min(p.z for p in points)
            logger.info(f"估算地面高度: {ground_z:.2f}m")
        
        for p in points:
            p.height = p.z - ground_z
        
        # 2. 高度过滤 - 去除低矮植被和异常高点
        valid_points = [
            p for p in points 
            if self.min_tree_height <= p.height <= self.max_tree_height
        ]
        logger.info(f"高度过滤后: {len(valid_points)} 点 (高度范围 {self.min_tree_height}-{self.max_tree_height}m)")
        
        if len(valid_points) < self.min_points_per_tree:
            logger.warning("过滤后点数太少，无法进行分割")
            return {}
        
        # 3. 欧氏距离聚类 (简化版 DBSCAN)
        logger.info(f"开始聚类 (距离阈值: {self.cluster_distance}m)...")
        clusters = self._euclidean_clustering(valid_points)
        
        # 4. 过滤聚类
        valid_clusters = {}
        tree_id = 1
        
        for cluster_id, cluster_points in clusters.items():
            if self.min_points_per_tree <= len(cluster_points) <= self.max_points_per_tree:
                valid_clusters[tree_id] = cluster_points
                tree_id += 1
        
        logger.info(f"有效单木数量: {len(valid_clusters)}")
        
        # 5. 计算每棵树的统计信息
        for tree_id, tree_points in valid_clusters.items():
            stats = self._calculate_tree_stats(tree_points)
            logger.info(f"  Tree {tree_id}: {len(tree_points)} 点, "
                       f"高度: {stats['height']:.2f}m, "
                       f"冠幅: {stats['crown_diameter']:.2f}m")
        
        return valid_clusters
    
    def _euclidean_clustering(self, points: List[Point3D]) -> Dict[int, List[Point3D]]:
        """
        欧氏距离聚类 (简化版)
        
        使用网格加速的聚类算法
        """
        if not points:
            return {}
        
        # 构建网格索引
        grid_size = self.cluster_distance
        grid = defaultdict(list)
        
        # 计算边界
        min_x = min(p.x for p in points)
        min_y = min(p.y for p in points)
        
        # 将点分配到网格
        for p in points:
            grid_x = int((p.x - min_x) / grid_size)
            grid_y = int((p.y - min_y) / grid_size)
            grid[(grid_x, grid_y)].append(p)
        
        logger.info(f"网格大小: {grid_size}m, 网格数量: {len(grid)}")
        
        # 聚类
        unvisited = set(range(len(points)))
        point_list = points
        clusters = {}
        cluster_id = 0
        
        for i, p in enumerate(point_list):
            if i not in unvisited:
                continue
            
            # 开始新聚类
            cluster = []
            queue = [i]
            unvisited.remove(i)
            
            while queue:
                current_idx = queue.pop(0)
                current_point = point_list[current_idx]
                cluster.append(current_point)
                
                # 查找邻近网格的点
                grid_x = int((current_point.x - min_x) / grid_size)
                grid_y = int((current_point.y - min_y) / grid_size)
                
                # 检查周围 8 个网格
                for dx in [-1, 0, 1]:
                    for dy in [-1, 0, 1]:
                        neighbor_grid = (grid_x + dx, grid_y + dy)
                        for neighbor_point in grid.get(neighbor_grid, []):
                            neighbor_idx = neighbor_point.idx if hasattr(neighbor_point, 'idx') else point_list.index(neighbor_point)
                            if neighbor_idx in unvisited:
                                # 检查距离
                                dist = current_point.distance_to_2d(neighbor_point)
                                if dist <= self.cluster_distance:
                                    queue.append(neighbor_idx)
                                    unvisited.remove(neighbor_idx)
            
            if cluster:
                clusters[cluster_id] = cluster
                cluster_id += 1
                
                if cluster_id % 10 == 0:
                    logger.info(f"  已找到 {cluster_id} 个聚类...")
        
        logger.info(f"聚类完成，共 {len(clusters)} 个聚类")
        return clusters
    
    def _calculate_tree_stats(self, points: List[Point3D]) -> Dict:
        """计算单木统计信息"""
        heights = [p.height for p in points]
        xs = [p.x for p in points]
        ys = [p.y for p in points]
        
        # 树高
        tree_height = max(heights)
        
        # 冠幅 (2D 包围盒对角线)
        crown_width = max(xs) - min(xs)
        crown_depth = max(ys) - min(ys)
        crown_diameter = math.sqrt(crown_width**2 + crown_depth**2)
        
        # 位置 (中心点)
        center_x = sum(xs) / len(xs)
        center_y = sum(ys) / len(ys)
        
        return {
            'height': tree_height,
            'crown_diameter': crown_diameter,
            'crown_width': crown_width,
            'crown_depth': crown_depth,
            'center_x': center_x,
            'center_y': center_y,
            'n_points': len(points)
        }


def read_xyz_file(file_path: str) -> List[Point3D]:
    """读取 XYZ 文件"""
    logger.info(f"读取 XYZ 文件: {file_path}")
    
    points = []
    with open(file_path, 'r') as f:
        for i, line in enumerate(f):
            parts = line.strip().split()
            if len(parts) >= 3:
                x, y, z = float(parts[0]), float(parts[1]), float(parts[2])
                points.append(Point3D(x, y, z, idx=i))
    
    logger.info(f"成功读取 {len(points)} 点")
    return points


def save_tree_points(output_dir: Path, tree_id: int, points: List[Point3D]):
    """保存单木点云"""
    output_file = output_dir / f"tree_{tree_id:03d}.xyz"
    
    with open(output_file, 'w') as f:
        for p in points:
            f.write(f"{p.x:.3f} {p.y:.3f} {p.z:.3f}\n")
    
    return output_file


def save_summary(output_dir: Path, trees: Dict[int, List[Point3D]], 
                 segmentation: TreeSegmentation):
    """保存分割摘要"""
    summary_file = output_dir / "segmentation_summary.txt"
    
    with open(summary_file, 'w') as f:
        f.write("=" * 60 + "\n")
        f.write("单木分割结果摘要\n")
        f.write("ForestQSM Pro - 黄青青教授\n")
        f.write("=" * 60 + "\n\n")
        
        f.write(f"分割参数:\n")
        f.write(f"  最小树高: {segmentation.min_tree_height}m\n")
        f.write(f"  最大树高: {segmentation.max_tree_height}m\n")
        f.write(f"  聚类距离: {segmentation.cluster_distance}m\n")
        f.write(f"  最小点数: {segmentation.min_points_per_tree}\n")
        f.write(f"  最大点数: {segmentation.max_points_per_tree}\n\n")
        
        f.write(f"分割结果:\n")
        f.write(f"  检测到的单木数量: {len(trees)}\n\n")
        
        f.write("单木详细信息:\n")
        f.write("-" * 60 + "\n")
        f.write(f"{'ID':<6}{'点数':<10}{'树高(m)':<12}{'冠幅(m)':<12}{'位置 X':<12}{'位置 Y':<12}\n")
        f.write("-" * 60 + "\n")
        
        for tree_id in sorted(trees.keys()):
            points = trees[tree_id]
            stats = segmentation._calculate_tree_stats(points)
            f.write(f"{tree_id:<6}{stats['n_points']:<10}{stats['height']:<12.2f}"
                   f"{stats['crown_diameter']:<12.2f}{stats['center_x']:<12.2f}"
                   f"{stats['center_y']:<12.2f}\n")
        
        f.write("-" * 60 + "\n")
    
    logger.info(f"摘要已保存: {summary_file}")


def main():
    """主程序"""
    # 输入文件
    veg_file = r"C:\Users\cjy\.openclaw\workspace\projects\forest-qsm-pro\data\segmented\vegetation_points.xyz"
    
    # 输出目录
    output_dir = Path(r"C:\Users\cjy\.openclaw\workspace\projects\forest-qsm-pro\data\trees")
    output_dir.mkdir(parents=True, exist_ok=True)
    
    logger.info("=" * 60)
    logger.info("单木分割工具")
    logger.info("ForestQSM Pro - 黄青青教授")
    logger.info("=" * 60)
    
    try:
        # 1. 读取植被点
        points = read_xyz_file(veg_file)
        
        if len(points) < 1000:
            logger.error("点数太少，无法进行分割")
            return
        
        # 2. 创建分割器
        segmentation = TreeSegmentation(
            min_tree_height=3.0,      # 最小 3m
            max_tree_height=30.0,     # 最大 30m
            cluster_distance=0.8,      # 0.8m 聚类距离
            min_points_per_tree=200,   # 至少 200 点
            max_points_per_tree=10000  # 最多 10000 点
        )
        
        # 3. 执行分割
        trees = segmentation.segment(points)
        
        if not trees:
            logger.warning("未检测到单木")
            return
        
        # 4. 保存结果
        logger.info("\n保存单木点云...")
        for tree_id, tree_points in trees.items():
            output_file = save_tree_points(output_dir, tree_id, tree_points)
            if tree_id <= 5 or tree_id == len(trees):
                logger.info(f"  保存: {output_file.name} ({len(tree_points)} 点)")
            elif tree_id == 6:
                logger.info(f"  ... 还有 {len(trees) - 5} 棵树 ...")
        
        # 5. 保存摘要
        save_summary(output_dir, trees, segmentation)
        
        logger.info("\n" + "=" * 60)
        logger.info("单木分割完成!")
        logger.info("=" * 60)
        logger.info(f"\n输出目录: {output_dir}")
        logger.info(f"共检测到 {len(trees)} 棵单木")
        logger.info(f"\n可以用 CloudCompare 查看:")
        logger.info(f"  1. 打开 data\trees\ 目录")
        logger.info(f"  2. 查看 tree_001.xyz, tree_002.xyz 等文件")
        logger.info(f"  3. 对比不同树木的结构")
        logger.info(f"\n查看摘要: {output_dir / 'segmentation_summary.txt'}")
        
    except Exception as e:
        logger.error(f"处理失败: {e}", exc_info=True)


if __name__ == "__main__":
    main()
