"""
ForestQSM Pro - Core QSM Reconstruction Module
基于 TreeQSM 和 SimpleForest 算法的 Python 实现

作者: 黄青青教授 & AI 助手
日期: 2026-03-24
"""

import numpy as np
import open3d as o3d
from typing import List, Tuple, Optional, Dict
from dataclasses import dataclass
from scipy.spatial import KDTree, ConvexHull
from scipy.optimize import least_squares
import logging

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)


@dataclass
class Cylinder:
    """圆柱体结构"""
    start: np.ndarray  # 起点 (x, y, z)
    end: np.ndarray    # 终点 (x, y, z)
    radius: float      # 半径
    length: float      # 长度
    direction: np.ndarray  # 方向向量
    branch_order: int  # 分枝阶数
    parent_id: Optional[int] = None  # 父圆柱ID
    children_ids: List[int] = None   # 子圆柱ID列表
    
    def __post_init__(self):
        if self.children_ids is None:
            self.children_ids = []
    
    def volume(self) -> float:
        """计算圆柱体积"""
        return np.pi * self.radius**2 * self.length
    
    def surface_area(self) -> float:
        """计算圆柱表面积"""
        return 2 * np.pi * self.radius * (self.radius + self.length)


@dataclass
class QSM:
    """定量结构模型"""
    cylinders: List[Cylinder]
    tree_id: str
    
    def total_volume(self) -> float:
        """总体积"""
        return sum(c.volume() for c in self.cylinders)
    
    def trunk_volume(self) -> float:
        """树干体积 (branch_order = 0)"""
        return sum(c.volume() for c in self.cylinders if c.branch_order == 0)
    
    def branch_volume(self) -> float:
        """分枝体积"""
        return sum(c.volume() for c in self.cylinders if c.branch_order > 0)
    
    def total_length(self) -> float:
        """总长度"""
        return sum(c.length for c in self.cylinders)
    
    def dbh(self) -> float:
        """胸径 (1.3m 处的直径)"""
        # 找到 1.3m 高度处的圆柱
        target_cylinders = [
            c for c in self.cylinders 
            if min(c.start[2], c.end[2]) <= 1.3 <= max(c.start[2], c.end[2])
        ]
        if target_cylinders:
            # 取最接近 1.3m 的圆柱
            target = min(target_cylinders, 
                        key=lambda c: abs((c.start[2] + c.end[2])/2 - 1.3))
            return target.radius * 2
        return 0.0
    
    def tree_height(self) -> float:
        """树高"""
        if not self.cylinders:
            return 0.0
        z_coords = []
        for c in self.cylinders:
            z_coords.extend([c.start[2], c.end[2]])
        return max(z_coords) - min(z_coords)
    
    def crown_diameter(self) -> float:
        """冠幅 (水平投影的最大距离)"""
        if not self.cylinders:
            return 0.0
        points = []
        for c in self.cylinders:
            points.append(c.start[:2])
            points.append(c.end[:2])
        points = np.array(points)
        # 计算凸包直径
        try:
            hull = ConvexHull(points)
            hull_points = points[hull.vertices]
            distances = np.linalg.norm(
                hull_points[:, None] - hull_points[None, :], axis=2
            )
            return np.max(distances)
        except:
            # 如果无法计算凸包，使用简单方法
            return np.max(points[:, 0]) - np.min(points[:, 0])


class PointCloudPreprocessor:
    """点云预处理"""
    
    @staticmethod
    def remove_outliers_statistical(pcd: o3d.geometry.PointCloud, 
                                     nb_neighbors: int = 50,
                                     std_ratio: float = 1.0) -> o3d.geometry.PointCloud:
        """统计滤波去噪"""
        logger.info(f"统计滤波: k={nb_neighbors}, std={std_ratio}")
        pcd_clean, _ = pcd.remove_statistical_outlier(
            nb_neighbors=nb_neighbors, 
            std_ratio=std_ratio
        )
        logger.info(f"去噪后点数: {len(pcd_clean.points)}")
        return pcd_clean
    
    @staticmethod
    def remove_outliers_radius(pcd: o3d.geometry.PointCloud,
                                nb_points: int = 2,
                                radius: float = 0.5) -> o3d.geometry.PointCloud:
        """半径滤波去噪"""
        logger.info(f"半径滤波: radius={radius}, min_points={nb_points}")
        pcd_clean, _ = pcd.remove_radius_outlier(
            nb_points=nb_points,
            radius=radius
        )
        logger.info(f"去噪后点数: {len(pcd_clean.points)}")
        return pcd_clean
    
    @staticmethod
    def downsample_voxel(pcd: o3d.geometry.PointCloud, 
                         voxel_size: float = 0.01) -> o3d.geometry.PointCloud:
        """体素下采样"""
        logger.info(f"体素下采样: voxel_size={voxel_size}")
        pcd_down = pcd.voxel_down_sample(voxel_size=voxel_size)
        logger.info(f"下采样后点数: {len(pcd_down.points)}")
        return pcd_down
    
    @staticmethod
    def segment_ground_ransac(pcd: o3d.geometry.PointCloud,
                               distance_threshold: float = 0.1,
                               ransac_n: int = 3,
                               num_iterations: int = 1000) -> Tuple[o3d.geometry.PointCloud, o3d.geometry.PointCloud]:
        """RANSAC 地面分割"""
        logger.info("RANSAC 地面分割...")
        plane_model, inliers = pcd.segment_plane(
            distance_threshold=distance_threshold,
            ransac_n=ransac_n,
            num_iterations=num_iterations
        )
        ground = pcd.select_by_index(inliers)
        vegetation = pcd.select_by_index(inliers, invert=True)
        logger.info(f"地面点数: {len(ground.points)}, 植被点数: {len(vegetation.points)}")
        return ground, vegetation
    
    @staticmethod
    def normalize_height(pcd: o3d.geometry.PointCloud, 
                         ground: o3d.geometry.PointCloud) -> o3d.geometry.PointCloud:
        """高度归一化"""
        # 计算地面平均高度
        ground_points = np.asarray(ground.points)
        ground_z = np.min(ground_points[:, 2])
        
        # 归一化
        pcd_normalized = o3d.geometry.PointCloud(pcd)
        points = np.asarray(pcd_normalized.points)
        points[:, 2] -= ground_z
        pcd_normalized.points = o3d.utility.Vector3dVector(points)
        
        logger.info(f"高度归一化: 地面高度={ground_z:.3f}m")
        return pcd_normalized


class SkeletonExtractor:
    """骨架提取器 - 基于 Dijkstra 算法"""
    
    def __init__(self, k_neighbors: int = 10):
        self.k = k_neighbors
    
    def extract(self, pcd: o3d.geometry.PointCloud) -> np.ndarray:
        """
        提取点云骨架
        
        算法步骤:
        1. 构建 KD-Tree
        2. 找到根节点 (最低点)
        3. 使用 Dijkstra 算法找到到根的最短路径
        4. 提取骨架点
        """
        points = np.asarray(pcd.points)
        n_points = len(points)
        
        logger.info(f"开始骨架提取，点数: {n_points}")
        
        # 构建 KD-Tree
        tree = KDTree(points)
        
        # 找到根节点 (z 值最小的点)
        root_idx = np.argmin(points[:, 2])
        logger.info(f"根节点索引: {root_idx}")
        
        # Dijkstra 算法
        distances = np.full(n_points, np.inf)
        distances[root_idx] = 0
        visited = np.zeros(n_points, dtype=bool)
        parents = np.full(n_points, -1, dtype=int)
        
        for _ in range(n_points):
            # 找到未访问的最小距离点
            unvisited_distances = np.where(visited, np.inf, distances)
            current = np.argmin(unvisited_distances)
            
            if distances[current] == np.inf:
                break
            
            visited[current] = True
            
            # 获取邻居
            neighbors = tree.query(points[current], k=self.k+1)[1][1:]
            
            for neighbor in neighbors:
                if not visited[neighbor]:
                    dist = np.linalg.norm(points[current] - points[neighbor])
                    if distances[current] + dist < distances[neighbor]:
                        distances[neighbor] = distances[current] + dist
                        parents[neighbor] = current
        
        # 提取骨架点 (简化版本)
        skeleton_indices = self._extract_skeleton_points(parents, root_idx)
        skeleton_points = points[skeleton_indices]
        
        logger.info(f"骨架提取完成，骨架点数: {len(skeleton_points)}")
        return skeleton_points
    
    def _extract_skeleton_points(self, parents: np.ndarray, root_idx: int) -> np.ndarray:
        """从父节点关系提取骨架点"""
        # 简化: 选择关键节点作为骨架点
        # 实际实现应该更复杂，考虑分枝检测
        n = len(parents)
        is_skeleton = np.zeros(n, dtype=bool)
        
        # 标记有多个子节点的点作为骨架点
        children_count = np.zeros(n, dtype=int)
        for i in range(n):
            if parents[i] != -1:
                children_count[parents[i]] += 1
        
        # 根节点和分枝点作为骨架点
        is_skeleton[root_idx] = True
        is_skeleton[children_count > 1] = True
        
        # 采样一些中间点
        step = max(1, n // 100)  # 大约 100 个骨架点
        for i in range(0, n, step):
            if parents[i] != -1:
                is_skeleton[i] = True
        
        return np.where(is_skeleton)[0]


class CylinderFitter:
    """圆柱拟合器"""
    
    @staticmethod
    def fit_cylinder(points: np.ndarray) -> Optional[Cylinder]:
        """
        使用最小二乘拟合圆柱
        
        参数:
            points: Nx3 点云数组
            
        返回:
            Cylinder 对象或 None
        """
        if len(points) < 6:
            return None
        
        try:
            # 1. PCA 找到主轴方向
            centroid = np.mean(points, axis=0)
            centered = points - centroid
            
            # 协方差矩阵
            cov = np.cov(centered.T)
            eigenvalues, eigenvectors = np.linalg.eigh(cov)
            
            # 主轴是最大特征值对应的特征向量
            direction = eigenvectors[:, -1]
            
            # 2. 投影到垂直于主轴的平面
            # 构建正交基
            if abs(direction[2]) < 0.9:
                u = np.cross(direction, [0, 0, 1])
            else:
                u = np.cross(direction, [0, 1, 0])
            u = u / np.linalg.norm(u)
            v = np.cross(direction, u)
            
            # 投影坐标
            proj_u = centered @ u
            proj_v = centered @ v
            
            # 3. 圆拟合 (最小二乘)
            # 圆方程: (u - uc)^2 + (v - vc)^2 = r^2
            A = np.column_stack([2 * proj_u, 2 * proj_v, np.ones(len(proj_u))])
            b = proj_u**2 + proj_v**2
            
            x, residuals, _, _ = np.linalg.lstsq(A, b, rcond=None)
            
            uc, vc, _ = x
            radius = np.sqrt(x[2] + uc**2 + vc**2)
            
            # 4. 计算圆柱起点和终点
            proj_t = centered @ direction
            t_min, t_max = np.min(proj_t), np.max(proj_t)
            
            start = centroid + uc * u + vc * v + t_min * direction
            end = centroid + uc * u + vc * v + t_max * direction
            length = t_max - t_min
            
            return Cylinder(
                start=start,
                end=end,
                radius=radius,
                length=length,
                direction=direction,
                branch_order=0  # 稍后设置
            )
        
        except Exception as e:
            logger.warning(f"圆柱拟合失败: {e}")
            return None
    
    @staticmethod
    def fit_cylinders_along_skeleton(pcd: o3d.geometry.PointCloud,
                                      skeleton: np.ndarray,
                                      patch_size: float = 0.1) -> List[Cylinder]:
        """
        沿骨架分段拟合圆柱
        
        这是 TreeQSM 的核心算法简化版
        """
        points = np.asarray(pcd.points)
        tree = KDTree(points)
        cylinders = []
        
        logger.info(f"开始圆柱拟合，骨架点数: {len(skeleton)}")
        
        for i in range(len(skeleton) - 1):
            # 获取当前段的中点
            segment_center = (skeleton[i] + skeleton[i+1]) / 2
            
            # 找到附近的点
            indices = tree.query_ball_point(segment_center, r=patch_size)
            
            if len(indices) >= 6:
                segment_points = points[indices]
                cylinder = CylinderFitter.fit_cylinder(segment_points)
                
                if cylinder:
                    cylinder.start = skeleton[i]
                    cylinder.end = skeleton[i+1]
                    cylinders.append(cylinder)
        
        logger.info(f"圆柱拟合完成，拟合圆柱数: {len(cylinders)}")
        return cylinders


class QSMReconstructor:
    """QSM 重建器 - 主类"""
    
    def __init__(self, 
                 voxel_size: float = 0.02,
                 skeleton_k: int = 10,
                 patch_size: float = 0.1):
        self.voxel_size = voxel_size
        self.skeleton_k = skeleton_k
        self.patch_size = patch_size
        self.preprocessor = PointCloudPreprocessor()
        self.skeleton_extractor = SkeletonExtractor(k_neighbors=skeleton_k)
        self.cylinder_fitter = CylinderFitter()
    
    def reconstruct(self, pcd: o3d.geometry.PointCloud, tree_id: str = "tree_001") -> QSM:
        """
        从点云重建 QSM
        
        完整流程:
        1. 预处理 (下采样、去噪)
        2. 地面分割与高度归一化
        3. 骨架提取
        4. 圆柱拟合
        5. 拓扑构建
        6. 优化
        """
        logger.info(f"开始 QSM 重建: {tree_id}")
        
        # 1. 预处理
        logger.info("步骤 1: 预处理...")
        pcd_down = self.preprocessor.downsample_voxel(pcd, self.voxel_size)
        pcd_clean = self.preprocessor.remove_outliers_statistical(pcd_down)
        
        # 2. 地面分割
        logger.info("步骤 2: 地面分割...")
        ground, vegetation = self.preprocessor.segment_ground_ransac(pcd_clean)
        pcd_normalized = self.preprocessor.normalize_height(vegetation, ground)
        
        # 3. 骨架提取
        logger.info("步骤 3: 骨架提取...")
        skeleton = self.skeleton_extractor.extract(pcd_normalized)
        
        # 4. 圆柱拟合
        logger.info("步骤 4: 圆柱拟合...")
        cylinders = self.cylinder_fitter.fit_cylinders_along_skeleton(
            pcd_normalized, skeleton, self.patch_size
        )
        
        # 5. 构建 QSM
        qsm = QSM(cylinders=cylinders, tree_id=tree_id)
        
        logger.info(f"QSM 重建完成!")
        logger.info(f"  - 圆柱数量: {len(cylinders)}")
        logger.info(f"  - 总体积: {qsm.total_volume():.3f} m³")
        logger.info(f"  - 树高: {qsm.tree_height():.2f} m")
        logger.info(f"  - DBH: {qsm.dbh():.3f} m")
        
        return qsm


def load_point_cloud(file_path: str) -> o3d.geometry.PointCloud:
    """加载点云文件"""
    logger.info(f"加载点云: {file_path}")
    pcd = o3d.io.read_point_cloud(file_path)
    logger.info(f"点数: {len(pcd.points)}")
    return pcd


def visualize_qsm(qsm: QSM, original_pcd: Optional[o3d.geometry.PointCloud] = None):
    """可视化 QSM"""
    geometries = []
    
    # 添加原始点云
    if original_pcd:
        pcd_vis = o3d.geometry.PointCloud(original_pcd)
        pcd_vis.paint_uniform_color([0.7, 0.7, 0.7])  # 灰色
        geometries.append(pcd_vis)
    
    # 添加圆柱
    for i, cyl in enumerate(qsm.cylinders):
        # 创建圆柱网格
        mesh = o3d.geometry.TriangleMesh.create_cylinder(
            radius=cyl.radius,
            height=cyl.length
        )
        
        # 变换到正确位置和方向
        mesh.translate((0, 0, cyl.length / 2))
        
        # 旋转到正确方向
        z_axis = np.array([0, 0, 1])
        target_dir = cyl.direction / np.linalg.norm(cyl.direction)
        
        if not np.allclose(z_axis, target_dir):
            rotation_axis = np.cross(z_axis, target_dir)
            rotation_axis = rotation_axis / np.linalg.norm(rotation_axis)
            angle = np.arccos(np.dot(z_axis, target_dir))
            R = mesh.get_rotation_matrix_from_axis_angle(rotation_axis * angle)
            mesh.rotate(R, center=(0, 0, 0))
        
        # 平移到起点
        center = (cyl.start + cyl.end) / 2
        mesh.translate(center)
        
        # 根据分枝阶数着色
        colors = [
            [0.8, 0.4, 0.2],  # 0阶 - 棕色 (树干)
            [0.2, 0.6, 0.2],  # 1阶 - 绿色
            [0.2, 0.4, 0.8],  # 2阶 - 蓝色
            [0.8, 0.2, 0.6],  # 3阶+ - 紫色
        ]
        color = colors[min(cyl.branch_order, 3)]
        mesh.paint_uniform_color(color)
        
        geometries.append(mesh)
    
    o3d.visualization.draw_geometries(geometries, window_name="QSM Visualization")


# 示例使用
if __name__ == "__main__":
    # 创建测试数据 (模拟一棵树)
    logger.info("创建测试点云...")
    
    # 生成圆柱形点云 (树干)
    n_points = 5000
    theta = np.random.uniform(0, 2*np.pi, n_points)
    r = 0.15 + np.random.normal(0, 0.01, n_points)  # 半径 15cm
    z = np.random.uniform(0, 5, n_points)  # 高度 5m
    
    x = r * np.cos(theta)
    y = r * np.sin(theta)
    
    # 添加一些分枝
    for branch_z in [2, 3, 4]:
        n_branch = 500
        branch_theta = np.random.uniform(0, 2*np.pi, n_branch)
        branch_r = 0.05 + np.random.normal(0, 0.005, n_branch)
        branch_len = np.random.uniform(0, 1.5, n_branch)
        
        branch_x = 0.15 * np.cos(branch_theta) + branch_len * np.cos(branch_theta)
        branch_y = 0.15 * np.sin(branch_theta) + branch_len * np.sin(branch_theta)
        branch_z_coords = np.full(n_branch, branch_z) + np.random.normal(0, 0.1, n_branch)
        
        x = np.concatenate([x, branch_x])
        y = np.concatenate([y, branch_y])
        z = np.concatenate([z, branch_z_coords])
    
    points = np.column_stack([x, y, z])
    
    # 创建点云对象
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points)
    pcd.paint_uniform_color([0.2, 0.6, 0.2])
    
    logger.info(f"测试点云创建完成，点数: {len(pcd.points)}")
    
    # 重建 QSM
    reconstructor = QSMReconstructor(
        voxel_size=0.05,
        skeleton_k=10,
        patch_size=0.2
    )
    
    qsm = reconstructor.reconstruct(pcd, tree_id="test_tree")
    
    # 可视化
    logger.info("启动可视化...")
    visualize_qsm(qsm, pcd)
