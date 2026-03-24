"""
处理真实激光雷达数据 - DJI Zenmuse L1
文件: DJI_202309021106_026_Zenmuse-L1-mission.las
"""

import numpy as np
import open3d as o3d
import laspy
import logging
from pathlib import Path
import sys

# 添加核心模块路径
sys.path.insert(0, str(Path(__file__).parent / "core"))
from qsm_reconstructor import (
    QSMReconstructor, 
    PointCloudPreprocessor,
    visualize_qsm
)

logging.basicConfig(
    level=logging.INFO,
    format='%(asctime)s - %(levelname)s - %(message)s'
)
logger = logging.getLogger(__name__)


def read_las_file(file_path: str) -> o3d.geometry.PointCloud:
    """
    读取 LAS/LAZ 文件并转换为 Open3D 点云
    
    支持的信息:
    - XYZ 坐标
    - 强度 (intensity)
    - 分类 (classification)
    - 回波信息
    """
    logger.info(f"读取 LAS 文件: {file_path}")
    
    try:
        # 使用 laspy 读取 LAS 文件
        las = laspy.read(file_path)
        
        logger.info(f"LAS 文件信息:")
        logger.info(f"  - 点数: {len(las.points)}")
        logger.info(f"  - 文件版本: {las.header.version}")
        logger.info(f"  - 点格式: {las.header.point_format.id}")
        
        # 提取坐标
        x = np.array(las.x)
        y = np.array(las.y)
        z = np.array(las.z)
        points = np.column_stack([x, y, z])
        
        # 创建 Open3D 点云
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(points)
        
        # 提取强度信息（如果有）
        if hasattr(las, 'intensity'):
            intensity = np.array(las.intensity)
            # 归一化到 0-1
            intensity_norm = (intensity - intensity.min()) / (intensity.max() - intensity.min() + 1e-10)
            # 转换为灰度颜色
            colors = np.column_stack([intensity_norm] * 3)
            pcd.colors = o3d.utility.Vector3dVector(colors)
            logger.info(f"  - 强度范围: [{intensity.min():.2f}, {intensity.max():.2f}]")
        
        # 提取分类信息（如果有）
        if hasattr(las, 'classification'):
            classification = np.array(las.classification)
            unique_classes = np.unique(classification)
            logger.info(f"  - 分类类别: {unique_classes}")
            
            # LAS 标准分类
            class_names = {
                0: '未分类',
                1: '未分配',
                2: '地面',
                3: '低植被',
                4: '中植被',
                5: '高植被',
                6: '建筑',
                7: '噪声',
                8: '模型关键',
                9: '水',
                10: '铁路',
                11: '道路',
                12: '重叠',
                13: '电力线',
                14: '塔',
                15: '桥',
                16: '高噪音'
            }
            
            for cls in unique_classes:
                count = np.sum(classification == cls)
                name = class_names.get(cls, f'类别_{cls}')
                logger.info(f"    - {name}: {count} 点 ({count/len(classification)*100:.1f}%)")
        
        # 提取回波信息（如果有）
        if hasattr(las, 'number_of_returns') and hasattr(las, 'return_number'):
            num_returns = np.array(las.number_of_returns)
            return_num = np.array(las.return_number)
            logger.info(f"  - 回波次数范围: [{num_returns.min()}, {num_returns.max()}]")
        
        logger.info(f"点云加载完成，总点数: {len(pcd.points)}")
        
        # 计算边界框
        bbox = pcd.get_axis_aligned_bounding_box()
        extent = bbox.get_extent()
        logger.info(f"点云范围:")
        logger.info(f"  - X: {extent[0]:.2f} m")
        logger.info(f"  - Y: {extent[1]:.2f} m")
        logger.info(f"  - Z: {extent[2]:.2f} m")
        logger.info(f"  - 体积: {extent[0]*extent[1]*extent[2]:.2f} m³")
        
        return pcd
        
    except Exception as e:
        logger.error(f"读取 LAS 文件失败: {e}")
        raise


def preprocess_large_point_cloud(pcd: o3d.geometry.PointCloud, 
                                  target_points: int = 100000) -> o3d.geometry.PointCloud:
    """
    预处理大点云数据
    
    对于 360MB 的数据，我们需要:
    1. 下采样到可处理的大小
    2. 去噪
    3. 地面分割
    """
    logger.info("开始预处理大点云...")
    
    original_points = len(pcd.points)
    logger.info(f"原始点数: {original_points}")
    
    # 如果点太多，先进行大幅度下采样
    if original_points > target_points * 10:
        # 计算需要的体素大小
        bbox = pcd.get_axis_aligned_bounding_box()
        extent = bbox.get_extent()
        volume = extent[0] * extent[1] * extent[2]
        
        # 估算体素大小
        voxel_size = (volume / target_points) ** (1/3)
        logger.info(f"大点云 detected，使用体素大小: {voxel_size:.3f}m")
        
        pcd = pcd.voxel_down_sample(voxel_size=voxel_size)
        logger.info(f"初步下采样后点数: {len(pcd.points)}")
    
    # 统计滤波去噪
    if len(pcd.points) > 1000:
        pcd, _ = pcd.remove_statistical_outlier(
            nb_neighbors=50,
            std_ratio=2.0
        )
        logger.info(f"去噪后点数: {len(pcd.points)}")
    
    return pcd


def segment_trees(pcd: o3d.geometry.PointCloud, 
                  min_tree_height: float = 2.0,
                  cluster_distance: float = 0.5) -> list:
    """
    从林分点云中分割单株树木
    
    算法:
    1. 地面分割
    2. 高度过滤 (去除低矮植被)
    3. 聚类分割单木
    """
    logger.info("开始单木分割...")
    
    # 1. 地面分割
    logger.info("地面分割...")
    plane_model, inliers = pcd.segment_plane(
        distance_threshold=0.2,
        ransac_n=3,
        num_iterations=1000
    )
    
    ground = pcd.select_by_index(inliers)
    vegetation = pcd.select_by_index(inliers, invert=True)
    
    logger.info(f"地面点数: {len(ground.points)}")
    logger.info(f"植被点数: {len(vegetation.points)}")
    
    # 2. 高度归一化
    ground_points = np.asarray(ground.points)
    ground_z = np.min(ground_points[:, 2])
    
    veg_points = np.asarray(vegetation.points)
    veg_colors = np.asarray(vegetation.colors) if vegetation.has_colors() else None
    
    # 归一化高度
    heights = veg_points[:, 2] - ground_z
    
    # 3. 过滤低矮植被
    tall_vegetation_mask = heights > min_tree_height
    tall_points = veg_points[tall_vegetation_mask]
    
    if len(tall_points) == 0:
        logger.warning("没有找到足够高的树木")
        return []
    
    logger.info(f"高于 {min_tree_height}m 的点数: {len(tall_points)}")
    
    # 4. 聚类分割单木
    logger.info("聚类分割单木...")
    tall_pcd = o3d.geometry.PointCloud()
    tall_pcd.points = o3d.utility.Vector3dVector(tall_points)
    if veg_colors is not None:
        tall_pcd.colors = o3d.utility.Vector3dVector(veg_colors[tall_vegetation_mask])
    
    # 使用 DBSCAN 聚类
    with o3d.utility.VerbosityContextManager(o3d.utility.VerbosityLevel.Debug) as cm:
        labels = np.array(tall_pcd.cluster_dbscan(
            eps=cluster_distance,
            min_points=100,
            print_progress=True
        ))
    
    # 获取聚类数量
    max_label = labels.max()
    logger.info(f"发现 {max_label + 1} 个聚类（单木候选）")
    
    # 提取每棵树的点云
    trees = []
    for i in range(max_label + 1):
        tree_mask = labels == i
        tree_points = tall_points[tree_mask]
        
        # 过滤太小的聚类
        if len(tree_points) < 500:
            continue
        
        tree_pcd = o3d.geometry.PointCloud()
        tree_pcd.points = o3d.utility.Vector3dVector(tree_points)
        
        if veg_colors is not None:
            tree_pcd.colors = o3d.utility.Vector3dVector(veg_colors[tall_vegetation_mask][tree_mask])
        
        # 计算树的基本信息
        heights_tree = tree_points[:, 2] - ground_z
        tree_height = heights_tree.max() - heights_tree.min()
        
        logger.info(f"  树 {i+1}: {len(tree_points)} 点, 高度: {tree_height:.2f}m")
        
        trees.append({
            'id': f'tree_{i+1:03d}',
            'pcd': tree_pcd,
            'height': tree_height,
            'n_points': len(tree_points)
        })
    
    logger.info(f"成功分割 {len(trees)} 棵单木")
    return trees


def main():
    """主程序"""
    # 文件路径
    las_file = r"C:\Users\cjy\Documents\WeChat Files\huangqqchenjy\FileStorage\File\2023-09\DJI_202309021106_026_Zenmuse-L1-mission.las"
    
    try:
        # 1. 读取 LAS 文件
        pcd = read_las_file(las_file)
        
        # 2. 预处理
        pcd_processed = preprocess_large_point_cloud(pcd, target_points=50000)
        
        # 3. 可视化原始数据
        logger.info("显示原始点云...")
        o3d.visualization.draw_geometries(
            [pcd_processed],
            window_name="原始点云数据 (DJI Zenmuse L1)"
        )
        
        # 4. 单木分割
        trees = segment_trees(pcd_processed, min_tree_height=3.0)
        
        if not trees:
            logger.warning("没有分割到单木，尝试直接处理整个点云...")
            trees = [{
                'id': 'forest_plot',
                'pcd': pcd_processed,
                'height': 10.0,
                'n_points': len(pcd_processed.points)
            }]
        
        # 5. 对每棵树进行 QSM 重建
        qsms = []
        for tree_info in trees[:3]:  # 只处理前3棵树作为示例
            logger.info(f"\n处理 {tree_info['id']}...")
            
            # 创建重建器
            reconstructor = QSMReconstructor(
                voxel_size=0.1,  # 较大的体素，因为数据量大
                skeleton_k=15,
                patch_size=0.3
            )
            
            try:
                # 重建 QSM
                qsm = reconstructor.reconstruct(
                    tree_info['pcd'],
                    tree_id=tree_info['id']
                )
                qsms.append(qsm)
                
                # 保存结果
                logger.info(f"{tree_info['id']} 重建完成:")
                logger.info(f"  - 圆柱数量: {len(qsm.cylinders)}")
                logger.info(f"  - 总体积: {qsm.total_volume():.3f} m³")
                logger.info(f"  - 树高: {qsm.tree_height():.2f} m")
                logger.info(f"  - DBH: {qsm.dbh():.3f} m")
                
            except Exception as e:
                logger.error(f"{tree_info['id']} 重建失败: {e}")
                continue
        
        # 6. 可视化结果
        if qsms:
            logger.info("\n显示 QSM 结果...")
            for qsm in qsms:
                visualize_qsm(qsm, None)
        
        logger.info("\n处理完成!")
        
    except Exception as e:
        logger.error(f"程序执行失败: {e}", exc_info=True)


if __name__ == "__main__":
    main()
