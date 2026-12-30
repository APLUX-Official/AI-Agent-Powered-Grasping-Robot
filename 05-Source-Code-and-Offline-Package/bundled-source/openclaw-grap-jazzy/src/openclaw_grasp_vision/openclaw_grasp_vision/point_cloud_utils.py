#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
点云处理工具模块
处理 Orbbec 相机获取的深度图和点云数据
"""

import numpy as np
import cv2
from typing import Tuple, Optional, Dict, Any, List
import open3d as o3d


class PointCloudUtils:
    """点云处理工具类"""
    
    @staticmethod
    def depth_to_pointcloud(depth_image: np.ndarray, 
                           intrinsics: np.ndarray,
                           rgb_image: Optional[np.ndarray] = None) -> Tuple[np.ndarray, np.ndarray]:
        """
        将深度图转换为点云（适配 Aurora930，深度值单位为毫米）
        
        Args:
            depth_image: 深度图 (H, W), 单位毫米
            intrinsics: 相机内参矩阵 (3, 3)
            rgb_image: 可选的 RGB 图像用于着色
            
        Returns:
            (points, colors, valid_mask): 点云坐标 (N, 3)、颜色 (N, 3) 和有效掩码
        """
        height, width = depth_image.shape
        
        # 创建像素坐标网格
        u, v = np.meshgrid(np.arange(width), np.arange(height))
        
        # 相机内参
        fx, fy = intrinsics[0, 0], intrinsics[1, 1]
        cx, cy = intrinsics[0, 2], intrinsics[1, 2]
        
        # 转换为相机坐标系（Aurora930 深度为毫米，除以 1000 转为米）
        z = depth_image.astype(np.float32) / 1000.0
        x = (u - cx) * z / fx
        y = (v - cy) * z / fy
        
        # 堆叠为点云
        points = np.stack([x, y, z], axis=-1).reshape(-1, 3)
        
        # 过滤无效点
        valid_mask = z.flatten() > 0
        points = points[valid_mask]
        
        # 处理颜色
        if rgb_image is not None:
            colors = rgb_image.reshape(-1, 3)[valid_mask] / 255.0
        else:
            colors = np.ones((points.shape[0], 3))
        
        return points, colors, valid_mask
    
    @staticmethod
    def mask_pointcloud(points: np.ndarray, 
                       colors: np.ndarray,
                       mask: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """
        使用掩码提取物体点云
        
        Args:
            points: 点云坐标 (H*W, 3)
            colors: 点云颜色 (H*W, 3)
            mask: 2D 掩码 (H, W)
            
        Returns:
            (object_points, object_colors): 物体点云
        """
        # mask 可以是全图大小(H*W,)或已经过 valid_mask 过滤的子集，统一处理
        mask_flat = mask.flatten().astype(bool) if mask.ndim > 1 else mask.astype(bool)
        object_points = points[mask_flat]
        object_colors = colors[mask_flat]
        return object_points, object_colors
    
    @staticmethod
    def compute_grasp_point_from_pointcloud(points: np.ndarray,
                                            normals: Optional[np.ndarray] = None,
                                            approach_direction: str = "top") -> Dict[str, Any]:
        """
        从点云计算抓取点
        
        Args:
            points: 物体点云 (N, 3)
            normals: 可选的法向量 (N, 3)
            approach_direction: 接近方向 ("top", "side")
            
        Returns:
            dict: 包含抓取点位置、法向量、方向等
        """
        if len(points) == 0:
            return {"error": "点云为空"}

        if len(points) < 3:
            # 少于 3 个点无法做 PCA，直接用均值作为抓取点
            centroid = np.mean(points, axis=0)
            return {
                "position": centroid + np.array([0, 0, 0.05]),
                "centroid": centroid,
                "approach_vector": np.array([0, 0, -1]),
                "grasp_direction": np.array([1, 0, 0]),
                "principal_axis": np.array([1, 0, 0]),
            }
        
        # 计算点云中心
        centroid = np.mean(points, axis=0)
        
        # 计算主成分分析 (PCA) 获取物体方向
        cov_matrix = np.cov(points.T)
        eigenvalues, eigenvectors = np.linalg.eigh(cov_matrix)
        
        # 最大特征值对应的特征向量是物体的主轴
        principal_axis = eigenvectors[:, np.argmax(eigenvalues)]
        
        # 根据接近方向确定抓取姿态
        if approach_direction == "top":
            # 从上往下抓取
            approach_vector = np.array([0, 0, -1])
            grasp_point = centroid + np.array([0, 0, 0.05])  # 上方 5cm
        else:
            # 从侧面抓取
            approach_vector = -principal_axis
            grasp_point = centroid - principal_axis * 0.05
        
        # 计算抓取方向 (简单的垂直于接近方向)
        up_vector = np.array([0, 1, 0])
        grasp_direction = np.cross(approach_vector, up_vector)
        grasp_direction = grasp_direction / (np.linalg.norm(grasp_direction) + 1e-8)
        
        return {
            "position": grasp_point,
            "centroid": centroid,
            "approach_vector": approach_vector,
            "grasp_direction": grasp_direction,
            "principal_axis": principal_axis,
            "eigenvalues": eigenvalues
        }
    
    @staticmethod
    def compute_normals(points: np.ndarray, radius: float = 0.03) -> np.ndarray:
        """
        计算点云法向量
        
        Args:
            points: 点云 (N, 3)
            radius: 邻域半径
            
        Returns:
            normals: 法向量 (N, 3)
        """
        if len(points) < 3:
            return np.zeros_like(points)
        
        # 使用 Open3D 计算法向量
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(points)
        pcd.estimate_normals(search_param=o3d.geometry.KDTreeSearchParamHybrid(radius=radius, max_nn=30))
        
        return np.asarray(pcd.normals)
    
    @staticmethod
    def filter_outliers(points: np.ndarray, 
                       colors: Optional[np.ndarray] = None,
                       nb_neighbors: int = 20,
                       std_ratio: float = 2.0) -> Tuple[np.ndarray, Optional[np.ndarray]]:
        """
        过滤离群点
        
        Args:
            points: 点云 (N, 3)
            colors: 可选的颜色 (N, 3)
            nb_neighbors: 邻域点数
            std_ratio: 标准差比率
            
        Returns:
            (filtered_points, filtered_colors)
        """
        if len(points) < max(nb_neighbors + 2, 10):
            return points, colors
        
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(points)
        
        cl, ind = pcd.remove_statistical_outlier(nb_neighbors=nb_neighbors, std_ratio=std_ratio)
        
        filtered_points = points[ind]
        filtered_colors = colors[ind] if colors is not None else None
        
        return filtered_points, filtered_colors
    
    @staticmethod
    def points_to_pose(position: np.ndarray, 
                      approach_vector: np.ndarray,
                      up_vector: Optional[np.ndarray] = None) -> np.ndarray:
        """
        从点和方向向量计算 4x4 位姿矩阵
        
        Args:
            position: 位置 (3,)
            approach_vector: 接近方向 (3,)
            up_vector: 可选的向上方向 (3,), 默认 [0, 1, 0]
            
        Returns:
            pose: 4x4 齐次变换矩阵
        """
        if up_vector is None:
            up_vector = np.array([0, 1, 0])
        
        # 归一化
        approach = approach_vector / (np.linalg.norm(approach_vector) + 1e-8)
        
        # 计算右向量
        right = np.cross(approach, up_vector)
        right = right / (np.linalg.norm(right) + 1e-8)
        
        # 重新计算上向量（确保正交）
        up = np.cross(right, approach)
        
        # 构建旋转矩阵
        rotation = np.eye(3)
        rotation[:, 0] = right
        rotation[:, 1] = up
        rotation[:, 2] = -approach  # Z 轴指向接近方向
        
        # 构建齐次变换矩阵
        pose = np.eye(4)
        pose[:3, :3] = rotation
        pose[:3, 3] = position
        
        return pose


class OrbbecPointCloud:
    """Orbbec 相机点云处理器"""
    
    def __init__(self, width: int = 640, height: int = 480):
        """
        初始化
        
        Args:
            width: 图像宽度
            height: 图像高度
        """
        self.width = width
        self.height = height
        self.intrinsics = None
        
    def set_intrinsics(self, fx: float, fy: float, cx: float, cy: float):
        """
        设置相机内参
        
        Args:
            fx, fy: 焦距
            cx, cy: 主点
        """
        self.intrinsics = np.array([
            [fx, 0, cx],
            [0, fy, cy],
            [0, 0, 1]
        ])
    
    def process_frame(self, rgb_image: np.ndarray, 
                     depth_image: np.ndarray,
                     mask: np.ndarray) -> Dict[str, Any]:
        """
        处理一帧 RGB-D 数据
        
        Args:
            rgb_image: RGB 图像 (H, W, 3)
            depth_image: 深度图 (H, W)
            mask: 物体掩码 (H, W)
            
        Returns:
            dict: 包含点云、抓取点等信息
        """
        if self.intrinsics is None:
            return {"error": "相机内参未设置"}
        
        # 1. 深度图转点云（valid_mask 标记哪些像素有有效深度）
        points, colors, valid_mask = PointCloudUtils.depth_to_pointcloud(
            depth_image, self.intrinsics, rgb_image
        )
        
        # 2. 用 valid_mask 把全图 mask 压缩到与点云等长，再提取物体点云
        mask_flat = mask.flatten().astype(bool)
        mask_valid = mask_flat[valid_mask]   # 只保留有有效深度的像素对应的 mask 值
        object_points, object_colors = PointCloudUtils.mask_pointcloud(
            points, colors, mask_valid
        )
        
        # 3. 过滤离群点
        if len(object_points) > 0:
            object_points, object_colors = PointCloudUtils.filter_outliers(
                object_points, object_colors
            )
        
        # 4. 计算抓取点
        grasp_info = PointCloudUtils.compute_grasp_point_from_pointcloud(
            object_points, approach_direction="top"
        )
        
        # 5. 计算抓取位姿
        if "position" in grasp_info:
            grasp_pose = PointCloudUtils.points_to_pose(
                grasp_info["position"],
                grasp_info["approach_vector"]
            )
            grasp_info["grasp_pose"] = grasp_pose
        
        return {
            "object_points": object_points,
            "object_colors": object_colors,
            "mask": mask,
            **grasp_info
        }


if __name__ == "__main__":
    print("Point Cloud Utils Module")
    # 测试代码
    # utils = OrbbecPointCloud(width=640, height=480)
    # utils.set_intrinsics(fx=530, fy=530, cx=320, cy=240)
