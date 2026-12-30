#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
抓取位姿规划模块
计算机械臂抓取物体的最佳位姿
"""

import numpy as np
from typing import Dict, Any, Optional, Tuple, List
import math
from datetime import datetime


def _log(msg: str):
    """模块级日志：自动添加 YYYY/MM/DD HH:mm:ss 时间戳。"""
    ts = datetime.now().strftime('%Y/%m/%d %H:%M:%S')
    print(f'[{ts}] {msg}', flush=True)


class GraspPlanner:
    """抓取位姿规划器"""
    
    def __init__(self, 
                 gripper_width: float = 0.08,
                 gripper_depth: float = 0.15,
                 approach_distance: float = 0.1,
                 grasp_margin: float = 0.02,
                 approach_angle_deg: float = 75.0,
                 table_height_robot: float = 0.0):
        """
        初始化抓取规划器
        
        Args:
            gripper_width: 夹爪宽度 (m)
            gripper_depth: 夹爪深度 (m)
            approach_distance: 接近距离 (m)
            grasp_margin: 预抓取额外安全间隙 (m)
            approach_angle_deg: 俯抓接近角 (度), 90=垂直向下, 45=斜向
            table_height_robot: base_link 下的标定桌面高度 (m)
        """
        self.gripper_width = gripper_width
        self.gripper_depth = gripper_depth
        self.approach_distance = approach_distance
        self.grasp_margin = grasp_margin
        self.approach_angle_deg = approach_angle_deg
        if not np.isfinite(table_height_robot):
            raise ValueError("未加载有效 active.yaml：缺少标定桌面高度")
        self.table_height_robot = table_height_robot
        
    def plan_grasp_pose(self, 
                       object_pointcloud: np.ndarray,
                       object_mask: np.ndarray,
                       camera_pose: np.ndarray,
                       approach_direction: str = "top") -> Dict[str, Any]:
        """
        规划抓取位姿
        
        Args:
            object_pointcloud: 物体点云 (N, 3)
            object_mask: 物体掩码
            camera_pose: 相机位姿 (4x4)
            approach_direction: 接近方向 ("top", "side")
            
        Returns:
            dict: 包含抓取位姿、预抓取位姿等信息
        """
        if len(object_pointcloud) == 0:
            return {"error": "物体点云为空"}
        
        # 先将点云变换到机器人基座坐标系，确保方向规划在世界坐标系中进行
        # approach_direction="top" → approach=[0,0,-1] 表示世界坐标系里向下，即正确的俯抓方向
        if not np.allclose(camera_pose, np.eye(4)):
            ones = np.ones((len(object_pointcloud), 1))
            pts_h = np.hstack([object_pointcloud, ones])
            object_pointcloud = (camera_pose @ pts_h.T).T[:, :3]

        top_grasp = approach_direction == "top"
        if top_grasp:
            above_table = (np.isfinite(object_pointcloud).all(axis=1)
                           & (object_pointcloud[:, 2] > self.table_height_robot))
            object_pointcloud = object_pointcloud[above_table]
            if not len(object_pointcloud):
                return {"error": "未检测到标定桌面上方的物体点云"}
        
        # 1. 计算物体中心（已在机器人基座坐标系）
        centroid = np.mean(object_pointcloud, axis=0)
        
        # 2. 计算物体主方向 (PCA)
        if len(object_pointcloud) >= 3:
            cov_matrix = np.cov(object_pointcloud.T)
            eigenvalues, eigenvectors = np.linalg.eigh(cov_matrix)
            principal_axis = eigenvectors[:, np.argmax(eigenvalues)]
        else:
            principal_axis = np.array([1, 0, 0])
        
        # 3. 确定抓取方向（均在机器人基座/世界坐标系中）
        grasp_center = centroid.copy()
        if top_grasp:
            approach_vector = np.array([0, 0, -1])  # 世界坐标系向下，俯抓
            # 夹爪沿基座 Y 轴闭合，选择物体中间横截面有点云支撑的上部表面。
            # 上四分位数可避免单个深度尖点决定闭爪高度。
            grasp_center[:2] = np.median(object_pointcloud[:, :2], axis=0)
            x = object_pointcloud[:, 0]
            low, high = np.percentile(x, [25, 75])
            section = object_pointcloud[(x >= low) & (x <= high)]
            if len(section) < 20:
                return {"error": "物体中部有效深度点不足，无法确定俯抓接触点"}
            grasp_z = float(np.percentile(section[:, 2], 75))
        else:
            # 侧面抓取
            approach_vector = -principal_axis
            grasp_z = centroid[2]
        
        # 4. 计算抓取位姿（世界坐标系）
        grasp_pose = self._compute_grasp_pose(
            grasp_center, approach_vector, grasp_z
        )
        
        # 5. 预抓取位姿：沿接近方向反向偏移（即在目标正上方）
        pre_grasp_pose = grasp_pose.copy()
        pre_grasp_pose[:3, 3] -= approach_vector * self.approach_distance  # -approach = 往上
        
        # 6. 后撤位姿
        retreat_pose = grasp_pose.copy()
        retreat_pose[:3, 3] -= approach_vector * self.approach_distance * 2

        if top_grasp:
            # 预抓取和后撤继续按原来的最高点及间隙计算。
            pre_grasp_pose[2, 3] = np.max(object_pointcloud[:, 2]) + self.grasp_margin + self.approach_distance
            retreat_pose[2, 3] = pre_grasp_pose[2, 3] + self.approach_distance
        
        # 7. 检查碰撞 (简化版本)
        collision_free = self._check_collision_free(grasp_pose, object_pointcloud)
        
        # 8. 估计物体宽度（俯抓时夹爪沿世界Y轴开合，取Y方向5~95百分位跨度，过滤点云噪点）
        pts_y = object_pointcloud[:, 1]
        object_width = float(np.clip(
            np.percentile(pts_y, 95) - np.percentile(pts_y, 5),
            0.02, 0.09))  # 限制在 2~9 cm
        _log(f"[DEBUG] 估计物体宽度: {object_width*1000:.0f} mm")

        return {
            "grasp_pose": grasp_pose,
            "pre_grasp_pose": pre_grasp_pose,
            "retreat_pose": retreat_pose,
            "centroid": centroid,
            "approach_vector": approach_vector,
            "principal_axis": principal_axis,
            "collision_free": collision_free,
            "approach_direction": approach_direction,
            "object_width": object_width
        }
    
    def _compute_grasp_pose(self, 
                           position: np.ndarray,
                           approach_vector: np.ndarray,
                           z_height: float) -> np.ndarray:
        """
        计算抓取位姿矩阵
        
        Args:
            position: 基础位置
            approach_vector: 接近方向
            z_height: Z 轴高度
            
        Returns:
            4x4 齐次变换矩阵
        """
        # Panthera 机器人末端执行器约定：
        #   EEF x 轴 = 夹爪接近方向（second_matrix 沿 x-轴偏移 0.13m）
        #   last_matrix 旋转 = 单位阵，故 target 矩阵旋转直接作用于 EEF x
        #
        # 俯抓（top-down）目标：EEF x 轴指向世界 -z（正下方）
        #   pitch = +π/2  →  R = [[0,0,1],[0,1,0],[-1,0,0]]
        #   列 0 (EEF x in world) = [0, 0, -1]  ← 正下方 ✓
        #   列 1 (EEF y in world) = [0, 1,  0]  ← 世界 y（左方）
        #   列 2 (EEF z in world) = [1, 0,  0]  ← 世界 x（前方）
        approach = approach_vector / (np.linalg.norm(approach_vector) + 1e-8)

        if np.allclose(approach, [0, 0, -1]):
            # 俯抓：绕 Y 轴旋转，角度从水平面起算
            # 90° → EEF x = [0,0,-1] 垂直下抓
            # 30° → EEF x ≈ [0.87,0,-0.5] 斜向前下方（≈旧版60°）
            ang = np.radians(self.approach_angle_deg)
            c, s = np.cos(ang), np.sin(ang)
            rotation = np.array([
                [ c,  0.,  s],
                [ 0., 1.,  0.],
                [-s,  0.,  c]
            ])
        else:
            # 侧抓等其他方向：原始从接近向量计算
            up_world = np.array([0, 0, 1])
            right = np.cross(approach, up_world)
            right_norm = np.linalg.norm(right)
            if right_norm < 1e-6:
                up_world = np.array([0, 1, 0])
                right = np.cross(approach, up_world)
                right = right / (np.linalg.norm(right) + 1e-8)
            else:
                right = right / right_norm
            up = np.cross(right, approach)
            rotation = np.eye(3)
            rotation[:, 0] = right
            rotation[:, 1] = up
            rotation[:, 2] = -approach
        
        # 构建齐次变换矩阵
        pose = np.eye(4)
        pose[:3, :3] = rotation
        pose[:3, 3] = position.copy()
        pose[2, 3] = z_height  # 设置 Z 高度
        
        return pose
    
    def _check_collision_free(self, 
                             grasp_pose: np.ndarray,
                             object_pointcloud: np.ndarray,
                             tolerance: float = 0.01) -> bool:
        """
        检查抓取位姿是否无碰撞（简化版本）
        
        Args:
            grasp_pose: 抓取位姿
            object_pointcloud: 物体点云
            tolerance: 碰撞检测容差
            
        Returns:
            bool: 是否无碰撞
        """
        # 简化检查：确保抓取点在物体上方
        grasp_position = grasp_pose[:3, 3]
        
        # 检查是否有足够的空间
        object_max_z = np.max(object_pointcloud[:, 2]) if len(object_pointcloud) > 0 else 0
        
        if grasp_position[2] < object_max_z - tolerance:
            return False
        
        return True
    
    def generate_grasp_candidates(self,
                                  object_pointcloud: np.ndarray,
                                  num_candidates: int = 5) -> List[Dict[str, Any]]:
        """
        生成多个候选抓取位姿
        
        Args:
            object_pointcloud: 物体点云
            num_candidates: 候选数量
            
        Returns:
            list: 候选抓取位姿列表
        """
        candidates = []
        
        # 尝试不同的接近方向
        directions = ["top", "side"]
        
        for direction in directions:
            result = self.plan_grasp_pose(
                object_pointcloud,
                np.array([]),  # mask 不需要
                np.eye(4),
                approach_direction=direction
            )
            
            if "error" not in result:
                # 计算抓取质量评分
                score = self._evaluate_grasp_quality(result, object_pointcloud)
                result["score"] = score
                candidates.append(result)
        
        # 按评分排序
        candidates.sort(key=lambda x: x.get("score", 0), reverse=True)
        
        return candidates[:num_candidates]
    
    def _evaluate_grasp_quality(self, 
                               grasp_result: Dict[str, Any],
                               object_pointcloud: np.ndarray) -> float:
        """
        评估抓取质量
        
        Args:
            grasp_result: 抓取结果
            object_pointcloud: 物体点云
            
        Returns:
            float: 质量评分 (0-1)
        """
        score = 0.5  # 基础分
        
        # 1. 碰撞检查
        if grasp_result.get("collision_free", False):
            score += 0.3
        
        # 2. 接近方向偏好（从上往下更稳定）
        if grasp_result.get("approach_direction") == "top":
            score += 0.2
        
        # 3. 抓取点高度（越高越好，避免碰撞）
        grasp_z = grasp_result["grasp_pose"][2, 3]
        if grasp_z > 0.1:
            score += 0.1
        
        return min(score, 1.0)


class DoubleArmGraspPlanner(GraspPlanner):
    """双机械臂抓取规划器"""
    
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.arm_offset = 0.3  # 双臂间距
        
    def plan_bimanual_grasp(self,
                           object_pointcloud: np.ndarray,
                           object_size: np.ndarray) -> Dict[str, Any]:
        """
        规划双臂协同抓取
        
        Args:
            object_pointcloud: 物体点云
            object_size: 物体尺寸 [length, width, height]
            
        Returns:
            dict: 左右臂抓取位姿
        """
        # 计算物体中心
        centroid = np.mean(object_pointcloud, axis=0)
        
        # 根据物体大小决定抓取策略
        object_length = np.max(object_size)
        
        if object_length > 0.15:
            # 大物体：双臂协同
            left_offset = np.array([-self.arm_offset/2, 0, 0])
            right_offset = np.array([self.arm_offset/2, 0, 0])
            
            left_pose = self._compute_grasp_pose(
                centroid + left_offset,
                np.array([0, 0, -1]),
                centroid[2] + 0.05
            )
            
            right_pose = self._compute_grasp_pose(
                centroid + right_offset,
                np.array([0, 0, -1]),
                centroid[2] + 0.05
            )
            
            return {
                "left_pose": left_pose,
                "right_pose": right_pose,
                "strategy": "bimanual"
            }
        else:
            # 小物体：单臂抓取
            grasp_result = self.plan_grasp_pose(
                object_pointcloud,
                np.array([]),
                np.eye(4),
                approach_direction="top"
            )
            
            return {
                "grasp_pose": grasp_result.get("grasp_pose"),
                "strategy": "single_arm"
            }


if __name__ == "__main__":
    print("Grasp Planner Module")
    # 测试代码
    # planner = GraspPlanner()
    # pointcloud = np.random.rand(100, 3) * 0.1
    # result = planner.plan_grasp_pose(pointcloud, np.array([]), np.eye(4))
    # print(result)
