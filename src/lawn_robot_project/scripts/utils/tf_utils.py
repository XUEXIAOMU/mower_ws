"""
坐标变换工具模块
功能：提供四元数转欧拉角、角度归一化、距离计算等基础工具函数

节点状态：非ROS节点，纯工具类模块
启动方式：由其他模块导入使用，不在launch文件中单独启动

函数列表：
- quaternion_to_euler(q): 将四元数转换为欧拉角(roll, pitch, yaw)
- normalize_angle(angle): 将角度归一化到[-π, π]范围
- calculate_distance(p1, p2): 计算两个点(x, y)之间的欧氏距离（点对象格式）
- calculate_distance_xy(x1, y1, x2, y2): 计算两个点之间的欧氏距离（坐标参数格式）
"""
import math


def quaternion_to_euler(q):
    t0 = +2.0 * (q.w * q.x + q.y * q.z)
    t1 = +1.0 - 2.0 * (q.x * q.x + q.y * q.y)
    roll = math.atan2(t0, t1)

    t2 = +2.0 * (q.w * q.y - q.z * q.x)
    t2 = +1.0 if t2 > +1.0 else t2
    t2 = -1.0 if t2 < -1.0 else t2
    pitch = math.asin(t2)

    t3 = +2.0 * (q.w * q.z + q.x * q.y)
    t4 = +1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    yaw = math.atan2(t3, t4)

    return roll, pitch, yaw


def normalize_angle(angle):
    while angle > math.pi:
        angle -= 2 * math.pi
    while angle < -math.pi:
        angle += 2 * math.pi
    return angle


def calculate_distance(p1, p2):
    return math.sqrt((p1.x - p2.x) ** 2 + (p1.y - p2.y) ** 2)


def calculate_distance_xy(x1, y1, x2, y2):
    return math.sqrt((x1 - x2) ** 2 + (y1 - y2) ** 2)
