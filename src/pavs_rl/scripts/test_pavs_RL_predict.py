#!/usr/bin/env python

import sys
import gym
from gym import register
import numpy as np
import rospkg
import rospy
from geometry_msgs.msg import Twist  # 导入Twist消息
from frobs_rl.models.ppo import PPO
from frobs_rl.models.td3 import TD3
from frobs_rl.wrappers.NormalizeActionWrapper import NormalizeActionWrapper
from frobs_rl.wrappers.NormalizeObservWrapper import NormalizeObservWrapper

# 注册环境（保持不变）
register(
    id='PavsReachAvoidEnv-v0',
    entry_point='pavs_env.pavs_reachavoid_env:PavsReachAvoidEnv',
    max_episode_steps=100,
)

if __name__ == '__main__':

    rospy.logwarn("Start")
    rospy.init_node('train_Pavs03_predict')

    # 1. 创建/cmd_vel发布器，用于控制真实小车
    cmd_vel_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
    rospy.sleep(1)  # 等待发布器初始化

    env = gym.make('PavsReachAvoidEnv-v0')  # 你的环境
    env = NormalizeActionWrapper(env)
    env = NormalizeObservWrapper(env)  # 标准化观测空间

    rospack = rospkg.RosPack()
    pkg_path = rospack.get_path("pavs_rl")
    save_path = pkg_path + "/models/TD3/" + "trained_model_05_11_2025_17_51_20"  # 模型路径

    model = TD3.load_trained(save_path)
    # model = PPO.load_trained(save_path)  # 如需使用PPO，取消注释此行

    obs = env.reset()
    episodes = 4  # 总轮次
    epi_count = 0

    # 定义零速度指令
    stop_cmd = Twist()
    stop_cmd.linear.x = 0.0
    stop_cmd.linear.y = 0.0
    stop_cmd.linear.z = 0.0
    stop_cmd.angular.x = 0.0
    stop_cmd.angular.y = 0.0
    stop_cmd.angular.z = 0.0

    while epi_count < episodes:
        action, _states = model.predict(obs, deterministic=True)
        obs, reward, dones, info = env.step(action)

        if dones:
            rospy.loginfo("Observation: %s, Reward: %f, Done: %s, Info: %s", obs, reward, dones, info)
            epi_count += 1
            rospy.logwarn(f"Episode: {epi_count} 结束")

            # 2. 发送停止指令给真实小车（核心）
            cmd_vel_pub.publish(stop_cmd)
            rospy.loginfo("已向真实小车发送停止指令")

            # 3. 重置环境（虚拟小车复原）
            obs = env.reset()
            rospy.loginfo("小车已复原，等待30秒后开始下一轮...")

            # 4. 等待30秒（期间可再次发送停止指令，防止意外）
            rospy.sleep(30)

    # 最终停止真实小车
    cmd_vel_pub.publish(stop_cmd)
    env.close()
    sys.exit()