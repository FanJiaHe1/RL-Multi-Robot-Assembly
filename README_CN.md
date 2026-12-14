# 三机器人装配与强化学习调度

伯明翰大学 MSc Robotics · Industrial Automation and Robotics · 第 14 组共同完成的课程项目

[英文主页](README.md) · [完整仿真视频](assets/Group14_Final_EN.mp4) · [实验结果](results/summary.md) · [安装与测试](docs/installation.md)

[![三台机械臂进行装配，FR5 将成品送入六层缓存仓](assets/demo_preview/cell.gif)](assets/Group14_Final_EN.mp4)

我们在紧凑的 Factory-in-a-Box 工作站内装配电动直线旋转平台。RA1 用 2F-85 夹爪放置零件，RA2 使用 MG4 完成零件和成品搬运，RA3 负责螺钉紧固。中央工作台翻转前，两只伸缩夹具卡住底座边缘。

FR5 沿原轨迹将成品放到蓝色升降平台上的托盘。机械臂退出后，缓存仓独立完成索引、收盘与换层，六层共容纳 36 件。双站目前只验证了静态布置。深度相机支架用于后续 RGB-D 感知及 VLA 研究。

团队记录的最终 RoboDK 完整装配演示约为 **8 分钟**。视频含两倍速片段，省略了重复装载。片长不能用作装配节拍。约 1180 秒来自早期事件模型。相同条件下，PPO 与优化后的规则基准用时相同。模型用时降低的 28.78% 来自速度、路径及工具操作调整。

在 Windows 上用 Python 3.10 运行 `setup.cmd`，再用 `run.cmd evaluate` 核对模型，或用 `run.cmd buffer-test` 检查库存及满仓保护。三维回放需要[按授权恢复模型](simulation/README.md)和有效的 RoboDK 许可。现有视频来自此前的仿真，未在本次整理中重新运行三维动画。

仓库目前仅限获授权人员访问。公开前需确认组员同意、课程规定及第三方素材授权。

