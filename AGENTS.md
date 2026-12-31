> L2 | Parent: ../AGENTS.md
# SO-101
policy.py 由 RGB 轮廓生成关节轨迹。
sim_env.py 运行随机化场景并评测接触和落点。
real_env.py 读取六轴状态、校验图像与预览轨迹。
calib_sim.json 记录俯视投影与分割参数。
calib_real.json 记录串口参数与待测标定字段。
dev1.jsonl 记录第一轮开发评测。
dev2.jsonl 记录第二轮开发评测。
freeze.sha256 固定策略、仿真标定与运动库版本。
holdout.jsonl 记录独立评测。
initial.json 记录六轴只读状态。
videos/ 存放双路 MP4 与真机预检时间序列。
REPORT.md 汇总证据与测试边界。
[PROTOCOL]: 变更时更新此头部，然后检查 AGENTS.md
