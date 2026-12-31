> L2 | Parent: ../AGENTS.md
# SO-101
policy.py 由 RGB 轮廓定位内耳并生成抓放轨迹。
sim_env.py 运行随机化场景并评测接触和落点。
real_driver.py 提供 STS3215 安全总线控制、平滑插值、温控与桌面卸力。
real_env.py 运行共享策略的真机单轮/Zero-shot/连续十轮评测与双路录像。
calib_sim.json 记录仿真俯视投影与分割参数。
calib_real.json 记录实测 1.28mm RMS 手眼矩阵与六轴零位标定。
real_zeroshot.jsonl 记录未改策略的 Zero-shot Sim2Real 评测日志。
real_iter1.jsonl 记录首次真机反馈迭代实测日志。
holdout_iter2.jsonl 记录双耳模型下 Iter2 留出集 300..319 评测日志。
docs/ 存放 Zero-shot 与 Iter1/Iter2 关键帧及投影诊断图。
dev1.jsonl 记录第一轮开发评测。
dev2.jsonl 记录第二轮开发评测。
freeze.sha256 固定策略、仿真标定与运动库版本。
holdout.jsonl 记录独立评测。
ref_upright.json 记录归中前直立与低趴参考。
homing_backup.json 记录六轴原偏移和写入值。
homing_readback.json 记录归中后刻度、锁与卸力状态。
initial.json 记录六轴只读状态。
videos/ 存放双路 MP4 与真机预检时间序列。
REPORT.md 汇总证据与测试边界。
control.py 提供关节逆解、开度和限速插值。
desk_sim.py 构建双耳独立碰撞的 MuJoCo 场景。
model/ 包含 MJCF、必要网格与上游许可。
requirements.txt 固定仿真依赖。
README.md 定义复现步骤与验收标准。
legacy/ 保存旧布局报告、校验和与评测。
dev3.jsonl 记录新布局初测。
dev4.jsonl 记录限速与全轮廓评分开发集。
preflight.json 记录重新上电后的只读状态。
final_telemetry.json 记录最近一次停机后的六轴状态。
rest_pixels.json 记录休息位双路时间戳和像素中心。
[PROTOCOL]: 变更时更新此头部，然后检查 AGENTS.md
