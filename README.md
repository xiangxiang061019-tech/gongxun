# R1 智能搬运：OPS 跑图

本分支包含 `r1_mission` 上位机导航包、静态赛场测试数据、离线验收脚本和编码规范。运行时依赖原 R1 的 ROS 2 Humble、`r1_interfaces`、Nav2 地图/速度平滑器和 OPS 底盘。当前为待实车验证版本；默认保留旧导航方式，显式设置 `ops_straight:=true` 才启用候选。未包含下位机固件、个人标定文件和原始实车日志。

- [跑图时间与验收](docs/route-validation.md)
- [编码规范](docs/coding-rules.md)

在仓库根目录运行离线测试（Python 3.10+，依赖 PyYAML）：

```sh
python tools/verify_ops_straight.py
python tools/route_budget.py
```

接入原 R1 时，仅替换/构建 `r1_mission`，在现有总启动文件中把 `ops_straight` 显式传到 `mission.launch.py`，并保留已对拍的 OPS 启动航向偏置和清零基准 `90°/90°`、横移系数 `−1.45`。启用前备份部署版本并核对进程实际读取的参数；切回 `ops_straight:=false` 可选择旧导航。不要并发启动两套任务节点。
