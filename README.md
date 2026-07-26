# Real-flight Multirotor Inertia Identification

从 PX4/MAVROS ROS1 bag 中读取机械 RPM、原始 IMU 和里程计，离线运行 UKF，输出质量、三轴惯量、收敛统计和图片。

仓库包含一份真实 8 英寸四旋翼示例：`example/odin_20260720_210152.bag`。

![Odin inertia result](example/expected/inertia.png)

## 环境

已验证环境：

- Ubuntu 20.04
- ROS Noetic
- Python 3
- Catkin
- MAVROS messages

安装基础依赖：

```bash
sudo apt update
sudo apt install \
  ros-noetic-ros-base \
  ros-noetic-mavros-msgs \
  python3-empy python3-numpy python3-matplotlib python3-yaml \
  libeigen3-dev
```

如果已经安装 ROS Noetic 和 MAVROS，一般不需要额外安装。

## 最快使用

```bash
git clone <你的 GitHub 仓库地址>
cd real-flight-inertia-identification
./identify.sh example/odin_20260720_210152.bag
```

第一次运行会自动执行 `catkin_make`。完整示例在普通电脑上大约需要两分钟，因为 bag 默认按 0.5 倍速重放，避免 61 个 sigma 点的 UKF 丢回调。

运行结束会打印类似：

```text
Thrust-regression mass: 1.3157 kg
Rigid-body inertia: [0.01125254, 0.00981258, 0.00607017] kg m^2
UKF tail mass: 1.3370 kg
UKF tail inertia: [0.01479169, 0.01802116, 0.01338486] kg m^2
```

不同 CPU 负载下，ROS 多话题回调的到达顺序可能带来小幅数值差异；应重点比较收敛状态、数量级和 `example/expected/` 中的曲线形状，而不是要求末位数字完全一致。若结果变化明显，可降低回放速度：

```bash
PLAY_RATE=0.25 ./identify.sh your_flight.bag
```

结果保存在：

```text
results/real_flight/<bag名称>/run_<时间>/
```

主要文件：

```text
mass.png                 质量曲线
inertia.png              三轴惯量和收敛区间
center_of_mass.png       质心曲线
covariance.png           协方差对角线
statistics.json          UKF 收敛统计
flight_analysis.json     刚体回归、激励和数据质量
parameter_estimates.csv  全部估计序列
used_config.yaml         本次实际使用的配置快照
```

仓库内预存的示例结果位于 `example/expected/`。

## 使用自己的 bag

```bash
./identify.sh /绝对路径/your_flight.bag
```

bag 至少需要：

```text
/mavros/esc_status
/mavros/imu/data_raw
/mavros/odometry/in
/mavros/extended_state
```

要求：

- `esc_status` 至少有 4 个 ESC；
- `esc_status.rpm` 是机械 RPM；
- `extended_state.landed_state == 2` 表示在空中；
- `/mavros/odometry/in` 和 IMU 使用一致的 `map/base_link`、ENU/FLU 定义；
- 飞行中要同时激励 roll、pitch、yaw，单纯悬停无法可靠辨识惯量。

## 录制新 bag

在飞机电脑运行：

```bash
./record.sh
```

按 `Ctrl-C` 完成录制。bag 默认写在 `record.sh` 所在目录，名称为：

```text
identification_YYYYMMDD_HHMMSS.bag
```

也可以指定目录：

```bash
BAG_DIR=/data/bags ./record.sh
```

## 换成自己的飞机

修改：

```text
catkin_ws/src/GeomInertiaEstimator/config/rl_8_inch_real_params.yaml
```

至少确认：

1. 质量和惯量初值；
2. 电机在 `ESCStatus` 数组中的顺序；
3. 每个电机的 `[x,y,z]` 位置；
4. 推力系数 `kf`；
5. 反扭矩系数 `km` 及符号；
6. 质心；
7. IMU、位姿和机体坐标系旋转。

当前 8 英寸飞机的完整参数见 [docs/PARAMETERS.md](docs/PARAMETERS.md)。

## 收敛判据

- 使用轨迹激励窗口最后 10% 的均值作为最终结果；
- 使用激励窗口最后 15% 检查收敛；
- 相对漂移不超过 2%；
- 相对标准差不超过 2%；
- 不允许 NaN、Inf 或时间戳倒退。

收敛只表示在当前动力学模型和标定参数下稳定。参考惯量本身可能不准确，不能仅凭 `CONVERGED` 就直接写入飞控。

## 主要踩坑

1. **RPM 单位重复转换**：PX4 双向 DShot 经极对数换算后通常已经是机械 RPM。本仓库只做一次 `RPM × 2π/60`。
2. **电机顺序错误**：PX4 Motor1–4 不等于 `ESCStatus` 数组的物理前后左右顺序，顺序错了仍可能得到“看起来稳定”的错误惯量。
3. **ENU/FLU 与 NED/FRD 混用**：MAVROS 已进行坐标转换，不能再无条件翻转 y/z。
4. **地面数据初始化**：地面接触力不在飞行动力学模型中，必须等转速超过门限后初始化。
5. **质心强制为零**：几毫米质心误差就会产生明显恒定力矩，UKF 可能通过增大惯量错误吸收。
6. **角速度过程噪声过小**：实机存在桨叶、气动和电机模型误差。`QOmega` 太小会迫使惯量漂移。
7. **sigma 点单边截断**：负惯量 sigma 点不能单独裁剪，否则均值持续向上偏。本实现对正负 sigma 点成对缩放。
8. **Odometry 协方差为 NaN**：部分 MAVROS/PX4 组合不提供有效协方差，桥接器会使用保守固定值。
9. **回放太快**：CPU 跟不上会丢消息并改变结果。默认 0.5 倍速；不要并行运行多个 UKF。
10. **回放并非逐位确定**：不同话题经 ROS 回调队列到达估计器的先后可能略有变化，末段均值会有小幅差异。判断时应结合刚体回归和多次飞行，而不是比较最后几位小数。
11. **收敛不等于真值**：`kf/km`、质心和空气动力模型不准确时，稳定结果仍可能有系统偏差。
12. **Conda 污染 ROS 构建**：ROS Noetic 应使用系统 `/usr/bin/python3`。`build.sh` 会清理 Python 环境并显式指定系统 Python/empy。

## 方法和许可

UKF/动力学代码基于：

- V. Wüest, V. Kumar, G. Loianno, “Online Estimation of Geometric and Inertia Parameters for Multirotor Aerial Vehicles,” ICRA 2019.
- 原始代码：`arplaboratory/GeomInertiaEstimator`
- PX4 适配来源：`mengchaoheng/GeomInertiaEstimator`

本仓库保留 GPL-3.0 许可，见 [LICENSE](LICENSE)。

## 示例 bag 大小

示例 bag 约 34 MB，低于 GitHub 100 MB 单文件限制，可以直接上传。若后续加入更多 bag，建议使用 Git LFS 或 GitHub Releases，避免仓库越来越大。
