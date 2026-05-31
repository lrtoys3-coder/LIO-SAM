# `/lio_sam/mapping/scan2map_metrics` 字段解释与诊断方法

本文档解释 `mapOptmization.cpp` 中新增的 `/lio_sam/mapping/scan2map_metrics` 诊断 topic。

该 topic 类型为：

```text
std_msgs/msg/Float64MultiArray
```

数组字段顺序由代码中的 `msg.layout.dim[0].label` 给出：

```text
stamp attempted enough converged iterations degenerate coeff corner_coeff surf_coeff residual_mean_abs residual_rms residual_max_abs delta_r_deg delta_t_cm pose_delta_r_deg pose_delta_t_m eig_min eig_max eig_condition scan_corner_ds scan_surf_ds map_corner_ds map_surf_ds
```

也就是：

| index | name | 含义 |
| --- | --- | --- |
| `data[0]` | `stamp` | 当前雷达帧时间戳 |
| `data[1]` | `attempted` | 本帧是否实际进入 scan-to-map 优化 |
| `data[2]` | `enough` | 当前帧特征数是否满足优化入口条件 |
| `data[3]` | `converged` | LM 是否收敛 |
| `data[4]` | `iterations` | LM 迭代次数 |
| `data[5]` | `degenerate` | Hessian 是否退化 |
| `data[6]` | `coeff` | 有效点线/点面约束总数 |
| `data[7]` | `corner_coeff` | 有效角点约束数 |
| `data[8]` | `surf_coeff` | 有效面点约束数 |
| `data[9]` | `residual_mean_abs` | 平均绝对残差 |
| `data[10]` | `residual_rms` | RMS 残差 |
| `data[11]` | `residual_max_abs` | 最大残差 |
| `data[12]` | `delta_r_deg` | 最后一轮 LM 旋转增量，单位为度 |
| `data[13]` | `delta_t_cm` | 最后一轮 LM 平移增量，单位为厘米 |
| `data[14]` | `pose_delta_r_deg` | 本帧 scan-to-map 相对初值的总旋转修正 |
| `data[15]` | `pose_delta_t_m` | 本帧 scan-to-map 相对初值的总平移修正 |
| `data[16]` | `eig_min` | $A^T A$ 最小特征值 |
| `data[17]` | `eig_max` | $A^T A$ 最大特征值 |
| `data[18]` | `eig_condition` | 条件数 |
| `data[19]` | `scan_corner_ds` | 当前帧降采样后角点数 |
| `data[20]` | `scan_surf_ds` | 当前帧降采样后面点数 |
| `data[21]` | `map_corner_ds` | 局部地图降采样后角点数 |
| `data[22]` | `map_surf_ds` | 局部地图降采样后面点数 |

## 1. scan-to-map 优化的数学背景

LIO-SAM 的 mapping 模块每来一帧雷达特征点，先由 IMU 预积分或上一帧里程计给出初值 `transformTobeMapped`，然后把当前帧角点和面点变换到 map 坐标系，在局部地图中寻找对应的线或平面，构造点线残差和点面残差。

设当前待估计位姿增量为：

$$
\Delta x = [\Delta roll, \Delta pitch, \Delta yaw, \Delta t_x, \Delta t_y, \Delta t_z]^T
$$

每个匹配约束给出一个标量残差：

$$
r_i(x)
$$

对当前位姿线性化：

$$
r_i(x + \Delta x) \approx r_i(x) + J_i \Delta x
$$

把所有约束堆叠起来：

$$
r(x + \Delta x) \approx r + A \Delta x
$$

其中：

$$
A = J
b = -r
$$

代码中：

```cpp
matA  = A
matB  = b = -residual
matAtA = A^T A
matAtB = A^T b
matX = dx
```

优化目标是最小化平方残差：

$$
\min_{\Delta x} \|A \Delta x - b\|^2
$$

正规方程为：

$$
A^T A \Delta x = A^T b
$$

因此，`coeff`、`residual_*`、`delta_*`、`eig_*`、`degenerate` 这些指标分别对应：

- 约束数量是否足够。
- 残差是否小，是否被优化降低。
- 求出来的位姿增量是否趋近于 0。
- $A^T A$ 是否满秩，是否存在不可观方向。
- 本帧 scan-to-map 到底有没有把 IMU 初值修正回来。

注意：代码函数名叫 `LMOptimization`，但当前实现本质是 LOAM 风格的高斯牛顿正规方程求解，并带有退化方向投影。它没有显式引入 Levenberg-Marquardt 的阻尼项 $\lambda I$。

## 2. `data[3] converged`: LM 是否收敛

### 定义

`converged` 为布尔值：

- `1.0`: 本帧 scan-to-map 在 30 次迭代内满足收敛条件
- `0.0`: 没有满足收敛条件

代码中的收敛条件为：

```cpp
deltaR < 0.05 && deltaT < 0.05
```

其中：

- `deltaR`: 最后一轮旋转增量范数，单位为度
- `deltaT`: 最后一轮平移增量范数，单位为厘米

也就是说：

$$
\delta R < 0.05 deg
\delta T < 0.05 cm
$$

### 该参数怎么来

每次 LM/GN 迭代都会求解：

$$
\Delta x = (A^T A)^{-1} A^T b
$$

然后将 `dx` 加到 `transformTobeMapped`。如果某轮求出的 `dx` 很小，则认为当前位姿已经处在局部最优附近。

### 作用

`converged` 用来判断优化过程是否稳定停止。

静止场景中，理想情况是：

- `converged = 1`
- `iterations` 较小
- `delta_r_deg` 接近 0
- `delta_t_cm` 接近 0
- `pose_delta_t_m` 接近 0

如果静止时长期：

- `converged = 0`
- `iterations = 30`
- `delta_t_cm` 不小

说明 scan-to-map 一直找不到稳定最优点，当前匹配关系、残差模型、初值、deskew、外参、时间同步或局部地图可能存在问题。

### 数学解释

最小二乘问题在局部线性化下满足：

$$
grad = A^T(A \Delta x - b)
$$

当到达局部最优附近时，梯度趋近于 0，继续求解得到的增量 `dx` 也会趋近于 0。

因此：

$\|\Delta x\|$ 很小

是“优化已经没有明显可更新方向”的数值证据。

反过来，如果每轮 `dx` 仍然较大，说明当前估计还没有稳定下来，或者线性化模型和匹配关系每轮都在改变，导致优化无法稳定收敛。

## 3. `data[4] iterations`: LM 迭代次数

### 定义

本帧 scan-to-map 优化实际执行的迭代次数。

最大为 30。

### 该参数怎么来

`scan2MapOptimization()` 中循环：

```cpp
for (int iterCount = 0; iterCount < 30; iterCount++)
```

每轮重新：

1. 基于当前位姿找点线/点面对应
2. 构造残差和 Jacobian
3. 解正规方程
4. 更新位姿
5. 判断是否收敛

`iterations = iterCount + 1`。

### 作用

`iterations` 能反映优化难度。

常见判读：

| 现象 | 可能含义 |
| --- | --- |
| `iterations` 小，`converged = 1` | 初值好，匹配稳定 |
| `iterations` 大，`converged = 1` | 初值有偏差，或者匹配非线性较强，但最终仍收敛 |
| `iterations = 30`，`converged = 0` | 没有达到收敛条件，需要重点排查 |
| 静止时 `iterations` 逐渐变大 | 局部地图、IMU 初值或对应关系可能在缓慢变差 |

### 数学解释

高斯牛顿法依赖局部线性近似：

$$
r(x + \Delta x) \approx r(x) + J \Delta x
$$

当初值接近真实位姿时，一阶近似有效，少量迭代即可使 `dx` 很小。

当初值远、对应关系错误、局部地图漂移或运动畸变未补偿时，线性近似质量下降，每轮只会得到不稳定或不充分的修正，迭代次数就会上升。

因此，`iterations` 不是精确误差，但它是优化稳定性的强指示器。

## 4. `data[5] degenerate`: Hessian 是否退化

### 定义

`degenerate` 为布尔值：

- `1.0`: 当前 $A^T A$ 存在弱约束方向，代码判定为退化
- `0.0`: 未触发退化判定

代码在第 0 次迭代计算 $A^T A$ 的特征值：

```cpp
cv::eigen(matAtA, matE, matV);
```

然后用阈值：

```cpp
float eignThre[6] = {100, 100, 100, 100, 100, 100};
```

如果某些特征值低于阈值，就把对应特征向量方向置零，并设置：

```cpp
isDegenerate = true;
```

### 该参数怎么来

设：

$$
H = A^T A
$$

对 `H` 做特征分解：

$$
H = V \Lambda V^T
$$

其中 `Lambda` 的对角线是特征值：

$$
\lambda_1 >= \lambda_2 >= ... >= \lambda_6
$$

如果某个 $\lambda_i$ 很小，说明该特征向量方向上的残差变化很小，也就是这个自由度不可观或弱可观。

### 作用

`degenerate` 能说明点云几何约束是否足以约束 6 自由度位姿。

典型例子：

- 长走廊中沿走廊方向平移弱约束。
- 大平面场景中某些平移或 yaw 弱约束。
- 结构重复场景中多个位姿产生相似残差。
- 静止时局部地图如果被漂移关键帧污染，几何约束可能看起来很多，但实际约束方向退化。

静止漂移问题中，如果：

- `degenerate = 1`
- `eig_min` 很小
- `eig_condition` 很大

说明 scan-to-map 没有足够几何信息约束所有位姿自由度。此时即使残差看起来不大，也可能沿弱约束方向缓慢滑动。

### 数学解释

最小二乘目标：

$$
F(\Delta x) = \|A \Delta x - b\|^2
$$

其二阶近似曲率由：

$$
H = A^T A
$$

决定。

对任意单位方向 `v`，目标函数沿该方向的曲率为：

$$
v^T H v
$$

如果 `v` 是 `H` 的特征向量：

$$
H v = \lambda v
$$

则：

$$
v^T H v = \lambda
$$

当 $\lambda$ 很小时，沿 `v` 方向移动位姿，残差几乎不变。也就是说，点云匹配无法可靠判断该方向应该怎么修正。

因此，小特征值对应不可观方向；`degenerate` 是对不可观方向的直接检测。

## 5. `data[6] coeff`: 有效点线/点面约束总数

### 定义

`coeff` 是本轮 LM 实际参与正规方程的有效约束数量：

$$
\text{coeff} = \text{corner\_coeff} + \text{surf\_coeff}
$$

代码中对应：

```cpp
laserCloudOri->size()
```

每个有效约束向 `laserCloudOri` 和 `coeffSel` 各插入一个点。

### 该参数怎么来

角点约束来自 `cornerOptimization()`：

当前角点 -> 地图中 5 个最近角点 -> 拟合线 -> 点线残差

面点约束来自 `surfOptimization()`：

当前面点 -> 地图中 5 个最近面点 -> 拟合平面 -> 点面残差

只有通过几何有效性判断且权重 `s > 0.1` 的约束才会被计入。

### 作用

`coeff` 说明参与优化的有效约束是否足够多。

如果 `coeff` 很少，正规方程的信息量不足，优化很容易不稳定。

如果 `coeff` 很多但仍漂移，需要继续看：

- `degenerate`
- `eig_min`
- `eig_condition`
- `residual_rms`
- `pose_delta_t_m`

因为“数量多”不等价于“几何方向充分”。

### 数学解释

矩阵 `A` 的行数等于约束数量 `coeff`，列数为 6，对应 6 自由度位姿。

要约束 6 自由度，至少需要：

$$
rank(A) = 6
$$

约束数量太少时：

$$
\operatorname{rank}(A) \leq \text{number\_of\_rows} < 6
$$

必然无法完整约束 6 自由度。

约束数量足够多时，也只说明可能满秩，不保证满秩。例如所有点都来自同一个平面，约束行方向高度相关，`rank(A)` 仍可能不足或病态。

因此，`coeff` 反映样本数量，`eig_min/eig_condition` 反映这些样本是否形成了有效几何约束。

## 6. `data[7] corner_coeff`: 有效角点约束数

### 定义

`corner_coeff` 是本轮 LM 中有效点线约束的数量。

### 该参数怎么来

在 `cornerOptimization()` 中，当前帧角点变换到 map 坐标系后，在局部角点地图中寻找 5 个最近邻。

如果这 5 个点能形成明显线结构，则构造点到线的距离残差。

代码中线结构判断大致为：

```cpp
matD1.at<float>(0, 0) > 3 * matD1.at<float>(0, 1)
```

即最大主方向特征值明显大于第二主方向特征值，说明近邻点接近一条线。

### 作用

角点约束对旋转和横向平移通常很有帮助，尤其在边缘、柱体、墙角等结构明显的场景中。

如果 `corner_coeff` 很少：

- 角点提取不足。
- 雷达场景缺少线状结构。
- 最近邻搜索失败。
- 局部地图与当前帧错位太大。
- 特征阈值或降采样参数不合适。

### 数学解释

点线残差约束的是点到地图线的垂直距离。

设地图线方向为单位向量 `u`，线上一点为 `p0`，当前点变换后为 `p`，点线残差大小近似为：

$$
r = \|(p - p0) x u\|
$$

该残差对位姿的 Jacobian 提供了垂直于线方向的约束。

当场景中线方向丰富时，多条线约束能从不同方向限制位姿变化，使 `A` 的列更独立，提高 $A^T A$ 的秩和最小特征值。

## 7. `data[8] surf_coeff`: 有效面点约束数

### 定义

`surf_coeff` 是本轮 LM 中有效点面约束的数量。

### 该参数怎么来

在 `surfOptimization()` 中，当前帧面点变换到 map 坐标系后，在局部面点地图中寻找 5 个最近邻。

用这 5 个点拟合平面：

$$
pa x + pb y + pc z + pd = 0
$$

如果 5 个近邻到该平面的距离都小于阈值，则认为平面有效。

当前点到平面的残差为：

$$
r = pa x + pb y + pc z + pd
$$

### 作用

面点约束通常是 LIO-SAM 中数量最多、最稳定的约束。它对 roll、pitch、z、横向平移等方向往往很敏感。

如果 `surf_coeff` 很少：

- 面点提取不足。
- 降采样过强。
- 当前帧和局部地图错位较大。
- 时间同步或 deskew 导致点云形变。
- 局部地图被错误关键帧污染。

如果 `surf_coeff` 很多但 `degenerate=1`，常见原因是面点几何单一。例如全部来自一个地面平面，数量很多但只能强约束平面法向方向。

### 数学解释

点面残差为：

$$
r = n^T p + d
$$

其中 `n` 是平面单位法向量。

对小位姿扰动，点坐标变化为：

$$
dp \approx -[p]x dtheta + dt
$$

因此残差变化为：

$$
dr = n^T dp = n^T(-[p]x dtheta + dt)
$$

这就是 `A` 中一行 Jacobian 的来源。

如果所有平面法向量都相同，比如只有水平地面，则 `n` 的方向单一，很多行 Jacobian 高度相关，只能强约束少数自由度，无法完整约束 6 自由度。

## 8. `data[9] residual_mean_abs`: 平均绝对残差

### 定义

所有有效约束残差绝对值的平均：

$$
\text{residual\_mean\_abs} = \frac{1}{N}\sum_i |r_i|
$$

代码中残差来自：

```cpp
matB.at<float>(i, 0) = -coeff.intensity;
```

因此：

$$
r_i = \text{coeff.intensity}
$$

### 该参数怎么来

`coeff.intensity` 在角点和面点优化中保存带权残差：

- `corner`: $s \times$ 点线距离
- `surf`: $s \times$ 点面距离

其中 `s` 是 LOAM 风格的距离权重，残差越大，权重越小。

### 作用

`residual_mean_abs` 描述整体匹配误差的平均水平。

静止且地图正确时，它应该较小且稳定。

如果静止过程中：

`residual_mean_abs` 持续增大

说明当前帧和局部地图的一致性在变差。

如果：

- `residual_mean_abs` 很小
- 但 `pose_delta_t_m` 或 odom 仍然漂移

可能说明漂移方向是弱约束方向，沿该方向移动不会明显增加残差，需要重点看 `eig_min` 和 `eig_condition`。

### 数学解释

优化目标是：

$$
F = \sum_i r_i^2
$$

`residual_mean_abs` 不是目标函数本身，但它是残差一阶尺度的稳健概览。

如果所有残差都小，则：

$\sum_i |r_i| / N$ 小

说明当前位姿下点到线/点到面的平均距离小。

但是残差小不必然代表位姿正确。若环境退化，存在一条方向 `v` 使：

$$
A v \approx 0
$$

则沿 `v` 移动：

$$
r(x + \alpha v) \approx r(x) + \alpha A v \approx r(x)
$$

残差几乎不变，但位姿已经改变。这就是静止时“残差看起来好但仍慢漂”的数学原因之一。

## 9. `data[10] residual_rms`: RMS 残差

### 定义

残差均方根：

$$
\text{residual\_rms} = \sqrt{\frac{1}{N}\sum_i r_i^2}
$$

### 该参数怎么来

代码统计所有有效约束的 `matB`：

```cpp
residualSqSum += residual * residual;
residualRms = sqrt(residualSqSum / laserCloudSelNum);
```

### 作用

`residual_rms` 与最小二乘目标函数直接对应。

因为优化目标是：

$$
\min \sum_i r_i^2
$$

所以 `residual_rms` 比 `residual_mean_abs` 更敏感于大残差。

如果 `residual_rms` 明显大于 `residual_mean_abs`，说明存在少量较大的离群残差。

静止漂移场景中：

- `residual_rms` 稳定且小，但漂移存在：优先怀疑退化、不可观方向、局部地图被一起带着漂。
- `residual_rms` 持续增大：优先怀疑匹配错误、deskew 错误、外参错误、时间同步错误、局部地图污染。
- `residual_rms` 突然跳变：可能发生错误关键帧、动态物体干扰或初值跳变。

### 数学解释

设目标函数：

$$
F = \sum_i r_i^2
$$

则：

$$
\text{residual\_rms} = \sqrt{\frac{F}{N}}
$$

因此 `residual_rms` 是目标函数归一化后的尺度。

如果 `residual_rms` 降低，说明最小二乘目标降低。如果 `residual_rms` 不降低但位姿仍不断更新，说明更新方向没有有效减少目标函数，优化可能在错误对应、退化方向或非线性区域内震荡。

## 10. `data[11] residual_max_abs`: 最大残差

### 定义

所有有效约束残差绝对值的最大值：

$$
\text{residual\_max\_abs} = \max_i |r_i|
$$

### 该参数怎么来

代码中遍历 `matB`：

```cpp
residualMaxAbs = std::max(residualMaxAbs, residual);
```

### 作用

`residual_max_abs` 用来发现最坏匹配。

如果平均残差不大，但最大残差很大，说明可能存在少量错误对应或动态物体点。

如果最大残差长期偏大：

- 最近邻对应可能错误。
- 局部地图中混入了漂移关键帧。
- 点云 deskew 有问题。
- 外参或时间同步有系统误差。
- 权重函数没有完全抑制离群点。

### 数学解释

最小二乘目标对大残差非常敏感：

$$
F = \sum_i r_i^2
$$

一个残差为 `10e` 的点，对目标函数的贡献是普通残差 `e` 的 100 倍。

因此，最大残差能提示目标函数是否被少数错误约束主导。

不过，LIO-SAM 的残差带有权重 `s`，大残差会被降低权重甚至剔除，所以 `residual_max_abs` 更适合作为异常提示，而不是单独判断优化失败的充分条件。

## 11. `data[12] delta_r_deg`: 最后一轮 LM 旋转增量

### 定义

最后一次 LM/GN 求解得到的旋转更新量范数，单位为度：

$$
\text{delta\_r\_deg} = \sqrt{\Delta roll^2 + \Delta pitch^2 + \Delta yaw^2}
$$

其中每个角度从弧度转换为度。

### 该参数怎么来

代码中：

```cpp
deltaR = sqrt(
  rad2deg(dx_roll)^2 +
  rad2deg(dx_pitch)^2 +
  rad2deg(dx_yaw)^2
)
```

这里的 `dx` 就是正规方程求出的 `matX`。

### 作用

`delta_r_deg` 表示最后一轮优化还想对旋转修正多少。

静止时，理想情况是：

`delta_r_deg` 接近 0

如果静止时 `delta_r_deg` 长期不小，说明 scan-to-map 每帧或每轮都在尝试改变姿态。

可能原因：

- IMU roll/pitch 初值和点云约束冲突。
- IMU 外参错误。
- lidar 到 imu 的旋转外参错误。
- deskew 使用的角速度方向或时间戳错误。
- 地面/墙面约束错误地推动姿态。

### 数学解释

正规方程解：

$$
\Delta x = H^{-1} g
$$

其中：

$$
H = A^T A
g = A^T b
$$

旋转部分 `dx_rot` 是目标函数在旋转自由度上下降方向的估计。

如果 $\|\Delta x_{\text{rot}}\|$ 很小，说明当前位姿在旋转方向上已经接近局部最优，或者该方向被退化投影抑制。

如果 $\|\Delta x_{\text{rot}}\|$ 较大，说明残差梯度仍然认为旋转需要明显调整。

## 12. `data[13] delta_t_cm`: 最后一轮 LM 平移增量

### 定义

最后一次 LM/GN 求解得到的平移更新量范数，单位为厘米：

$$
\text{delta\_t\_cm} = 100 \sqrt{\Delta t_x^2 + \Delta t_y^2 + \Delta t_z^2}
$$

### 该参数怎么来

代码中：

```cpp
deltaT = sqrt(
  (matX[3] * 100)^2 +
  (matX[4] * 100)^2 +
  (matX[5] * 100)^2
)
```

### 作用

`delta_t_cm` 表示最后一轮优化还想对平移修正多少。

静止时，理想情况是：

`delta_t_cm` 接近 0

如果静止时：

- `delta_t_cm` 不小
- `converged = 0`
- `iterations = 30`

说明平移优化没有稳定下来。

如果：

- `delta_t_cm` 很小
- `pose_delta_t_m` 很大

说明本帧经过多轮优化后已经收敛，但整体相对初值被修正了较多。此时要判断这个较大的总修正是正确地拉回 IMU 漂移，还是错误地推动位姿漂移。

### 数学解释

平移增量来自 `dx` 的后三维。它是最小化线性化目标：

$$
min \|A \Delta x - b\|^2
$$

得到的最优步长。

当优化接近局部最小值时，一阶最优条件：

$$
A^T(A \Delta x - b) = 0
$$

会导致继续求解的 `dx` 变小。因此，最后一轮平移增量小，是局部收敛的数值证据。

## 13. `data[14] pose_delta_r_deg`: 本帧 scan-to-map 总旋转修正

### 定义

本帧 scan-to-map 优化结束后的姿态，与优化开始前初值之间的旋转差范数，单位为度：

$$
\text{pose\_delta\_r\_deg} =
\sqrt{
  (roll_{\text{final}} - roll_{\text{initial}})^2 +
  (pitch_{\text{final}} - pitch_{\text{initial}})^2 +
  (yaw_{\text{final}} - yaw_{\text{initial}})^2
}
$$

### 该参数怎么来

进入 `scan2MapOptimization()` 时记录：

```cpp
scan2MapInitialTransform[i] = transformTobeMapped[i];
```

优化和 `transformUpdate()` 后，再计算最终位姿与初始位姿的差。

### 作用

该指标回答一个关键问题：

scan-to-map 本帧到底改了多少 IMU/odom 初值？

在你的静止漂移问题中，这个指标非常重要。

如果 `/cloud_registered` 漂移，同时：

- `pose_delta_r_deg` 很小
- `pose_delta_t_m` 很小

说明 scan-to-map 几乎没有修正初值，漂移主要来自 IMU 预积分/初值，并且点云优化没有拉回来。

如果 `/cloud_registered` 漂移，同时：

`pose_delta_r_deg` 或 `pose_delta_t_m` 持续非零

说明 scan-to-map 本身每帧都在对位姿施加修正，漂移可能来自错误匹配、局部地图污染或错误残差梯度。

### 数学解释

单轮增量为：

$$
\Delta x_k
$$

多轮优化后的总修正近似为：

$$
\Delta x_{\text{total}} \approx \sum_k \Delta x_k
$$

`pose_delta_r_deg` 是这个总修正的旋转部分范数。

`delta_r_deg` 只看最后一轮是否收敛，`pose_delta_r_deg` 看本帧从初值到结果整体被改了多少。

因此两者含义不同：

- `delta_r_deg` 小：最后一轮已经不怎么动
- `pose_delta_r_deg` 大：本帧整体曾经被修正很多

这能区分“收敛了但修正很大”和“根本没收敛”。

## 14. `data[15] pose_delta_t_m`: 本帧 scan-to-map 总平移修正

### 定义

本帧 scan-to-map 优化结束后的平移，与优化开始前初值之间的距离，单位为米：

$$
\text{pose\_delta\_t\_m} =
\sqrt{
  (x_{\text{final}} - x_{\text{initial}})^2 +
  (y_{\text{final}} - y_{\text{initial}})^2 +
  (z_{\text{final}} - z_{\text{initial}})^2
}
$$

### 该参数怎么来

与 `pose_delta_r_deg` 一样，它比较的是：

- `scan2MapOptimization()` 开始前的 `transformTobeMapped`
- `scan2MapOptimization()` 结束后的 `transformTobeMapped`

### 作用

该指标直接量化 scan-to-map 对平移初值的修正能力。

静止时建议重点观察：

`pose_delta_t_m`

判读方式：

| 现象 | 解释 |
| --- | --- |
| `pose_delta_t_m` 接近 0，odom 仍漂 | 点云优化没有拉回 IMU/odom 初值 |
| `pose_delta_t_m` 稳定小幅修正，odom 稳定 | 正常 |
| `pose_delta_t_m` 持续同方向较大，odom 漂 | scan-to-map 可能在推动漂移 |
| `pose_delta_t_m` 突然变大 | 初值跳变、错误对应、局部地图突变或动态干扰 |

### 数学解释

假设当前帧初值为：

$$
x_0
$$

scan-to-map 求得结果：

$$
x*
$$

则：

$$
\text{pose\_delta} = x^\ast - x_0
$$

如果点云约束强且地图正确，当 IMU 初值有漂移时，优化应给出反向修正：

- $x^\ast$ 更接近真实位姿
- `pose_delta` 抵消初值误差

如果 `pose_delta_t_m` 长期接近 0，而初值持续漂移，说明目标函数在漂移方向上没有提供足够梯度，数学上表现为：

$A^T b$ 在该方向上很小

或该方向被判定为退化并投影掉。

如果 `pose_delta_t_m` 长期非零且方向错误，说明当前残差梯度：

$$
g = A^T b
$$

正在把位姿推向错误方向，通常来自错误对应或错误地图。

## 15. `data[16] eig_min`: $A^T A$ 最小特征值

### 定义

`eig_min` 是正规方程 Hessian 近似矩阵：

$$
H = A^T A
$$

的最小特征值。

### 该参数怎么来

代码在第 0 次迭代计算：

```cpp
cv::eigen(matAtA, matE, matV);
eig_min = matE.at<float>(0, 5);
```

OpenCV 的 `cv::eigen` 对对称矩阵返回按降序排列的特征值，因此：

$$
\text{eig\_max} = \text{matE}[0]
\text{eig\_min} = \text{matE}[5]
$$

### 作用

`eig_min` 衡量最弱约束方向的强度。

如果 `eig_min` 很小，说明至少有一个位姿方向几乎不影响残差，也就是该方向不可观或弱可观。

静止漂移中，如果：

- `eig_min` 很小
- `residual_rms` 小
- `pose_delta_t_m` 小或漂移持续存在

说明 scan-to-map 可能在弱约束方向上无法纠正漂移。

### 数学解释

对单位方向 `v`，目标函数二阶项为：

$$
\|A (\alpha v)\|^2 = \alpha^2 v^T A^T A v
$$

若 `v` 是最小特征值对应的特征向量：

$$
v^T H v = \text{eig\_min}
$$

则沿该方向移动 `alpha` 时，目标函数增加量约为：

$$
\alpha^2 \text{eig\_min}
$$

当 `eig_min` 很小时，即使位姿沿该方向移动较多，残差也只增加很少。点云匹配自然无法可靠阻止该方向漂移。

这就是 `eig_min` 能说明退化和不可观问题的数学原因。

## 16. `data[18] eig_condition`: 条件数

### 定义

条件数定义为：

$$
\text{eig\_condition} = \frac{\text{eig\_max}}{\text{eig\_min}}
$$

如果 `eig_min` 非常接近 0，则条件数趋近无穷大。

### 该参数怎么来

代码中：

```cpp
eigCondition = eigMin > 1e-9 ? eigMax / eigMin : infinity
```

### 作用

条件数描述正规方程的病态程度。

即使 `eig_min` 没有低到触发退化，只要：

`eig_condition` 很大

也说明不同方向的约束强度差异极大，优化结果对噪声非常敏感。

常见判读：

| 现象 | 解释 |
| --- | --- |
| `eig_condition` 小 | 各方向约束较均衡 |
| `eig_condition` 大 | 存在强弱方向差异，弱方向容易漂 |
| `eig_condition` 极大或 inf | 接近奇异，不可观方向明显 |
| `eig_condition` 变大同时 odom 漂 | 漂移很可能发生在弱约束方向 |

### 数学解释

最小二乘解为：

$$
\Delta x = H^{-1} g
$$

如果观测和残差中有小噪声：

$$
g \rightarrow g + \delta g
$$

解的扰动为：

$$
\delta_{\Delta x} = H^{-1}\delta g
$$

在特征分解下：

$$
H^{-1} = V \Lambda^{-1} V^T
$$

小特征值方向会被 $1 / \lambda$ 放大。

因此，当：

$$
\text{eig\_condition} = \frac{\text{eig\_max}}{\text{eig\_min}}
$$

很大时，小的残差噪声、对应误差、时间同步误差、deskew 误差都可能在弱约束方向上造成很大的位姿更新。

这就是条件数能解释“约束看起来很多但仍然约束不过来”的核心数学原因。

## 17. 推荐的实时观察命令

查看原始数据：

```bash
ros2 topic echo /lio_sam/mapping/scan2map_metrics
```

查看发布频率：

```bash
ros2 topic hz /lio_sam/mapping/scan2map_metrics
```

用 `rqt_plot` 观察关键曲线：

```bash
rqt_plot /lio_sam/mapping/scan2map_metrics/data[3] \
         /lio_sam/mapping/scan2map_metrics/data[4] \
         /lio_sam/mapping/scan2map_metrics/data[10] \
         /lio_sam/mapping/scan2map_metrics/data[13] \
         /lio_sam/mapping/scan2map_metrics/data[15] \
         /lio_sam/mapping/scan2map_metrics/data[18]
```

建议录 bag 时同时录：

```bash
ros2 bag record \
  /lio_sam/mapping/scan2map_metrics \
  /lio_sam/mapping/odometry \
  /lio_sam/mapping/odometry_incremental \
  /lio_sam/mapping/cloud_registered \
  /lio_sam/mapping/map_local
```

## 18. 静止漂移问题的判读流程

### 情况 A: 点云优化没有把 IMU 漂移拉回来

典型现象：

- odom 或 `cloud_registered` 缓慢漂移
- `pose_delta_t_m` 接近 0
- `pose_delta_r_deg` 接近 0
- `converged = 1`
- `residual_rms` 小

解释：

scan-to-map 每帧几乎没有修正初值。可能原因是点云约束在漂移方向弱可观，或者局部地图也被漂移带着走，导致当前帧和局部地图之间仍然能匹配上。

重点看：

- `eig_min`
- `eig_condition`
- `degenerate`

### 情况 B: scan-to-map 本身在推动漂移

典型现象：

- `pose_delta_t_m` 持续非零
- `pose_delta_r_deg` 持续非零
- `residual_rms` 可能不大
- `cloud_registered` 随优化结果缓慢移动

解释：

残差梯度正在把位姿推向某个方向。可能原因是局部地图污染、错误对应、外参错误、时间同步错误或 deskew 错误。

重点看：

- `residual_rms`
- `residual_max_abs`
- `corner_coeff / surf_coeff`
- `delta_t_cm`
- `delta_r_deg`

### 情况 C: 优化没有收敛

典型现象：

- `converged = 0`
- `iterations = 30`
- `delta_t_cm` 不小
- `delta_r_deg` 不小

解释：

优化在 30 次迭代内没有到达小增量状态。可能原因是初值差、对应关系跳变、特征几何错误、局部地图错误或运动畸变。

重点看：

- `residual_rms` 是否下降
- `residual_max_abs` 是否异常
- `coeff` 是否足够
- `eig_condition` 是否过大

### 情况 D: 约束数量很多但仍然漂

典型现象：

- `coeff` 很大
- `surf_coeff` 很大
- `residual_rms` 小
- `degenerate = 1`
- `eig_min` 小
- `eig_condition` 大

解释：

约束数量充足，但几何方向不充分。大量共面点或方向单一的结构会产生很多行 `A`，但这些行线性相关，无法稳定约束 6 自由度。

数学上就是：

- `rows(A)` 很多
- `rank(A)` 仍然不足或病态

因此必须同时看数量指标和特征值指标。

## 19. 重要注意事项

1. `residual_*` 统计的是当前代码中的带权残差 `coeff.intensity`，不是原始无权点线/点面距离。

2. `residual_*` 是最后一次 LM 调用中求解前的残差统计。若本轮收敛，最后一次更新量已经很小，所以它可以近似代表最终残差水平。

3. `eig_min/eig_condition/degenerate` 当前只在第 0 次迭代统计，因为原始 LIO-SAM 也是在第 0 次迭代做退化方向判定。

4. `converged = 1` 只说明最后一步增量小，不等价于全局位姿正确。错误局部最优也可以收敛。

5. `residual_rms` 小也不等价于位姿正确。退化场景中，错误方向移动可能不会显著改变残差。

6. 静止状态下，判断 scan-to-map 是否有效，不能只看 `/cloud_registered` 和 `/map_local` 视觉上是否贴合。应该同时看：

- `converged`
- `iterations`
- `pose_delta_t_m`
- `residual_rms`
- `eig_min`
- `eig_condition`
- `degenerate`

这些量分别回答：

- 是否收敛
- 收敛是否困难
- 本帧是否实际修正初值
- 匹配误差是否小
- 几何约束是否足够
- 问题是否病态
- 是否存在不可观方向
