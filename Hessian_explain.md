# Hessian、特征值退化判断与 LIO-SAM 中的退化方向投影

本文档解释以下问题：

1. 为什么 LIO-SAM/LOAM 中会根据 Hessian 的特征值判断退化。
2. 如果某些特征值低于阈值，为什么要把对应特征向量方向置零。
3. LIO-SAM 源代码是否就是这样处理的。
4. 为什么高斯牛顿中 Hessian 近似为 $H = A^T A$。
5. 为什么看 Hessian 的特征值，而不是直接看 Jacobian 矩阵 $A$ 的“特征值”。
6. 为什么阈值是 100，以及这个阈值应该如何理解。

## 1. 先给结论

LIO-SAM 源码中确实有退化处理，但要准确表述：

- 它不是把 Hessian 矩阵 $H = A^T A$ 的特征值改成 0。
- 它也不是把 Hessian 矩阵本身改成 0。
- 它是检测 $A^T A$ 的小特征值方向，然后把最终求得的位姿增量 $\Delta x$ 在这些弱约束方向上的分量投影为 0。

也就是说，源码做的是：

$$
\Delta x_{\text{projected}} = P \Delta x
$$

其中 $P$ 是由特征向量构造的投影矩阵。

这样做的目的不是为了让代价函数更小，而是为了避免在不可观或弱可观方向上使用不可靠的优化更新。

## 2. LIO-SAM 源码中相关代码

在 `src/mapOptmization.cpp` 的 `LMOptimization()` 中，构造正规方程：

```cpp
cv::transpose(matA, matAt);
matAtA = matAt * matA;
matAtB = matAt * matB;
cv::solve(matAtA, matAtB, matX, cv::DECOMP_QR);
```

数学上对应：

$$
H = A^T A
$$

$$
g = A^T b
$$

$$
H \Delta x = g
$$

其中：

- `matA` 是 Jacobian 矩阵 $A$。
- `matAtA` 是 $A^T A$。
- `matAtB` 是 $A^T b$。
- `matX` 是求出来的位姿增量 $\Delta x$。

第一次迭代时，源码对 `matAtA` 做特征分解：

```cpp
cv::eigen(matAtA, matE, matV);
matV.copyTo(matV2);

isDegenerate = false;
float eignThre[6] = {100, 100, 100, 100, 100, 100};
for (int i = 5; i >= 0; i--) {
  if (matE.at<float>(0, i) < eignThre[i]) {
    for (int j = 0; j < 6; j++) {
      matV2.at<float>(i, j) = 0;
    }
    isDegenerate = true;
  } else {
    break;
  }
}
matP = matV.inv() * matV2;
```

如果发生退化，则对求解得到的增量做投影：

```cpp
if (isDegenerate) {
  cv::Mat matX2(6, 1, CV_32F, cv::Scalar::all(0));
  matX.copyTo(matX2);
  matX = matP * matX2;
}
```

所以源码的实际逻辑是：

1. 先正常解正规方程得到 $\Delta x$。
2. 检查 $A^T A$ 的特征值。
3. 如果某些特征值小于阈值，认为对应方向退化。
4. 构造投影矩阵 $P$。
5. 用 $P \Delta x$ 替代原来的 $\Delta x$。

## 3. 它到底置零了什么

设：

$$
H = A^T A
$$

对 $H$ 做特征分解：

$$
H = V^T \Lambda V
$$

这里按照 OpenCV `cv::eigen()` 的存储习惯，`matV` 的每一行是一个特征向量。为便于理解，可以把 $V$ 理解为由正交特征向量组成的矩阵。

假设位姿增量为：

$$
\Delta x
$$

把它变换到特征向量坐标系：

$$
y = V \Delta x
$$

这里 $y_i$ 表示 $\Delta x$ 在第 $i$ 个特征向量方向上的分量。

如果某个方向的特征值 $\lambda_i$ 小于阈值，源码把 `matV2` 的第 $i$ 行置零。这相当于构造一个对角选择矩阵 $S$：

$$
S_{ii} =
\begin{cases}
1, & \lambda_i \geq \text{threshold} \\
0, & \lambda_i < \text{threshold}
\end{cases}
$$

投影后的增量为：

$$
\Delta x_{\text{projected}} = V^{-1} S V \Delta x
$$

源码中的：

```cpp
matP = matV.inv() * matV2;
matX = matP * matX2;
```

对应的正是：

$$
P = V^{-1} S V
$$

$$
\Delta x_{\text{projected}} = P \Delta x
$$

因此，严格说：

> LIO-SAM 不是把低于 100 的特征值置零，而是把低于阈值的特征值对应的特征向量方向上的位姿更新分量置零。

这两种说法差别很重要。

## 4. 为什么小特征值方向要置零

优化目标为：

$$
F(\Delta x) = \|A \Delta x - b\|^2
$$

如果只看当前线性化模型，目标函数的二阶项为：

$$
\Delta x^T A^T A \Delta x
$$

令：

$$
H = A^T A
$$

对于任意单位方向 $v$，沿这个方向移动 $\alpha$，令：

$$
\Delta x = \alpha v
$$

二阶项变化为：

$$
\Delta x^T H \Delta x = \alpha^2 v^T H v
$$

如果 $v$ 是 $H$ 的特征向量：

$$
H v = \lambda v
$$

则：

$$
v^T H v = \lambda
$$

因此沿该方向移动 $\alpha$ 时，代价函数的曲率近似为：

$$
\alpha^2 \lambda
$$

如果 $\lambda$ 很大，说明沿该方向移动一点点，残差平方和就会明显变大。这个方向被点云几何强约束。

如果 $\lambda$ 很小，说明沿该方向移动很多，残差平方和也变化很小。这个方向是弱约束或不可观方向。

所以小特征值意味着：

$$
A v \approx 0
$$

也就是：

$$
r(x + \alpha v) \approx r(x)
$$

位姿沿 $v$ 方向变化，点线/点面残差几乎不变。此时优化无法可靠判断这个方向该怎么动。

如果还允许正规方程在该方向上更新，少量噪声、错误对应、动态物体、deskew 误差、时间同步误差都可能被放大成错误位姿增量。

因此 LIO-SAM/LOAM 的处理策略是：

$$
\lambda_i \text{ 太小} \Rightarrow \text{不要沿 } v_i \text{ 更新}
$$

即：

$$
y_i = 0
$$

这是一种保守策略。

## 5. 为什么 $H = A^T A$

这个 $H$ 是高斯牛顿法里的 Hessian 近似，不是完整的非线性 Hessian。

原始非线性最小二乘目标为：

$$
F(x) = \frac{1}{2} \sum_i r_i(x)^2
$$

写成向量形式：

$$
F(x) = \frac{1}{2} r(x)^T r(x)
$$

Jacobian 为：

$$
J = \frac{\partial r}{\partial x}
$$

梯度为：

$$
\nabla F(x) = J^T r
$$

真实 Hessian 为：

$$
\nabla^2 F(x) = J^T J + \sum_i r_i(x) \nabla^2 r_i(x)
$$

高斯牛顿法忽略第二项：

$$
\sum_i r_i(x) \nabla^2 r_i(x)
$$

于是得到 Hessian 近似：

$$
H_{\text{GN}} = J^T J
$$

在 LIO-SAM 的代码中：

$$
A = J
$$

所以：

$$
H_{\text{GN}} = A^T A
$$

也就是说，`matAtA = matAt * matA` 不是完整非线性目标函数的精确 Hessian，而是高斯牛顿近似 Hessian。

## 6. 为什么高斯牛顿可以忽略二阶残差项

真实 Hessian：

$$
\nabla^2 F(x) = J^T J + \sum_i r_i(x) \nabla^2 r_i(x)
$$

当以下条件成立时：

- 当前估计接近最优解。
- 残差 $r_i(x)$ 已经比较小。
- 残差函数局部接近线性。

则：

$$
\sum_i r_i(x) \nabla^2 r_i(x)
$$

相对较小，可以忽略。

点云 scan-to-map 中，如果初值较好、对应关系正确、残差较小，高斯牛顿近似通常能工作得很好。

但如果初值差、对应错误、外参错、deskew 错，或者局部地图错误，则这个近似可能变差。此时正规方程求得的 $\Delta x$ 可能不可靠。

## 7. 为什么 Hessian 特征值能判断退化

退化的本质是：

> 某些位姿自由度无法被当前观测充分约束。

数学上就是存在非零方向 $v$，使得：

$$
A v \approx 0
$$

这表示沿 $v$ 方向改变位姿，所有残差的一阶变化都很小。

因为：

$$
H = A^T A
$$

所以：

$$
v^T H v = v^T A^T A v = (A v)^T (A v) = \|A v\|^2
$$

如果：

$$
A v \approx 0
$$

则：

$$
v^T H v \approx 0
$$

如果 $v$ 是 $H$ 的特征向量：

$$
H v = \lambda v
$$

且 $\|v\| = 1$，则：

$$
v^T H v = \lambda
$$

所以：

$$
\lambda = \|A v\|^2
$$

这说明 Hessian 小特征值直接对应 Jacobian 的弱响应方向。

因此，用 $A^T A$ 的特征值判断退化，本质上就是判断是否存在某些位姿方向 $v$，使得 $A v$ 很小。

## 8. 为什么不直接看 Jacobian 矩阵 $A$ 的特征值

你的直觉是对的：退化确实来自 Jacobian 在某些方向上的响应很小。

但严格说，不应该说“看 $A$ 的特征值”，而应该说“看 $A$ 的奇异值”。

原因是：

$$
A \in \mathbb{R}^{N \times 6}
$$

其中 $N$ 是有效点线/点面约束数量，通常远大于 6。

所以 $A$ 通常不是方阵。非方阵没有普通意义上的特征值。

对非方阵，应该看奇异值分解：

$$
A = U \Sigma V^T
$$

其中：

$$
\Sigma = \operatorname{diag}(\sigma_1, \sigma_2, \ldots, \sigma_6)
$$

$\sigma_i$ 是 $A$ 的奇异值。

现在看：

$$
H = A^T A
$$

代入 SVD：

$$
A^T A = (U \Sigma V^T)^T (U \Sigma V^T)
$$

$$
A^T A = V \Sigma^T U^T U \Sigma V^T
$$

由于 $U^T U = I$：

$$
A^T A = V \Sigma^T \Sigma V^T
$$

因此 $A^T A$ 的特征值为：

$$
\lambda_i = \sigma_i^2
$$

也就是说：

> 看 $A^T A$ 的特征值，等价于看 $A$ 的奇异值平方。

所以 LIO-SAM 看 Hessian 特征值，不是绕远，而是在用一个对非方阵 $A$ 更自然、更标准的方式判断退化。

## 9. “Jacobian 方向梯度小”这句话怎么更准确

你的理解中说：

> Jacobian 矩阵 $A$ 的特征值小，说明这个方向梯度小，存在退化。

更准确的表述应该是：

> 如果存在单位方向 $v$，使得 $\|A v\|$ 很小，则残差对该位姿方向的一阶变化很小，该方向弱可观或退化。

这里的 $\|A v\|$ 和 Hessian 特征值关系为：

$$
\|A v\|^2 = v^T A^T A v
$$

如果 $v$ 是 $A^T A$ 的特征向量：

$$
\|A v\|^2 = \lambda
$$

因此：

$$
\lambda \text{ 小} \Leftrightarrow \|A v\| \text{ 小}
$$

又因为：

$$
\lambda_i = \sigma_i^2
$$

所以：

$$
\lambda_i \text{ 小} \Leftrightarrow \sigma_i \text{ 小}
$$

这就是 Hessian 特征值、Jacobian 奇异值、退化方向三者之间的关系。

## 10. 为什么小特征值会导致位姿更新不可靠

正规方程为：

$$
H \Delta x = g
$$

其中：

$$
H = A^T A
$$

$$
g = A^T b
$$

对 $H$ 做特征分解：

$$
H = V^T \Lambda V
$$

若不考虑投影，则：

$$
\Delta x = H^{-1} g
$$

代入特征分解：

$$
\Delta x = V^{-1} \Lambda^{-1} V g
$$

在第 $i$ 个特征方向上，更新量会包含：

$$
\frac{1}{\lambda_i}
$$

如果：

$$
\lambda_i \approx 0
$$

则：

$$
\frac{1}{\lambda_i}
$$

会非常大。

这意味着即使 $g$ 中只有很小的噪声分量，也可能被放大成很大的位姿更新。

所以小特征值方向上的更新不是可信的。

LIO-SAM 的退化投影等价于：

$$
\lambda_i < \text{threshold} \Rightarrow \Delta x_i = 0
$$

也就是宁可不更新这个方向，也不让噪声和错误对应把位姿推飞。

## 11. 为什么阈值是 100

源码中：

```cpp
float eignThre[6] = {100, 100, 100, 100, 100, 100};
```

这来自 LOAM 系列代码的经验阈值，并不是一个严格的数学常数。

需要注意：

1. 这个 100 是 $A^T A$ 的特征值阈值，不是残差阈值。
2. 这个值依赖 Jacobian 的尺度、点云单位、特征数量、残差权重、降采样参数。
3. 如果 `coeff` 数量变化很大，$A^T A$ 的特征值尺度也会变化。
4. 因为 $A^T A$ 是所有约束累加出来的，点越多，特征值通常越大。

所以：

$$
\lambda_i < 100
$$

的含义不是“物理上小于 100 就一定不可观”，而是在 LOAM 的数值尺度下：

> 这个方向的信息量太弱，不值得信任。

## 12. 为什么阈值不是 0

理论上，真正的完全退化对应：

$$
\lambda_i = 0
$$

但工程上不能只判断是否等于 0。

原因：

1. 真实传感器有噪声。
2. 浮点计算有误差。
3. 错误对应可能给弱方向制造虚假的小约束。
4. 动态物体和局部地图污染可能让本来不可观的方向出现很小但不可靠的特征值。
5. 近退化比完全退化更常见。

如果只判断：

$$
\lambda_i = 0
$$

很多病态方向不会被检测出来。

因此工程上使用：

$$
\lambda_i < \text{threshold}
$$

来判断弱约束方向。

## 13. 为什么阈值相同都是 100

源码中 6 个方向都使用 100：

```cpp
float eignThre[6] = {100, 100, 100, 100, 100, 100};
```

这是一个简单的经验设置。

严格来说，6 个自由度单位和尺度并不完全一致：

$$
\Delta x =
[\Delta roll, \Delta pitch, \Delta yaw, \Delta t_x, \Delta t_y, \Delta t_z]^T
$$

前三维是角度弧度，后三维是米。

不同自由度的数值尺度、几何敏感度并不相同。更严格的做法可能需要：

- 对变量做尺度归一化。
- 使用不同方向的阈值。
- 使用奇异值条件数。
- 使用协方差或边缘方差。
- 使用 LM 阻尼或鲁棒核。

但 LOAM/LIO-SAM 使用固定阈值，主要是为了实时性和实现简单。

## 14. 小特征值方向置零会不会损失真实运动

会。

如果机器人真实沿弱约束方向运动，而当前点云几何无法观测该方向，LIO-SAM 的退化投影会抑制 scan-to-map 对该方向的更新。

但这是合理的保守策略。

因为在弱约束方向上，点云本身无法可靠区分：

$$
\text{真实运动}
$$

和：

$$
\text{噪声、错误对应、IMU 漂移、地图污染}
$$

此时更合理的做法是依赖其他传感器或先验，例如：

- IMU 预积分。
- GPS。
- 轮速计。
- 非完整约束。
- 回环约束。
- 静止检测和零速约束。

而不是强行相信点云 scan-to-map 的弱方向更新。

## 15. Hessian 特征值和协方差的关系

在线性高斯最小二乘中，如果残差噪声方差为 $\sigma^2$，则估计协方差近似为：

$$
\operatorname{Cov}(\Delta x) \approx \sigma^2 (A^T A)^{-1}
$$

如果：

$$
H = A^T A = V^T \Lambda V
$$

则：

$$
H^{-1} = V^{-1} \Lambda^{-1} V
$$

第 $i$ 个特征方向上的方差与：

$$
\frac{1}{\lambda_i}
$$

成正比。

因此：

$$
\lambda_i \text{ 小} \Rightarrow \text{该方向估计方差大}
$$

这也是小特征值意味着退化的另一个解释。

换句话说，Hessian 大特征值方向是“确定”的方向，小特征值方向是“不确定”的方向。

## 16. 点云场景中的直观例子

### 16.1 单一地面平面

如果只有水平地面，点面残差主要约束点到地面的距离。

这会强约束：

- 高度方向。
- roll。
- pitch。

但对：

- 平面内的 $x$ 平移。
- 平面内的 $y$ 平移。
- 某些 yaw 变化。

约束很弱。

因此 $A^T A$ 中会出现小特征值。

### 16.2 长直走廊

如果环境主要是两侧平行墙和地面，沿走廊方向平移时，点到墙面/地面的距离变化可能很小。

因此沿走廊方向的位姿变化是弱约束方向。

数学上就是存在方向 $v$：

$$
A v \approx 0
$$

对应：

$$
\lambda_i \approx 0
$$

### 16.3 局部地图被漂移污染

如果静止时不断把轻微漂移的关键帧加入局部地图，那么当前帧和局部地图可能仍然匹配得很好。

这时残差可能小，但全局坐标系已经被带偏。

如果漂移方向本身又是弱约束方向，就会出现：

$$
\text{残差小，但 odom 漂}
$$

这就是为什么不能只看残差，还要看 Hessian 特征值和条件数。

## 17. 与 `/lio_sam/mapping/scan2map_metrics` 的关系

新增诊断 topic 中：

- `data[5] degenerate` 表示源码退化检测是否触发。
- `data[16] eig_min` 是 $A^T A$ 的最小特征值。
- `data[17] eig_max` 是 $A^T A$ 的最大特征值。
- `data[18] eig_condition` 是条件数。

条件数为：

$$
\kappa = \frac{\lambda_{\max}}{\lambda_{\min}}
$$

如果：

$$
\lambda_{\min} \text{ 很小}
$$

则：

$$
\kappa \text{ 很大}
$$

表示问题病态。

静止漂移时，若观察到：

$$
\lambda_{\min} \text{ 小}
$$

$$
\kappa \text{ 大}
$$

$$
\text{degenerate} = 1
$$

说明当前点云几何无法充分约束所有自由度，scan-to-map 可能无法把 IMU 漂移可靠拉回来。

## 18. 如何更严格地评价退化

LIO-SAM 当前退化判断是 LOAM 风格的经验方法。

更严格或更现代的方法可以包括：

### 18.1 看 Jacobian 奇异值

直接对 $A$ 做 SVD：

$$
A = U \Sigma V^T
$$

看最小奇异值：

$$
\sigma_{\min}
$$

因为：

$$
\lambda_{\min}(A^T A) = \sigma_{\min}^2
$$

二者本质等价，但 SVD 数值稳定性通常更好。

### 18.2 看条件数

使用：

$$
\kappa = \frac{\lambda_{\max}}{\lambda_{\min}}
$$

或：

$$
\kappa_A = \frac{\sigma_{\max}}{\sigma_{\min}}
$$

条件数越大，问题越病态。

### 18.3 看估计协方差

近似协方差：

$$
\operatorname{Cov}(\Delta x) \approx \sigma^2 (A^T A)^{-1}
$$

如果某方向方差很大，说明该方向不可靠。

### 18.4 对变量尺度归一化

由于旋转和平移单位不同，可以构造尺度矩阵 $D$：

$$
\Delta x = D \Delta \tilde{x}
$$

对归一化变量 $\Delta \tilde{x}$ 分析 Hessian，会更容易设置统一阈值。

### 18.5 使用 LM 阻尼

标准 LM 使用：

$$
(A^T A + \lambda I)\Delta x = A^T b
$$

阻尼会把小特征值方向从：

$$
\frac{1}{\lambda_i}
$$

变为：

$$
\frac{1}{\lambda_i + \lambda}
$$

从而降低弱方向噪声放大。

## 19. 回答你的几个核心疑问

### 19.1 “为什么某些特征值低于阈值就把对应特征向量方向置零？”

因为小特征值说明该方向的曲率小、约束弱、估计方差大。沿该方向的正规方程解容易被噪声和错误对应放大。把该方向的更新分量置零，是为了避免位姿在不可观方向上被错误修正。

数学依据是：

$$
\lambda_i = \|A v_i\|^2
$$

当：

$$
\lambda_i \approx 0
$$

说明：

$$
A v_i \approx 0
$$

即残差对方向 $v_i$ 不敏感。

### 19.2 “LIO-SAM 源代码中就是这样处理的吗？”

是，但准确说是：

$$
\text{低特征值方向的位姿增量分量被置零}
$$

不是：

$$
\text{直接把 Hessian 特征值置零}
$$

源码通过：

```cpp
matV2.at<float>(i, j) = 0;
matP = matV.inv() * matV2;
matX = matP * matX2;
```

实现了这个投影。

### 19.3 “为什么低于 100 就要置零？”

100 是 LOAM/LIO-SAM 在当前数值尺度下的经验阈值，不是普适数学常数。

它表示在该实现的 Jacobian、残差权重、点云单位和特征数量尺度下，特征值低于 100 的方向被认为信息量不足。

这个阈值可以用于诊断，但不要把它理解为具有固定物理单位的绝对标准。

### 19.4 “为什么 Hessian 矩阵 $H = A^T A$？”

因为 scan-to-map 被写成非线性最小二乘问题：

$$
F(x) = \frac{1}{2}\|r(x)\|^2
$$

高斯牛顿线性化后：

$$
r(x + \Delta x) \approx r(x) + A\Delta x
$$

线性最小二乘的二阶项为：

$$
\Delta x^T A^T A \Delta x
$$

所以高斯牛顿 Hessian 近似为：

$$
H_{\text{GN}} = A^T A
$$

### 19.5 “为什么不用 Jacobian 矩阵 $A$ 的特征值？”

因为 $A$ 通常是 $N \times 6$ 的非方阵，没有普通意义上的特征值。

应该看 $A$ 的奇异值：

$$
A = U \Sigma V^T
$$

而：

$$
A^T A = V \Sigma^T \Sigma V^T
$$

所以 $A^T A$ 的特征值就是 $A$ 的奇异值平方：

$$
\lambda_i = \sigma_i^2
$$

因此看 Hessian 特征值，本质上就是看 Jacobian 奇异值。

## 20. 总结

LIO-SAM 的退化判断基于如下逻辑：

$$
H = A^T A
$$

$$
H v_i = \lambda_i v_i
$$

$$
\lambda_i = \|A v_i\|^2
$$

如果：

$$
\lambda_i \text{ 小}
$$

则：

$$
A v_i \approx 0
$$

说明残差对方向 $v_i$ 不敏感，该方向弱可观或不可观。

因此源码将该方向上的位姿更新分量置零：

$$
\Delta x_{\text{projected}} = P \Delta x
$$

这是一种防止退化方向错误更新的工程策略。

在静止漂移问题中，如果 `/lio_sam/mapping/scan2map_metrics` 显示：

$$
\text{eig\_min 小}
$$

$$
\text{eig\_condition 大}
$$

$$
\text{degenerate} = 1
$$

则说明 scan-to-map 的几何约束不足以可靠限制所有位姿自由度。此时即使 `/cloud_registered` 和 `/map_local` 看起来贴合，仍可能发生缓慢漂移。

