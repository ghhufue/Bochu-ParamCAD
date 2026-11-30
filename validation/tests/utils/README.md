# 验证用面域采样

平面和 STEP 共享 `SamplingOptions`、位置噪声及点云元数据。默认名义间距为 **0.5 mm**，对应 **4 点/mm²**。任意同面积小块的期望点数相同，总点数随采样面积增长。随机点之间的实际间距可变。用 `spacing_mm` 或 `density_points_per_mm2` 调节同一项参数。平面也支持为整例指定精确的 `count`。STEP 按密度为每个 B-Rep 面分配点数。

- `planar_sampling.py` 根据闭合外环和孔环在 XY 平面均匀取点。基本区域用解析面积或多边形面积。自定义分段曲线使用密集折线近似。一个用例中的各区域应互不重叠。
- `step_sampling.py` 调用原生验证工具采样 STEP 实体的裁剪面。点数和分布使用三角网格面积估计，点坐标和法向在原始 B-Rep 曲面上求值。默认采面内点，`--preserve-edges` 可额外补采拓扑边。
- `surface_sampling.py` 提供共享密度参数、采样种子、PLY 写出和独立高斯坐标噪声。噪声标准差为毫米，默认 0。平面验证扰动 XY，STEP 验证扰动 XYZ 并保留干净法向。

`cloud.ply` 保存干净取点，`cloud.json` 记录名义密度、实际面内点密度、面积及采样种子。启用噪声时另存 `cloud-noisy.ply` 及其元数据。STEP 的 `reference.json` 记录逐面点数、面积和所属实体，供验证使用。边界拟合用的 `points.csv` 保存送入拟合模块的那份点云的 XY 投影。

例如从 STEP 以 4 点/mm² 采样，增加 0.02 mm 的高斯位置噪声。原生验证程序可用 `--executable` 指定。默认结果目录为 `validation/results/step_sampling/runs/<timestamp>/`。

```powershell
python validation/tests/utils/step_sampling.py model.step --density 4 --sampling-seed 4500 --noise 0.02 --noise-seed 9000
```

平面用例可以使用下面的配置。省略 `sampling` 和 `noise` 时使用默认密度和干净点云。

```json
{
  "sampling": {"density_points_per_mm2": 4, "sampling_seed": 100},
  "noise": {"sigma_mm": 0.02, "seed": 9000}
}
```
