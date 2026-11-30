# 平面点云边界提取与工程轮廓验证

每个用例定义一个或多个闭合平面面域，可以包含孔。Python 根据固定随机种子，在面域内部取点，生成模拟的单面点云。核心 `contour_fitting::fitContours` 从无序二维散点提取外环和孔环，随后 `parameterizeContours` 的工程模式使用这些环拟合线段、圆弧或整圆。已知轮廓供采样和对比使用。

## 运行

在仓库根目录运行。需要 Python 3.10+、NumPy、Matplotlib，以及支持构建核心模块的 CMake、C++ 工具链和 CGAL。

```powershell
python validation/tests/boundary_fitting/run.py
python validation/tests/boundary_fitting/run.py --case plate_with_holes --case concave_slot
```

入口每次执行 CMake 配置和 `cmake --build --target fit_contour`，并读取该构建生成的目标路径。默认构建目录为 `artifacts/validation/boundary_fitting/build`。可用 `--build-dir`、`--config` 选择构建位置和配置。首次配置 Windows 构建可复用已有 Studio 构建记录的工具链，也支持环境变量 `VCPKG_ROOT`。手动指定 CGAL 可用 `--cmake-arg=-DCGAL_DIR=<path>`。

入口、独立数据构建脚本和重绘脚本默认将结果写入 `validation/results/boundary_fitting/runs/<timestamp>/`。也可通过 `--output` 指定目录。整批运行时，如果区域或孔环数量不符、超出用例误差上限，或提取和工程拟合的状态偏离预期，脚本仍保存实际结果和汇总，并返回非零退出码。

## 构建数据

在 Studio 中选择 **Tools → Tests and Validation → Build Boundary Fitting Dataset**，在右侧面板勾选要生成的用例，再点击 **Run**。默认勾选全部 8 个用例。每次成功生成后，`dataset/generated/` 会被整批替换。每个用例的点云文件和真值都位于同名子目录。

面板默认按 4 点/mm² 在各面域内均匀采样，点数按扣除孔洞后的面积计算。将 **Point density** 调到最小值 **Case preset**（0）可复现各用例原来的采样配置，包括固定点数。面板也可设置采样种子、XY 高斯噪声的标准差和种子，以及真值轮廓的采样步长。命令行可重复传入 `--case` 选择多个用例，使用 `--replace-generated --density 4` 可按面板的默认密度构建。

`dataset/cases.json` 定义已知面域、采样参数、提取参数和验收阈值。采样实现在 [共享验证工具](../utils/README.md) 中。默认密度为 4 点/mm²，可通过 `sampling.spacing_mm` 或 `sampling.density_points_per_mm2` 调整。现有用例保留精确点数 `sampling.count` 和旧种子键 `sampling.seed`。新用例可用 `sampling.sampling_seed`。可选 `noise.sigma_mm` 和 `noise.seed` 为 XY 位置加高斯噪声。

曲线支持 `polygon`、`ellipse`、`rounded_rectangle` 和由 `line`、`arc` 组成的 `segments`。`line` 使用 `start` 和 `end`。`arc` 使用 `center`、`radii`、`start_deg`、`sweep_deg`，可选 `rotation_deg`。多边形、椭圆和圆角矩形使用各自的区域判定。自定义分段曲线使用密集折线近似，并在采样时避开近似边界附近的窄带。

八个用例覆盖稠密和稀疏矩形、内凹槽、圆孔与矩形孔、圆角板、旋转椭圆、分离区域，以及提取半径过小的情况。可通过 `--spec` 传入自己的面域 JSON，或只生成数据。

```powershell
python validation/tests/boundary_fitting/dataset/build.py --output artifacts/boundary_samples
```

## 输入和输出

| 文件 | 含义 |
| --- | --- |
| `points.csv` | 核心输入。列为 `x,y`，单位毫米。随机点取自面域内部，孔洞留空。启用位置噪声后保存观测点，干净输入另存 `points-clean.csv`。 |
| `cloud.ply` / `cloud.json` | 干净点云，嵌入 `z=0` 平面。JSON 记录单位、面积与密度。启用噪声时另存 `cloud-noisy.ply` 及其元数据。 |
| `truth.json` | 面域解析定义、区域和孔的参考轮廓。曲线参考采样间距默认为 0.06 mm。 |
| `contours.json` | 原生提取结果。含实际 Alpha 半径、简化容差、去重后的点数。每个区域有 `outer` 和 `holes`，各环以隐式闭合的顶点序列表示。 |
| `engineering.json` | 工程轮廓及拟合状态，包含所用参数及直线、圆弧和整圆计数所需字段。每个环用整圆或带逐边圆弧数据的多段线表示。圆弧角度为弧度。 |
| `comparison.png` | 每个用例输出一张图。上排按相同坐标范围和比例单独展示真值、提取轮廓和工程轮廓，下排展示面内点云与三种轮廓的叠图，以及两种轮廓相对真值的双向采样距离分布。空结果会在对应面板显示状态。 |
| `metrics.json` | 分别统计提取轮廓、工程轮廓与真值之间的双向最大、P95、RMS 距离。距离通过密集采样点到另一侧折线线段计算。工程结果同时保留核心模块相对提取轮廓计算的原始偏差。 |
| `summary.md` / `summary.json` | 整批用例结果和实际执行的二进制路径、构建配置及 SHA-256。 |

`extraction.alpha_radius` 为 0 时由核心从散点估计。省略 `extraction.simplification_tolerance` 使用核心默认容差，显式设为 0 则保留提取出的边界顶点。

用例可用 `engineering` 配置 `spacing`、`tolerance`、`line_tolerance`、`circle_tolerance` 和 `maximum_edges`。默认间距来自提取轮廓各相邻顶点距离的中位数。默认拟合容差、最大直线容差和圆容差分别为间距的 1、3、1.25 倍，默认每个轮廓的边数上限为 256。可为工程轮廓单独设置 `engineering.max_truth_deviation`。

入口调用现有核心的独立 CLI。工程模式会同时写出两份结果，返回码 0 表示两阶段成功，2 表示第一阶段未提取出闭环，3 表示已提取边界但工程拟合未成功，1 表示参数或读写错误。可使用 `auto` 在参数列表中保留对应位置的默认值。

```text
fit_contour --engineering points.csv contours.json engineering.json [alpha] [simplification] [spacing] [tolerance] [line_tolerance] [circle_tolerance] [max_edges]
fit_contour points.csv contours.json [alpha_radius] [simplification_tolerance]
```

已有输入点云、真值和轮廓输出时，可以重绘整张对比图。有 `engineering.json` 的用例会绘制实际工程轮廓。

```powershell
python validation/tests/boundary_fitting/visualization/compare.py <case-directory> --output <plot-directory>
```
