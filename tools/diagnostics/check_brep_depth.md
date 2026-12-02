# STEP 首表面与结构光逐站深度检查

从仓库根目录在独立 Python 环境中运行。依赖为 NumPy、Pillow 和 cadquery-ocp-novtk（本次使用 Windows Python 3.13 和 7.9.3.1.1）。命令读取完整采集包及解码目录，每次指定一个新的输出目录。

```powershell
python -m tools.diagnostics.check_brep_depth --decoded outputs/detector-benchmark/box-scan/decoded --step data/performance-validation/level-01/box-through-hole/model.step --step-to-capture outputs/diagnostics/box-step-to-capture.json --tolerance-mm 1 --output outputs/diagnostics/my-box-check
```

默认 STEP 已在采集世界坐标系内。上例的参考 STEP 按样件定义平移到采集坐标，矩阵文件内容为 `[[1,0,0,-30],[0,1,0,-20],[0,0,1,-10],[0,0,0,1]]`。从该采集坐标直接重建的 STEP 通常使用单位变换。迁移采集目录后可用 `--capture` 指定原始 capture.json，工具核对摘要和标定。模型需位于各站相机前方。

每站 PNG 将可比较且在容差内的像素标为绿，材料侵入自由空间为红，预测表面落后为蓝，漏面为黄，实测深度跳变为灰，未知为深灰。NPZ 保存毫米光轴深度、实测减预测的带符号差、分类和 STEP 回读时的面序号（从 1 开始，0 表示未命中）。面序号仅用于该 STEP 的本次导入。report.json 给出内核有效性、实体数、各站计数、相机中心及逐面逐站的侵入数、可比像素数和侵入深度 P95。合计为像素观测数，同一物理位置可由多站重复看到。

阈值按标定误差和站点噪声选择。示例 1 mm 只用于本次受控对照。相邻有效像素的深度差超过两倍阈值时，两侧均排除；可用 `--min-confidence` 排除低置信度像素，`--deflection-mm` 控制 STEP 网格化弦差。采集无有效返回时，该射线无法证明孔贯通。少数像素的单站超差应结合视角、深度差图及正确件噪声判断。
