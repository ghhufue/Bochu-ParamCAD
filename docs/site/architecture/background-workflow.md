# 后台任务与结果提交

本页描述闭合 B-Rep 与参数化 CAD 的后台任务，包括输入快照、取消、结果修订校验和提交。

## 生产入口与分支

Studio 的重建与投影调试入口定义在 `apps/ParamCAD Studio/src/app/MainWindow.cpp`。

| 入口 | 参数 | 用途 |
| --- | --- | --- |
| 工具 → 生成闭合 B-Rep | `BrepClosureOptions` | 构建并检查单个无历史实体，可使用会话中确认的轮廓 |
| 工具 → 生成参数化 CAD | `reconstructGuidedSolid` | 从实体推断或模板识别生成可编辑特征 |
| 调试 → 在导入的点云上拟合投影… | `startProjection` | 直接对单件点云运行投影拟合，结果进入投影调试页 |

启动前的检查顺序是固定的（`apps/ParamCAD Studio/src/app/PointCloudWorkspaceController.cpp`）：

1. 已有后台任务、分析线程或正在启动时直接返回；
2. 源路径为空（未载入点云）时给出提示，不创建任务；
3. 若当前重建包含手动修改过的重建特征，先询问是否允许替换，拒绝则退出；
4. 取当前工作点云；工作点为空时提示并返回；
5. 尺度未知时要求用户确认“1 个源单位 = 1 毫米”，取消则退出；
6. 尺度确认会打开嵌套事件循环，返回后重新比对点云、模型与视口实体修订，防止期间发生导入或编辑。

闭合路线向任务传入 `BrepClosureOptions`，根据已验证曲面及确认轮廓构建实体。参数化路线按模板约束选择候选来源。空模板分支导出 `SurfaceScene` 并运行实体推断，有模板时先拟合并固定模板，再识别剩余材料。人工关系随快照传入。

离线 CLI 的 `--legacy-assembly` 向 `runCadWork` 传入 `legacyAssembly = true`，由 `reconstructAssembly()` 执行装配分组和闭合。

`CadReconstructionTask` 把点云、单位、容差、共享分析、人工关系及所选路线的参数打包为 `CadWork`。`start()` 只在对象未运行时接受请求，随后在独立 `QThread` 中运行 `runCadWork`。工作线程读取快照，生成 `CadReconstructionResult`。

线程与信号的关键约定：

- `stageChanged` 报告预处理、模板拟合、识别、分离部件、投影与取消阶段；
- `finished` 在任务对象所属线程发出，发出期间 `isRunning()` 仍为 `true`，因此结果处理不会被新任务插入；
- 工作线程的异常统一转为 `Failed`，异常文本写入 `result.error`；
- 析构时先置取消标志、断开信号并 `wait()`，避免线程仍在运行时销毁对象。

取消以共享的 `std::atomic_bool` 作为判定依据；析构时还会调用 `requestInterruption()` 帮助线程尽快退出。

- `cancel()` 仅在运行中且标志尚未置位时动作，并把阶段切换为 `Cancelling`；
- `isCancellationRequested()` 同时要求任务仍在运行且标志已置位；
- 取消检查发生在阶段边界：取快照后、预处理后、识别后、装配后；已经进入的 CGAL、OCCT 或装配计算不会中途强制打断；
- 若计算已完成但结果尚未投递，取消仍然获胜，结果被改写为 `Cancelled`。

阶段回调本身也带一致性检查：只有任务仍在运行、取消标志仍是同一个对象且未被置位时，阶段变更才会被转发。

## 实时预览通道

参数化实体推断在计算过程中通过回调上报面片和候选试建，闭合重建还提供切分、分类与闭合阶段的检查数据。

- `SurfaceAnalysisProgress` 在支撑验证的 `Enforce` 模式中逐片上报已接受的面片；`Report` 模式在分析完成后统一上报；
- `GuidedRecognitionProgress::solid` 接收候选试建得到的临时 `TopoDS_Shape`；空形状表示撤回上一个预览；
- 工作线程把预览写入互斥保护的待发送缓冲，主线程用 50 ms 定时器批量投递 `previewChanged`，任务结束时再补一次；
- 工作区在应用预览前再次比对点云、模型与视口实体修订；不一致、取消、任务结束或点云重新同步都会清除预览；
- 预览网格或形状构造失败被视为可选显示失败，不影响识别与评分结果；
- 预览不修改点云文档、模型修订或特征历史。legacy 装配路径不发送实时预览。

## 结果交接与修订校验

结果回到工作区线程后进入 `onCadReconstructionFinished`。投影调试结果先分流到投影调试页，只更新预览与诊断，不修改 CAD。

其余结果按以下顺序处理：

1. 比对点云修订、模型修订与视口实体修订；任一变化则丢弃整轮结果并提示重新重建，模型保持原状；
2. 通过修订校验且带点云指纹的分析才缓存为下一次可复用的表面分析；
3. 取消时只报告“模型保持原状”；
4. 预处理完成时把点数、降采样移除数、离群移除数与法向统计写入日志；
5. 有 legacy 装配结果时先把部件候选写回点云集合、更新闭合与开放边界显示并记录数量，即使最终结果是 `Unsupported`；
6. 闭合结果先发布可用的检查信息。成功时提交通过质检的 B-Rep，失败时保留现有 CAD；参数化结果在成功时提交候选。

参数化提交由 `ModelingController::commitReconstructedCompound` 完成。成功后记录撤销历史并发出 `modelRebuilt`，工作区重新三角化。闭合路线在提交时用通过质检的无历史实体替换当前模型。有特征历史时，启动前会提示确认替换。

模板拟合结果以派生数据方式回填到点云选区，不额外写入撤销步骤；随后重新推断关系，保证界面关系仍指向原始点。最终日志与状态栏按长方体、棱柱、通孔、覆盖率、曲面实体和有限壳体统计。若本轮不是装配结果且未归属点数达到门槛，会再触发一次表面分析。

## 部分结果与失败处理

`CadReconstructionResult::Outcome` 取值为 `Success`、`PreprocessingFailed`、`Unsupported`、`Failed`、`Cancelled`。分支由 `Branch` 单独记录，闭合重建为 `ClosedBrep`。

装配结果能否提交取决于是否产生了通过验证的候选：

| 场景 | 结果 | 模型状态 | 点云与界面 |
| --- | --- | --- | --- |
| 预处理失败 | `PreprocessingFailed` | 不变 | 记录错误，不生成候选 |
| 闭合 B-Rep 失败 | `Unsupported`，`branch = ClosedBrep` | 不变 | 有检查数据时可查看切分、轮廓及失败阶段 |
| 实体推断失败 | `Unsupported`，`branch = Conventional` | 不变 | 可显示失败选区；有检测面片时保留并显示面片；不进入装配 |
| legacy 装配只建立分组、没有闭合实体 | `Unsupported` | 不变 | 显示部件分组、边界与开放状态 |
| legacy 装配部分成功 | `Success`，`partialAssembly = true` | 提交通过验证的实体 | 保留开放部件与诊断 |
| legacy 装配调用失败 | `Unsupported` | 不变 | 不保留旧候选，因为没有先运行实体推断 |
| 投影未通过 | 独立入口为 `Unsupported`；legacy 装配回退中该部件保持开放 | 不变 | 调试页保留拒绝原因与质量诊断 |
| 建模补丁失败 | `Success` 但提交失败 | 整体回滚 | 弹窗显示建模错误 |
| 计算期间点云或模型被修改 | 结果丢弃 | 不变 | 提示重新重建 |
| 用户取消 | `Cancelled` | 不变 | 在阶段边界停止 |
| 未捕获异常 | `Failed` | 不变 | 记录异常文本 |

`partialAssembly` 用于标记参数化或 legacy 装配结果的未解释观测。legacy 装配还考虑未闭合部件和 `closed_circular_slab_inferred_contact` 等推断接触状态。

参数化候选必须经 `ModelingCore::apply` 才能写入特征历史。取消请求在计算到达取消检查点时生效。
