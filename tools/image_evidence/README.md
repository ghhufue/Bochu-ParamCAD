# 多视角图像证据检测器评测

独立 Python 模块。检测器和 Studio 通过固定的 JSON 请求与响应交换证据。同一条检测命令可以更换后端。客户端的点云拟合、投影与遮挡计算无需参与检测器推理。

## 固定的 v1 输入输出

| 输入 | 约定 |
| --- | --- |
| `image` | 原图路径。不应用 EXIF 旋转。 |
| `camera` | `width`、`height`、零斜切 `K`、右手系 `camera_to_world`。相机 X 向右、Y 向下、Z 向前。像素中心为 `(列+0.5, 行+0.5)`。可选 `distortion` 为 `[k1,k2,p1,p2]`。 |
| `roi_xywh`、`inside_seeds` | 可选的原图坐标矩形与面内提示。评测不提供提示。ROI 只裁剪输出。 |
| `depth` | 可选的实测深度，必须与原图对齐。`camera_z`、`mm`、浮点 32 位 `H×W` NPY。缺测写 NaN。使用深度和世界坐标计算时，相机位移同样使用毫米。 |

输入标识为 `paramcad.image-evidence.request`，版本为 1。路径相对于请求 JSON。RGB 后端只读取照片和标定。DSINE 要求照片已去畸变并提供相应的内参。

响应标识为 `paramcad.image-evidence.response`，版本为 1。所有空间输出对应原图尺寸。边段是可开口的像素中心坐标序列，同时提供同类别的二值 PNG。面片掩码是 0/255 PNG。法线是相机坐标下朝向相机的单位向量，使用 `H×W×3` float32 NPY，零向量表示无估计。检测器可输出其中任意一项，未校准的置信度写 `null`。图像检测证据可通过这些字段映射到 Studio 的 `ImageEvidenceDetector`。使用深度的后端通过可选深度字段取得同视角实测输入。

## 复跑

在仓库根目录运行，使用现有 NumPy、OpenCV 环境，或在独立 Python 环境安装本目录的 `requirements.txt`。

```powershell
$client = "apps/ParamCAD Studio/build/msvc-debug/Release/ParamCAD Studio.exe"
$run = "outputs/image-evidence-replay"
python -m tools.image_evidence capture --client $client --output $run
python -m tools.image_evidence dataset --captures $run --output "$run/dataset"
python -m tools.image_evidence benchmark --dataset "$run/dataset/dataset.json" --detector opencv-rgb --output "$run/canny" --keep-examples
python -m tools.image_evidence benchmark --dataset "$run/dataset/dataset.json" --detector opencv-rgbd --output "$run/depth" --keep-examples
python -m tools.image_evidence detect --detector opencv-rgb --request "$run/dataset/u-channel/rgb/shot_008/request.json" --output "$run/single-view"
python -m unittest tools.image_evidence.test_image_evidence
```

学习模型在各自的进程中运行，需要本地上游代码和权重。用 `--model-root` 传源码文件夹，用 `--checkpoint` 传完整权重文件。适配器使用 `torch.load(weights_only=True)`。源码、权重与数据放在本地生成目录，随各上游授权管理。

- DSINE 使用 [官方代码](https://github.com/baegwangbin/DSINE/tree/ef0c2afa32b4dd19cb8ca4567c652802cd92591c) 的 `exp001_cvpr2024` 配置和 [上游 Hub 指定的权重](https://huggingface.co/camenduru/DSINE/blob/main/dsine.pt)。本次 SHA-256 为 `629472c66ea9ec83bab6ba7c957ad7d983bb9c91063a54ad74ff5b8229cbf22f`。这个修订需要 CUDA 和 `geffnet`。[许可证](https://github.com/baegwangbin/DSINE/blob/ef0c2afa32b4dd19cb8ca4567c652802cd92591c/LICENSE) 限制商业使用。
- RINDNet 使用 [官方代码](https://github.com/MengyangPu/RINDNet/tree/164b0c47d894027f964802057b42d095834883b4) 的 `modeling/rindnet.py` 和 [官方权重目录](https://drive.google.com/drive/folders/1pAgUXxJczZ4wG3M56eeuiYAjuSXTpqNf) 中 `rindnet/epoch_70_checkpoint.pth.tar`。本次 SHA-256 为 `2d1eb1bdabed45b941f25cdad050e2d0b2ed7e5227258053397057c1fe5ee4b8`。在 Windows 上可将 `HEAD:modeling` 单独用 `git archive` 导出，再解压到工作根目录的 `modeling` 子目录。整个上游仓库包含 Windows 不支持的文件名。各个输出头保留自己的边缘类别，评测使用深度和法线不连续两类。
- PiDiNet 使用 [官方代码与仓库权重](https://github.com/hellozhuo/pidinet/tree/d21aa881ed9c628571636fad39acfe1fad517ebd) 中的 `trained_models/table5_pidinet.pth`，模型配置为 `carv4`，启用 `sa` 和 `dil`。本次 SHA-256 为 `80860ac267258b5f27486e0ef152a211d0b08120f62aeb185a050acc30da486c`。仓库的许可证文件注明商业使用应先联系作者。

## 数据集与评分

使用 Studio 默认无贴图拍摄和 VTK 结构光拍摄，对箱体通孔、U 型槽阶梯盲孔和圆柱各采 13 张普通照片、6 个结构光站。总计 39 张普通照片、18 张同视角白场图和实测深度，尺寸为 640×480。软件仿真覆盖了折边、圆形开口、切线剪影和自遮挡。

标注来自同一 STEP 在各相机位姿下的独立三角面深度缓冲。模型看不到参考深度、法线、边界或平面掩码。按照片计算 2 像素容差的边界 F1，再对照片求均值。内部边界指标排除贴近外剪影的区域。对照图中橙色为参考，绿色为检测结果。

结构光深度单独计分。测量覆盖率是参考可见物体像素里有有效深度的比例。融合重叠率是在有效深度像素中，融合点云重投影在 3×3 像素邻域及 0.8 mm 相机深度公差内能找到相符点的比例。平面 IoU 分别在有实测深度的像素上和整幅可见参考面上计算。每个参考平面取与最佳候选区的 IoU，再按照片求均值。

## 本次结果

Studio 0.3.58 Release 拍摄，PyTorch 2.9.1 CUDA 13.0、RTX 5070 推理。全边界 F1 同时包括外轮廓和内部边界。表中普通照片和白场照片均只输入图像与标定。Canny 阈值为 12/30，PiDiNet 和 RINDNet 的筛选概率为 0.40，DSINE 用 20° 法线突变提取候选边。没有针对这些零件训练或拟合阈值。

| 检测器 | 普通照片全边界 F1 | 普通照片内部 F1 | 普通照片中位耗时 | 白场照片全边界 F1 | 白场照片内部 F1 |
| --- | ---: | ---: | ---: | ---: | ---: |
| OpenCV Canny | 0.983 | 0.795 | 3.7 ms | 0.574 | 0.635 |
| PiDiNet | 0.974 | 0.776 | 25.7 ms | 0.791 | 0.647 |
| DSINE 法线突变 | 0.570 | 0.437 | 136.9 ms | 0.765 | 0.602 |
| RINDNet 深度与法线边 | 0.364 | 0.612 | 75.1 ms | 0.164 | 0.175 |

当前建议普通照片优先用 OpenCV Canny。PiDiNet 在箱体通孔普通照片的内部边界 F1 为 0.951，也在白场照片上取得最高总分。RINDNet 在圆柱普通照片的内部边界 F1 为 0.981，在普通照片全集的内部边界精度为 0.934、召回率为 0.520，可作为高精度边缘备选。DSINE 同时提供法线先验。三种学习模型保留为本地可选适配器。上述排名以无贴图仿真照为范围，实际材质与真实光照需要独立验证。

OpenCV RGBD 直接对单视角实测深度执行平面分割。已有有效深度处的平均平面 IoU 为 0.863，整幅面片为 0.057。可见物体平均只有 15.2% 像素完成解码，其中 71.9% 的有效深度像素能用融合点云重投影找到相符点。此后端适合提供单视角遮挡和局部平面支持。解码深度与它参与生成的融合点云具有共同观测来源，联合评分时应保留该来源。普通照片的边缘响应仍可给缺测区域提供额外线索。

本轮数据与逐图分数落在本地 `outputs/detector-benchmark`，`comparison.json` 汇总各零件和各输入条件下的结果。
