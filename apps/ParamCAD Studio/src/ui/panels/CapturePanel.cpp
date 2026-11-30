#include "ui/panels/CapturePanel.h"

#include "capture/QualityEvaluation.h"
#include "core/OrbitCamera.h"

#include <QDoubleSpinBox>
#include <QComboBox>
#include <QSpinBox>
#include <QCheckBox>
#include <QScrollArea>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QSignalBlocker>
#include <QToolButton>
#include <QTreeWidget>
#include <QVBoxLayout>

CollapsibleGroupBox::CollapsibleGroupBox(const QString& title, QWidget* parent)
    : QGroupBox(parent)
{
    // The toggle carries the section name, so the frame keeps the shared border
    // while the whole title row becomes clickable.
    setTitle(QString());
    setStyleSheet(QStringLiteral("QGroupBox{margin-top:0;padding-top:4px;}"));
    auto* outer = new QVBoxLayout(this);
    outer->setContentsMargins(6, 4, 6, 6);
    outer->setSpacing(4);
    m_toggle = new QToolButton(this);
    m_toggle->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    m_toggle->setText(title);
    m_toggle->setCheckable(true);
    m_toggle->setChecked(true);
    m_toggle->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    m_toggle->setArrowType(Qt::DownArrow);
    m_toggle->setStyleSheet(QStringLiteral(
        "QToolButton{border:none;background:transparent;padding:2px;font-weight:bold;}"
        "QToolButton:checked{border:none;background:transparent;}"
        "QToolButton:hover{background:#34373d;}"));
    outer->addWidget(m_toggle);
    m_body = new QWidget(this);
    m_contentLayout = new QVBoxLayout(m_body);
    m_contentLayout->setContentsMargins(0, 0, 0, 0);
    m_contentLayout->setSpacing(6);
    outer->addWidget(m_body);
    connect(m_toggle, &QToolButton::toggled, this, [this](bool expanded) {
        m_toggle->setArrowType(expanded ? Qt::DownArrow : Qt::RightArrow);
        m_body->setVisible(expanded);
    });
}

CapturePanel::CapturePanel(QWidget* parent)
    : QWidget(parent)
{
    m_directoryLabel = new QLineEdit(this);
    m_directoryLabel->setObjectName(QStringLiteral("captureBaseDir"));
    m_directoryLabel->setReadOnly(true);

    m_browseButton = new QPushButton(tr("浏览…"), this);
    m_browseButton->setObjectName(QStringLiteral("captureBrowseButton"));

    auto* directoryRow = new QWidget(this);
    auto* directoryLayout = new QHBoxLayout(directoryRow);
    directoryLayout->setContentsMargins(0, 0, 0, 0);
    directoryLayout->setSpacing(4);
    directoryLayout->addWidget(m_directoryLabel, 1);
    directoryLayout->addWidget(m_browseButton);

    auto* outputGroup = new CollapsibleGroupBox(tr("输出"), this);
    auto* outputForm = new QFormLayout;
    outputGroup->contentLayout()->addLayout(outputForm);
    outputForm->addRow(tr("基础目录"), directoryRow);
    auto* orbitGroup = new CollapsibleGroupBox(tr("球面拍摄"), this);
    orbitGroup->setObjectName("sphericalCaptureGroup");
    auto* orbitForm = new QFormLayout;
    orbitGroup->contentLayout()->addLayout(orbitForm);
    const QStringList dimensions{tr("输出宽度"), tr("输出高度")};
    for (int i = 0; i < 2; ++i) {
        auto* spin = new QSpinBox(orbitGroup);
        m_photoSize[i] = spin;
        spin->setObjectName(i == 0 ? "capturePhotoWidth" : "capturePhotoHeight");
        spin->setRange(64, 16384);
        spin->setSingleStep(64);
        orbitForm->addRow(dimensions[i], spin);
        connect(spin, &QSpinBox::valueChanged, this, [this] {
            emit outputSizeChanged({m_photoSize[0]->value(), m_photoSize[1]->value()});
            emit coverageInputsChanged();
        });
    }

    auto* sourceGroup = new CollapsibleGroupBox(tr("拍摄对象"), this);
    auto* sourceLayout = new QVBoxLayout;
    sourceGroup->contentLayout()->addLayout(sourceLayout);
    m_stepSource = new QLineEdit(sourceGroup);
    m_stepSource->setObjectName("captureStepSource");
    m_stepSource->setReadOnly(true);
    sourceLayout->addWidget(m_stepSource);
    auto* sourceButtons = new QHBoxLayout;
    m_stepBrowse = new QPushButton(tr("选择 STEP…"), sourceGroup);
    m_stepBrowse->setObjectName("captureStepBrowseButton");
    m_useMain = new QPushButton(tr("使用主视图"), sourceGroup);
    m_useMain->setObjectName("captureMainSourceButton");
    sourceButtons->addWidget(m_stepBrowse);
    sourceButtons->addWidget(m_useMain);
    sourceLayout->addLayout(sourceButtons);
    setCaptureSource({});
    connect(m_stepBrowse, &QPushButton::clicked, this, &CapturePanel::stepSourceRequested);
    connect(m_useMain, &QPushButton::clicked, this, &CapturePanel::mainSourceRequested);

    m_distance = new QDoubleSpinBox(this);
    m_distance->setObjectName(QStringLiteral("captureDistance"));
    m_distance->setRange(0.001, 100000.0);
    m_distance->setDecimals(3);
    m_distance->setSingleStep(1.0);
    m_distance->setValue(OrbitParameters{}.distance);

    m_photoButton = new QPushButton(tr("拍摄照片"), this);
    m_photoButton->setObjectName(QStringLiteral("capturePhotoButton"));
    m_photoButton->setProperty("primary", true);

    m_orbitButton = new QPushButton(tr("拍摄球面视角"), this);
    m_orbitButton->setObjectName(QStringLiteral("captureOrbitButton"));

    // The render panel resizes the viewport image to the configured output size
    // without preserving the window's aspect ratio, so keep the user informed.
    auto* aspectHint = new QLabel(
        tr("普通照片的输出尺寸与「渲染」页同步。"), this);
    aspectHint->setWordWrap(true);
    aspectHint->setEnabled(false);

    auto* buttonRow = new QHBoxLayout();
    buttonRow->addWidget(m_photoButton);
    buttonRow->addWidget(m_orbitButton);
    orbitForm->addRow(aspectHint);
    orbitForm->addRow(buttonRow);

    m_shots = new QTreeWidget(this);
    m_shots->setObjectName(QStringLiteral("captureShotList"));
    m_shots->setColumnCount(5);
    m_shots->setHeaderLabels({tr("#"), tr("分组"), tr("图像"), tr("方位角"),
                              tr("俯仰角")});
    m_shots->setRootIsDecorated(false);
    m_shots->setUniformRowHeights(true);
    m_shots->setEditTriggers(QAbstractItemView::NoEditTriggers);
    m_shots->setSelectionMode(QAbstractItemView::SingleSelection);
    m_shots->setMinimumHeight(120);
    m_shots->header()->setSectionResizeMode(1, QHeaderView::Stretch);

    auto* shotsGroup = new CollapsibleGroupBox(tr("已拍摄"), this);
    auto* shotsLayout = new QVBoxLayout;
    shotsLayout->setContentsMargins(0, 0, 0, 0);
    shotsGroup->contentLayout()->addLayout(shotsLayout);
    shotsLayout->addWidget(m_shots);

    m_status = new QLabel(tr("就绪"), this);
    m_status->setObjectName(QStringLiteral("captureStatus"));
    m_status->setWordWrap(true);

    auto* contents = new QWidget(this);
    auto* layout = new QVBoxLayout(contents);
    layout->setContentsMargins(8, 8, 8, 8);
    layout->setSpacing(8);
    layout->addWidget(sourceGroup);
    m_mode = new QComboBox(this);
    m_mode->setObjectName("captureMode");
    m_mode->addItem(tr("球面拍摄"));
    m_mode->addItem(tr("结构光扫描"));
    auto* planForm = new QFormLayout;
    planForm->addRow(tr("拍摄模式"), m_mode);
    planForm->addRow(tr("批量拍摄距离"), m_distance);
    layout->addLayout(planForm);

    m_coverageGroup = new CollapsibleGroupBox(tr("拍摄覆盖预览"), this);
    auto* coverageButtons = new QHBoxLayout;
    m_coverageButton = new QPushButton(tr("计算覆盖"), m_coverageGroup);
    m_coverageButton->setObjectName("captureCoverageButton");
    m_clearCoverageButton = new QPushButton(tr("清除预览"), m_coverageGroup);
    m_clearCoverageButton->setObjectName("clearCaptureCoverageButton");
    coverageButtons->addWidget(m_coverageButton);
    coverageButtons->addWidget(m_clearCoverageButton);
    m_coverageStatus = new QLabel(m_coverageGroup);
    m_coverageStatus->setObjectName("captureCoverageStatus");
    m_coverageStatus->setWordWrap(true);
    m_coverageLegend = new QLabel(m_coverageGroup);
    m_coverageLegend->setWordWrap(true);
    m_coverageRamp = new QWidget(m_coverageGroup);
    m_coverageRamp->setAttribute(Qt::WA_StyledBackground);
    m_coverageRamp->setFixedHeight(6);
    m_coverageGroup->contentLayout()->addLayout(coverageButtons);
    m_coverageGroup->contentLayout()->addWidget(m_coverageStatus);
    m_coverageGroup->contentLayout()->addWidget(m_coverageLegend);
    m_coverageGroup->contentLayout()->addWidget(m_coverageRamp);
    resetCoverage();
    layout->addWidget(m_coverageGroup);
    layout->addWidget(m_status);
    layout->addWidget(outputGroup);

    m_renderGroup = new CollapsibleGroupBox(tr("渲染方式"), this);
    auto* renderForm = new QFormLayout;
    m_renderGroup->contentLayout()->addLayout(renderForm);
    m_renderer = new QComboBox(m_renderGroup);
    m_renderer->setObjectName("scanRenderer");
    m_renderer->addItem(tr("VTK · 客户端预览"), "vtk");
    m_renderer->addItem(tr("Mitsuba · 路径追踪"), "mitsuba");
    renderForm->addRow(tr("采集渲染器"), m_renderer);
    m_samples = new QSpinBox(m_renderGroup);
    m_samples->setObjectName("scanSamples");
    m_samples->setRange(1, 4096);
    m_samples->setValue(32);
    m_depth = new QSpinBox(m_renderGroup);
    m_depth->setObjectName("scanPathDepth");
    m_depth->setRange(2, 16);
    m_depth->setValue(4);
    m_ambient = new QDoubleSpinBox(m_renderGroup);
    m_ambient->setObjectName("capturePhotoAmbient");
    m_ambient->setRange(.05, 3.);
    m_ambient->setValue(.45);
    m_ambient->setSingleStep(.1);
    renderForm->addRow(tr("路径追踪采样数"), m_samples);
    renderForm->addRow(tr("最大光路深度"), m_depth);
    const auto updateRenderOptions = [this] {
        const bool tracing = m_renderer->currentData().toString() == "mitsuba";
        const std::array<QWidget*, 3> fields{m_samples, m_depth, m_ambient};
        for (auto* field : fields) field->setEnabled(tracing);
    };
    connect(m_renderer, &QComboBox::currentIndexChanged, this, updateRenderOptions);
    updateRenderOptions();
    layout->addWidget(m_renderGroup);
    layout->addWidget(orbitGroup);
    orbitForm->insertRow(2, tr("普通照片环境光"), m_ambient);
    m_structuredGroup=new CollapsibleGroupBox(tr("结构光扫描"),this);
    m_structuredGroup->setObjectName("structuredLightGroup");
    auto* scanForm=new QFormLayout;
    m_structuredGroup->contentLayout()->addLayout(scanForm);
    const QStringList labels{tr("相机宽度"),tr("相机高度"),tr("投影宽度"),tr("投影高度"),tr("扫描站数")};
    const QStringList names{"scanCameraWidth","scanCameraHeight","scanProjectorWidth","scanProjectorHeight","scanStationCount"};
    const int defaults[]{1280,960,512,512,16};
    for(int i=0;i<5;++i) {
        auto* spin=new QSpinBox(m_structuredGroup);m_scanSizes[i]=spin;spin->setObjectName(names[i]);
        spin->setRange(i==4?1:32,i==4?64:4096);spin->setValue(defaults[i]);scanForm->addRow(labels[i],spin);
    }
    m_baseline=new QDoubleSpinBox(m_structuredGroup);m_baseline->setObjectName("scanBaseline");
    m_baseline->setRange(0,10000);m_baseline->setDecimals(3);m_baseline->setSpecialValueText(tr("自动"));
    scanForm->addRow(tr("相机与投影器间距（mm）"),m_baseline);
    m_lightIntensity=new QDoubleSpinBox(m_structuredGroup);m_lightIntensity->setObjectName("scanLightIntensity");
    m_lightIntensity->setRange(.05,100);m_lightIntensity->setDecimals(2);m_lightIntensity->setSingleStep(.5);
    m_lightIntensity->setValue(2.0);
    m_lightIntensity->setToolTip(tr("参考距离处的投影光强。提高会整体变亮，过高会在高光处饱和；需要保留高动态范围时改用多曝光。"));
    scanForm->addRow(tr("投影光强"),m_lightIntensity);
    // Metallic and roughness live on the model material page: the same values
    // light the viewport preview and this capture. Only the decorative maps are
    // captured here, because they describe the part itself.
    const QStringList mapLabels{tr("材质基色贴图"),tr("金属度贴图"),tr("粗糙度贴图")};
    for(int i=0;i<3;++i) {
        auto* row=new QWidget(m_structuredGroup);auto* rowLayout=new QHBoxLayout(row);rowLayout->setContentsMargins(0,0,0,0);
        m_materialMaps[i]=new QLineEdit(row);m_materialMaps[i]->setObjectName(QString("scanMaterialMap%1").arg(i));
        m_materialMaps[i]->setPlaceholderText(tr("可选，描述材料自身"));
        auto* browse=new QPushButton(tr("选择…"),row);
        rowLayout->addWidget(m_materialMaps[i],1);rowLayout->addWidget(browse);scanForm->addRow(mapLabels[i],row);
        connect(browse,&QPushButton::clicked,this,[this,i] {
            const QString path=QFileDialog::getOpenFileName(this,tr("选择材质贴图"),{},tr("图像 (*.png *.jpg *.jpeg *.bmp *.tif *.tiff)"));
            if(!path.isEmpty())m_materialMaps[i]->setText(path);
        });
    }
    m_phase=new QCheckBox(tr("相移条纹精化"),m_structuredGroup);m_phase->setObjectName("scanPhaseShift");m_phase->setChecked(true);
    m_hdr=new QCheckBox(tr("多曝光采集"),m_structuredGroup);m_hdr->setObjectName("scanMultiExposure");
    scanForm->addRow(m_phase);scanForm->addRow(m_hdr);
    auto* scanSingle=new QPushButton(tr("当前视角结构光扫描"),m_structuredGroup);scanSingle->setObjectName("scanSingleButton");
    auto* scanMultiple=new QPushButton(tr("多站结构光扫描"),m_structuredGroup);scanMultiple->setObjectName("scanMultipleButton");
    scanForm->addRow(scanSingle);scanForm->addRow(scanMultiple);
    auto* scanHint=new QLabel(tr("金属度与粗糙度在模型属性页设置，视口预览与拍摄共用。材质贴图保持固定，编码由投影光产生。VTK 只计算直接光；Mitsuba 需完整离线运行库，最大光路深度为 2 时只含直接光照。"),m_structuredGroup);
    scanHint->setWordWrap(true);scanForm->addRow(scanHint);
    layout->addWidget(m_structuredGroup);
    m_scanCancel=new QPushButton(tr("取消拍摄"),this);m_scanCancel->setObjectName("scanCancelButton");m_scanCancel->setEnabled(false);
    layout->addWidget(m_scanCancel);
    layout->addWidget(shotsGroup, 1);
    const auto updateMode = [this, orbitGroup, shotsGroup] {
        const bool structured = mode() == Mode::StructuredLight;
        orbitGroup->setVisible(!structured);
        shotsGroup->setVisible(!structured);
        m_structuredGroup->setVisible(structured);
        if (!structured) m_scanCancel->hide();
        m_coverageButton->setToolTip(structured
            ? tr("估算多站扫描中相机可见且投影器可照到的区域。")
            : tr("估算球面拍摄计划中各视角能看到的区域。"));
    };
    connect(m_mode, &QComboBox::currentIndexChanged, this, updateMode);
    connect(m_mode, &QComboBox::currentIndexChanged, this, &CapturePanel::coverageInputsChanged);
    updateMode();
    connect(m_coverageButton, &QPushButton::clicked, this, &CapturePanel::coverageRequested);
    connect(m_clearCoverageButton, &QPushButton::clicked, this, &CapturePanel::coverageCleared);
    connect(m_distance, &QDoubleSpinBox::valueChanged, this, &CapturePanel::coverageInputsChanged);
    connect(m_renderer, &QComboBox::currentIndexChanged, this, &CapturePanel::coverageInputsChanged);
    connect(m_baseline, &QDoubleSpinBox::valueChanged, this, &CapturePanel::coverageInputsChanged);
    for (auto* spin : m_scanSizes)
        connect(spin, &QSpinBox::valueChanged, this, &CapturePanel::coverageInputsChanged);
    connect(scanSingle,&QPushButton::clicked,this,[this]{emit structuredScanRequested(false);});
    connect(scanMultiple,&QPushButton::clicked,this,[this]{emit structuredScanRequested(true);});
    connect(m_scanCancel,&QPushButton::clicked,this,&CapturePanel::structuredCancelRequested);

    connect(m_browseButton, &QPushButton::clicked, this, &CapturePanel::browseForDirectory);
    connect(m_photoButton, &QPushButton::clicked, this, &CapturePanel::capturePhotoRequested);
    connect(m_orbitButton, &QPushButton::clicked, this, [this] {
        emit captureOrbitRequested(m_distance->value());
    });
    auto* scroll=new QScrollArea(this);scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);scroll->setWidget(contents);
    auto* outer=new QVBoxLayout(this);outer->setContentsMargins(0,0,0,0);outer->addWidget(scroll);
}

QString CapturePanel::baseDirectory() const
{
    return m_baseDirectory;
}

CapturePanel::Mode CapturePanel::mode() const
{
    return m_mode->currentIndex() == 1 ? Mode::StructuredLight : Mode::Spherical;
}

double CapturePanel::distance() const
{
    return m_distance->value();
}

void CapturePanel::setBaseDirectory(const QString& directory)
{
    if (directory.isEmpty() || directory == m_baseDirectory) {
        return;
    }
    m_baseDirectory = directory;
    updateDirectoryLabel();
}

void CapturePanel::setDefaultDistance(double distance)
{
    m_distance->setValue(distance > 0.0 ? distance : OrbitParameters{}.distance);
}

void CapturePanel::setShots(const std::vector<CaptureShot>& shots)
{
    m_shots->clear();
    for (const CaptureShot& shot : shots) {
        auto* item = new QTreeWidgetItem(m_shots);
        item->setText(0, QString::number(shot.index));
        item->setText(1, shot.groupName);
        item->setText(2, shot.imageName);
        item->setText(3, QString::number(shot.azimuthDeg, 'f', 1));
        item->setText(4, QString::number(shot.elevationDeg, 'f', 1));
    }
    m_shots->resizeColumnToContents(0);
    m_shots->resizeColumnToContents(2);
    m_shots->resizeColumnToContents(3);
    m_shots->resizeColumnToContents(4);
}

void CapturePanel::setStatusText(const QString& text)
{
    m_status->setText(text);
}

void CapturePanel::setBusy(bool busy)
{
    m_photoButton->setEnabled(!busy);
    m_orbitButton->setEnabled(!busy);
    m_browseButton->setEnabled(!busy);
    m_distance->setEnabled(!busy);
    m_mode->setEnabled(!busy);
    m_coverageGroup->setEnabled(!busy);
    m_ambient->setEnabled(!busy && m_renderer->currentData().toString() == "mitsuba");
    m_structuredGroup->setEnabled(!busy);
    m_renderGroup->setEnabled(!busy);
    m_stepBrowse->setEnabled(!busy);
    m_useMain->setEnabled(!busy && !m_stepSource->toolTip().isEmpty());
    for (auto* spin : m_photoSize) spin->setEnabled(!busy);
}

void CapturePanel::setStructuredBusy(bool busy)
{
    setBusy(busy);
    m_scanCancel->setEnabled(busy);
    m_scanCancel->setVisible(busy);
}

void CapturePanel::setCaptureSource(const QString& path)
{
    m_stepSource->setText(path.isEmpty() ? tr("主视图") : QFileInfo(path).fileName());
    m_stepSource->setToolTip(path);
    m_useMain->setEnabled(!path.isEmpty() && m_stepBrowse->isEnabled());
}

void CapturePanel::setOutputSize(QSize size)
{
    const QSize previous(m_photoSize[0]->value(), m_photoSize[1]->value());
    const QSignalBlocker width(m_photoSize[0]), height(m_photoSize[1]);
    m_photoSize[0]->setValue(size.width());
    m_photoSize[1]->setValue(size.height());
    if (size != previous && mode() == Mode::Spherical) emit coverageInputsChanged();
}

void CapturePanel::setCoveragePending()
{
    resetCoverage(tr("正在估算模型表面的拍摄覆盖…"));
    m_coverageButton->setEnabled(false);
    m_clearCoverageButton->setEnabled(true);
}

void CapturePanel::setCoverageResult(double uncoveredFraction, int stationCount)
{
    const auto summary = tr("已检查 %1 个视角。").arg(stationCount);
    QString area = tr("所有采样区域均有覆盖。");
    if (uncoveredFraction >= 0.0001)
        area = tr("约 %1% 的表面为零覆盖（红色）。").arg(QString::number(uncoveredFraction * 100, 'f', 2));
    else if (uncoveredFraction > 0)
        area = tr("零覆盖区域（红色）不足表面积的 0.01%。");
    m_coverageStatus->setText(summary + " " + area);
    m_coverageStatus->show();
    m_coverageLegend->setText(tr("<span style='color:%1'>0 次</span>　"
                                 "<span style='color:%2'>1 次</span>")
        .arg(capture::coverageColor(0, stationCount).name(), capture::coverageColor(1, stationCount).name()));
    if (stationCount > 1) {
        m_coverageLegend->setText(m_coverageLegend->text() + tr("　→　<span style='color:%1'>%2 次</span>")
            .arg(capture::coverageColor(stationCount, stationCount).name()).arg(stationCount));
        m_coverageRamp->setStyleSheet(QStringLiteral(
            "background: qlineargradient(x1:0, y1:0, x2:1, y2:0, stop:0 %1, stop:0.5 %2, stop:1 %3);")
            .arg(capture::coverageColor(1, stationCount).name(),
                 capture::coverageColor(2, 3).name(),
                 capture::coverageColor(stationCount, stationCount).name()));
    }
    m_coverageLegend->show();
    m_coverageRamp->setVisible(stationCount > 1);
    m_coverageButton->setEnabled(true);
    m_clearCoverageButton->setEnabled(true);
}

void CapturePanel::resetCoverage(const QString& message)
{
    m_coverageStatus->setText(message);
    m_coverageStatus->setVisible(!message.isEmpty());
    m_coverageLegend->hide();
    m_coverageRamp->hide();
    m_coverageButton->setEnabled(true);
    m_clearCoverageButton->setEnabled(false);
}

double CapturePanel::photoAmbient() const { return m_ambient->value(); }

capture::ScanOptions CapturePanel::structuredOptions() const {
    capture::ScanOptions result;
    result.renderBackend=m_renderer->currentData().toString();result.samplesPerPixel=m_samples->value();
    result.maxPathDepth=m_depth->value();
    result.cameraWidth=m_scanSizes[0]->value();result.cameraHeight=m_scanSizes[1]->value();
    result.projectorWidth=m_scanSizes[2]->value();result.projectorHeight=m_scanSizes[3]->value();
    result.stationCount=m_scanSizes[4]->value();result.distance=m_distance->value();
    result.baseline=m_baseline->value();result.lightIntensity=m_lightIntensity->value();
    result.phaseShift=m_phase->isChecked();
    result.multiExposure=m_hdr->isChecked();
    result.material.baseColorMap=m_materialMaps[0]->text().trimmed();
    result.material.metallicMap=m_materialMaps[1]->text().trimmed();
    result.material.roughnessMap=m_materialMaps[2]->text().trimmed();
    return result;
}

void CapturePanel::setStructuredOptions(const capture::ScanOptions& options) {
    m_renderer->setCurrentIndex(m_renderer->findData(options.renderBackend));
    m_samples->setValue(options.samplesPerPixel);m_depth->setValue(options.maxPathDepth);
    const int sizes[]{options.cameraWidth,options.cameraHeight,options.projectorWidth,options.projectorHeight,options.stationCount};
    for(int i=0;i<5;++i)m_scanSizes[i]->setValue(sizes[i]);
    m_baseline->setValue(options.baseline);m_lightIntensity->setValue(options.lightIntensity);
    m_phase->setChecked(options.phaseShift);
    m_hdr->setChecked(options.multiExposure);
    m_materialMaps[0]->setText(options.material.baseColorMap);m_materialMaps[1]->setText(options.material.metallicMap);
    m_materialMaps[2]->setText(options.material.roughnessMap);
    if(options.distance>0)m_distance->setValue(options.distance);
}

void CapturePanel::browseForDirectory()
{
    const QString directory = QFileDialog::getExistingDirectory(
        this, tr("拍摄输出目录"), m_baseDirectory);
    if (directory.isEmpty()) {
        return;
    }
    m_baseDirectory = directory;
    updateDirectoryLabel();
    emit baseDirectoryChanged(directory);
}

void CapturePanel::updateDirectoryLabel()
{
    m_directoryLabel->setText(m_baseDirectory);
    m_directoryLabel->setToolTip(m_baseDirectory);
}
