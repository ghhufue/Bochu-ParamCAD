#include "app/FacePhotoDialog.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QHBoxLayout>
#include <QImageReader>
#include <QLabel>
#include <QPainter>
#include <QVBoxLayout>

#include <utility>

namespace {

using multiview::FacePhotoView;
using multiview::Visibility;

QColor stateColor(Visibility state)
{
    switch (state) {
    case Visibility::Visible: return QColor(56, 224, 151);
    case Visibility::Occluded: return QColor(255, 112, 112);
    case Visibility::Unknown: return QColor(255, 211, 75);
    default: return Qt::transparent;
    }
}

const QColor detectedColor(58, 229, 255);

class PhotoCanvas final : public QWidget
{
public:
    explicit PhotoCanvas(QWidget* parent) : QWidget(parent)
    {
        setObjectName(QStringLiteral("facePhotoCanvas"));
        setMinimumSize(360, 240);
    }

    bool setView(const FacePhotoView* view)
    {
        m_view = view;
        auto reader = QImageReader(view->photo.path);
        // Calibration refers to the original raster (no EXIF rotation).
        m_image = reader.read();
        if (m_image.size() != view->photo.camera.imageSize) m_image = {};
        m_mask = view->states;
        QList<QRgb> colors;
        for (auto state : {Visibility::Outside, Visibility::Visible, Visibility::Occluded, Visibility::Unknown}) {
            auto color = stateColor(state);
            if (state != Visibility::Outside) color.setAlpha(46);
            colors.push_back(color.rgba());
        }
        m_mask.setColorTable(colors);
        update();
        return !m_image.isNull();
    }

    void setOverlay(bool show) { m_overlay = show; update(); }
    void setDetected(bool show) { m_detected = show; update(); }

protected:
    void paintEvent(QPaintEvent*) override
    {
        QPainter painter(this);
        painter.fillRect(rect(), palette().brush(QPalette::Dark));
        if (m_image.isNull()) return;

        const auto displaySize = m_image.size().scaled(size(), Qt::KeepAspectRatio);
        const QRect display(QPoint((width() - displaySize.width())/2, (height() - displaySize.height())/2),
                            displaySize);
        painter.setRenderHint(QPainter::SmoothPixmapTransform);
        painter.drawImage(display, m_image);
        painter.setClipRect(display);
        painter.setRenderHint(QPainter::SmoothPixmapTransform, false);
        if (m_overlay) painter.drawImage(display, m_mask);
        painter.translate(display.topLeft());
        painter.scale(double(display.width())/m_image.width(), double(display.height())/m_image.height());
        painter.setRenderHint(QPainter::Antialiasing);

        if (m_overlay) {
            for (const auto& run : m_view->edges) {
                if (run.state == Visibility::Outside || run.pixels.size() < 2) continue;
                QPen pen(stateColor(run.state), 2);
                pen.setCosmetic(true);
                if (run.state != Visibility::Visible) pen.setStyle(Qt::DashLine);
                painter.setPen(pen);
                painter.drawPolyline(run.pixels.data(), int(run.pixels.size()));
            }
        }
        if (m_detected && !m_view->detectedEdgePixels.empty()) {
            QPen pen(detectedColor, 2.5);
            pen.setCosmetic(true);
            painter.setPen(pen);
            painter.drawPoints(m_view->detectedEdgePixels.data(), int(m_view->detectedEdgePixels.size()));
        }
    }

private:
    const FacePhotoView* m_view = nullptr;
    bool m_overlay = true;
    bool m_detected = true;
    QImage m_image, m_mask;
};

QLabel* legend(const QString& text, QColor color, QWidget* parent)
{
    auto* label = new QLabel(parent);
    label->setText(QStringLiteral("<span style='color:%1'>●</span> %2")
        .arg(color.name(), text.toHtmlEscaped()));
    return label;
}

} // namespace

FacePhotoDialog::FacePhotoDialog(const QString& faceName, std::vector<multiview::FacePhotoView> views,
                                 QWidget* parent)
    : QDialog(parent)
{
    setAttribute(Qt::WA_DeleteOnClose);
    setObjectName(QStringLiteral("facePhotoVisibilityDialog"));
    setWindowTitle(tr("照片中的面片 · %1").arg(faceName));
    auto* layout = new QVBoxLayout(this);
    auto* actions = new QHBoxLayout;
    auto* selector = new QComboBox(this);
    selector->setObjectName(QStringLiteral("facePhotoViewSelector"));
    selector->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    selector->setMinimumContentsLength(28);
    for (const auto& view : views) {
        const auto visible = view.sampleCounts[std::size_t(Visibility::Visible)];
        const auto occluded = view.sampleCounts[std::size_t(Visibility::Occluded)];
        const auto unknown = view.sampleCounts[std::size_t(Visibility::Unknown)];
        const auto total = visible + occluded + unknown;
        QString state = total ? tr("%1% 可见").arg(qRound(100.*visible/total))
            : view.pixelBounds.isEmpty() ? tr("未投影到画幅内") : tr("仅有边段采样");
        if (view.edgeDetectionPrepared && view.detectedEdgePixels.empty())
            state += tr("，轮廓未匹配");
        selector->addItem(tr("%1 (%2)").arg(view.photo.id, state));
    }
    actions->addWidget(selector, 1);
    auto* overlay = new QCheckBox(tr("显示可见性叠图"), this);
    overlay->setChecked(true);
    actions->addWidget(overlay);
    const bool prepared = !views.empty() && views.front().edgeDetectionPrepared;
    auto* detected = new QCheckBox(tr("显示检测轮廓"), this);
    detected->setObjectName(QStringLiteral("showDetectedPhotoContour"));
    detected->setChecked(true);
    if (prepared) actions->addWidget(detected);
    else detected->hide();
    layout->addLayout(actions);

    auto* canvas = new PhotoCanvas(this);
    layout->addWidget(canvas, 1);
    auto* footer = new QHBoxLayout;
    if (prepared) footer->addWidget(legend(tr("图像检测轮廓"), detectedColor, this));
    footer->addWidget(legend(tr("可见"), stateColor(Visibility::Visible), this));
    footer->addWidget(legend(tr("遮挡"), stateColor(Visibility::Occluded), this));
    footer->addWidget(legend(tr("未知"), stateColor(Visibility::Unknown), this));
    footer->addStretch();
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Close, this);
    footer->addWidget(buttons);
    layout->addLayout(footer);
    auto* status = new QLabel(this);
    status->setObjectName(QStringLiteral("facePhotoViewStatus"));
    status->setWordWrap(true);
    layout->addWidget(status);

    connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
    connect(overlay, &QCheckBox::toggled, canvas, &PhotoCanvas::setOverlay);
    connect(detected, &QCheckBox::toggled, canvas, &PhotoCanvas::setDetected);
    auto show = [this, canvas, status, views = std::move(views)](int index) {
        if (index < 0) return;
        const auto& view = views.at(std::size_t(index));
        if (!canvas->setView(&view)) {
            status->setText(tr("无法读取标定照片：%1").arg(view.photo.id));
            return;
        }
        if (view.pixelBounds.isEmpty()) {
            status->setText(tr("面片未投影到这张照片的画幅内。"));
            return;
        }
        const auto bounds = view.pixelBounds;
        auto text = tr("投影区域（原图像素）(%1, %2) – (%3, %4)。可见性根据现有点云与拟合面估计。")
            .arg(bounds.left()).arg(bounds.top()).arg(bounds.right()).arg(bounds.bottom());
        if (view.edgeDetectionPrepared) {
            text += '\n' + (view.detectedEdgePixels.empty() ? tr("未匹配到可靠的图像轮廓。")
                : tr("匹配到 %1 个图像边缘像素。").arg(view.detectedEdgePixels.size()));
        }
        status->setText(text);
    };
    connect(selector, &QComboBox::currentIndexChanged, this, std::move(show));
    selector->setCurrentIndex(-1);
    selector->setCurrentIndex(0);
    resize(950, 680);
}
