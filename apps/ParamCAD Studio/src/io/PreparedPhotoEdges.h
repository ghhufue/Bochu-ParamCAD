#pragma once

#include "io/CalibratedPhotoSet.h"

#include <QDateTime>
#include <QImage>
#include <QTemporaryDir>

#include <functional>
#include <memory>

namespace multiview {

struct PreparedPhoto {
    CalibratedPhoto photo;
    QString responsePath;
    qint64 bytes = 0;
    QDateTime modified;
};

struct PreparedPhotoEdges {
    QTemporaryDir storage;
    std::vector<PreparedPhoto> photos;
};

std::shared_ptr<const PreparedPhotoEdges> preparePhotoEdges(const QString& directory,
    const QString& cloudUnit, const QString& python, const QStringList& pythonArguments,
    const QString& projectRoot, const std::function<bool()>& cancelled);

QImage loadPreparedPhotoEdges(const PreparedPhoto& prepared);

} // namespace multiview
