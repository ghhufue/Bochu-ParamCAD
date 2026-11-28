#pragma once

#include "app/FacePhotoVisibility.h"

#include <QDialog>

class FacePhotoDialog final : public QDialog
{
    Q_OBJECT
public:
    FacePhotoDialog(const QString& faceName, std::vector<multiview::FacePhotoView> views, QWidget* parent);
};
