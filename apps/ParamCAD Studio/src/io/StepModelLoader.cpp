#include "io/StepModelLoader.h"
#include <QCoreApplication>

#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepGProp.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <Standard_Failure.hxx>
#include <Standard_Version.hxx>
#include <STEPControl_Reader.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <gp_Pnt.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>

#include <QFileInfo>

#include <exception>
#include <filesystem>
#include <fstream>
#include <string>

namespace {

// OCCT 8 exposes the failure text through what(); older releases only had the
// message string. CadModelCore carries the same shim, but its header lives in
// the core's private include directory, so the client keeps its own copy.
std::string failureText(const Standard_Failure& failure)
{
#if OCC_VERSION_HEX >= 0x080000
    return failure.what();
#else
    const char* message = failure.GetMessageString();
    return message == nullptr ? std::string{} : std::string(message);
#endif
}

int countSubShapes(const TopoDS_Shape& shape, TopAbs_ShapeEnum type)
{
    // MapShapes counts every distinct sub-shape once. A STEP file often comes
    // back as a compound that reaches the same face or edge through more than
    // one parent, and walking it with an explorer would count those repeatedly.
    TopTools_IndexedMapOfShape map;
    TopExp::MapShapes(shape, type, map);
    return map.Extent();
}

// Centre of mass of a shape: the volume centre for anything that encloses a
// volume, which is what a part's centre of mass means, and the centre of the
// bounding box for a shape that does not - an open shell or a loose set of
// faces - so that every model can still be brought to the origin.
bool centroidOf(const TopoDS_Shape& shape, gp_Pnt& centroid)
{
    GProp_GProps volume;
    BRepGProp::VolumeProperties(shape, volume);
    if (volume.Mass() > 0.0) {
        centroid = volume.CentreOfMass();
        return true;
    }

    Bnd_Box bounds;
    BRepBndLib::Add(shape, bounds);
    if (bounds.IsVoid()) {
        return false;
    }
    double xMin = 0.0;
    double yMin = 0.0;
    double zMin = 0.0;
    double xMax = 0.0;
    double yMax = 0.0;
    double zMax = 0.0;
    bounds.Get(xMin, yMin, zMin, xMax, yMax, zMax);
    centroid = gp_Pnt(0.5 * (xMin + xMax), 0.5 * (yMin + yMax), 0.5 * (zMin + zMax));
    return true;
}

// Moves the shape so that its centre of mass sits on the origin. A shape whose
// centre cannot be worked out stays where it is, and the caller is told so.
bool moveCentroidToOrigin(TopoDS_Shape& shape)
{
    gp_Pnt centroid;
    if (!centroidOf(shape, centroid)) {
        return false;
    }

    const gp_Vec shift(-centroid.X(), -centroid.Y(), -centroid.Z());
    if (shift.SquareMagnitude() <= 1.0e-12) {
        return false;
    }

    gp_Trsf translation;
    translation.SetTranslation(shift);
    BRepBuilderAPI_Transform moved(shape, translation, true);
    if (!moved.IsDone()) {
        return false;
    }
    shape = moved.Shape();
    return true;
}

QString stepError(const QString& fileName, const QString& reason)
{
    return QCoreApplication::translate("StepModelLoader", "无法导入 STEP 文件「%1」：%2").arg(fileName, reason);
}

}  // namespace

bool StepModelLoader::canLoad(const QString& filePath) const
{
    // Extension matching is case insensitive, so "PART.STP" is recognised too.
    const QString suffix = QFileInfo(filePath).suffix().toLower();
    return suffix == QStringLiteral("step") || suffix == QStringLiteral("stp");
}

bool StepModelLoader::load(const QString& filePath, LoadedModel& model,
                           QString& errorMessage)
{
    errorMessage.clear();

    const QFileInfo info(filePath);
    const QString fileName = info.fileName();
    if (!info.exists() || !info.isFile()) {
        errorMessage = QCoreApplication::translate("StepModelLoader", "找不到 STEP 文件：%1").arg(filePath);
        return false;
    }
    if (!canLoad(filePath)) {
        errorMessage = QCoreApplication::translate("StepModelLoader", "「%1」不是 STEP 文件；仅支持 .step 与 .stp")
                           .arg(fileName);
        return false;
    }

    try {
        STEPControl_Reader reader;

        // Let the C++ filesystem stream open the Unicode path (UTF-16 on
        // Windows). Passing UTF-8 bytes to OCCT's narrow fopen loses names.
        const auto path = std::filesystem::u8path(info.absoluteFilePath().toUtf8().toStdString());
        std::ifstream input(path, std::ios::binary);
        const QByteArray name = info.fileName().toUtf8();
        if (!input || reader.ReadStream(name.constData(), input) != IFSelect_RetDone) {
            errorMessage = stepError(
                fileName,
                QCoreApplication::translate("StepModelLoader", "OpenCASCADE 无法读取该文件；文件可能损坏或不是 STEP 数据"));
            return false;
        }

        // Roots are what the transfer produces; a file whose entities never make
        // it into a shape has nothing to show, so it counts as a failure.
        const int transferredRoots = reader.TransferRoots();
        if (transferredRoots <= 0) {
            errorMessage = stepError(
                fileName, QCoreApplication::translate("StepModelLoader", "文件中没有可转换的几何"));
            return false;
        }
        if (reader.NbShapes() <= 0) {
            errorMessage = stepError(
                fileName, QCoreApplication::translate("StepModelLoader", "OpenCASCADE 未转换出几何体"));
            return false;
        }

        TopoDS_Shape shape = reader.OneShape();
        if (shape.IsNull()) {
            errorMessage = stepError(
                fileName, QCoreApplication::translate("StepModelLoader", "OpenCASCADE 返回了空几何体"));
            return false;
        }

        // A STEP file carries whatever placement its exporting system used, so
        // the part can be parked anywhere in space. It is moved onto the origin
        // by its centre of mass, because the viewport orbits and frames around
        // the origin: a model left off it would swing around empty space instead
        // of turning in place.
        if (m_placement == Placement::CenterAtOrigin) moveCentroidToOrigin(shape);

        // Everything validated, so the caller's model is only now replaced.
        LoadedModel loaded;
        loaded.shape = shape;
        loaded.sourcePath = info.absoluteFilePath();
        loaded.solidCount = countSubShapes(shape, TopAbs_SOLID);
        loaded.faceCount = countSubShapes(shape, TopAbs_FACE);
        loaded.edgeCount = countSubShapes(shape, TopAbs_EDGE);
        loaded.vertexCount = countSubShapes(shape, TopAbs_VERTEX);
        model = loaded;
        return true;
    } catch (const Standard_Failure& failure) {
        errorMessage = stepError(
            fileName,
            QCoreApplication::translate("StepModelLoader", "OpenCASCADE 失败：%1")
                .arg(QString::fromUtf8(failureText(failure).c_str())));
        return false;
    } catch (const std::exception& error) {
        errorMessage = stepError(fileName, QString::fromUtf8(error.what()));
        return false;
    }
}
