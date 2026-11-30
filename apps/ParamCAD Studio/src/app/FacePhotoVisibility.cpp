#include "app/FacePhotoVisibility.h"

#include <QBitArray>

#include <vtkCellArray.h>
#include <vtkNew.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>
#include <vtkStaticCellLocator.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace multiview {
namespace {

using V = modeling::Vec3;
constexpr int previewSide = 512;
constexpr double infinity = std::numeric_limits<double>::infinity();

V along(V a, V direction, double t)
{
    return {a.x + t*direction.x, a.y + t*direction.y, a.z + t*direction.z};
}

V delta(V a, V b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
double dot(V a, V b) { return a.x*b.x + a.y*b.y + a.z*b.z; }

QPointF samplePixel(int x, int y, QSize image, QSize grid)
{
    return {(x + .5)*image.width()/grid.width(), (y + .5)*image.height()/grid.height()};
}

bool inPhoto(QPointF p, QSize size)
{
    return p.x() >= 0 && p.y() >= 0 && p.x() < size.width() && p.y() < size.height();
}

QPoint gridCell(QPointF p, QSize image, QSize grid)
{
    return {std::min(grid.width() - 1, int(p.x()*grid.width()/image.width())),
            std::min(grid.height() - 1, int(p.y()*grid.height()/image.height()))};
}

struct Bounds {
    double left = infinity, top = infinity, right = -infinity, bottom = -infinity;

    void add(QPointF p)
    {
        left = std::min(left, p.x());
        right = std::max(right, p.x());
        top = std::min(top, p.y());
        bottom = std::max(bottom, p.y());
    }

    QRect pixels(QSize size, double margin = 0) const
    {
        if (right + margin < 0 || bottom + margin < 0 ||
            left - margin >= size.width() || top - margin >= size.height()) return {};
        const auto lower = [margin](double v, int size) {
            return int(std::floor(std::clamp(v - margin, 0., double(size - 1))));
        };
        const auto upper = [margin](double v, int size) {
            return int(std::ceil(std::clamp(v + margin, 0., double(size - 1))));
        };
        return {QPoint(lower(left, size.width()), lower(top, size.height())),
                QPoint(upper(right, size.width()), upper(bottom, size.height()))};
    }
};

class SurfaceLocator {
public:
    SurfaceLocator(const SurfaceMesh* target, const std::vector<SurfaceMesh>& others)
    {
        vtkNew<vtkPoints> points;
        points->SetDataTypeToDouble();
        vtkNew<vtkCellArray> triangles;
        const auto append = [&](const SurfaceMesh& mesh) {
            const auto offset = points->GetNumberOfPoints();
            for (const auto vertex : mesh.vertices) points->InsertNextPoint(vertex.x, vertex.y, vertex.z);
            for (const auto& [a, b, c] : mesh.triangles) {
                if (std::max({a, b, c}) >= mesh.vertices.size())
                    throw std::invalid_argument("Surface triangle index is out of bounds");
                const vtkIdType ids[]{offset + vtkIdType(a), offset + vtkIdType(b), offset + vtkIdType(c)};
                triangles->InsertNextCell(3, ids);
            }
        };
        if (target) append(*target);
        else for (const auto& mesh : others) append(mesh);
        if (!triangles->GetNumberOfCells()) return;
        vtkNew<vtkPolyData> surface;
        surface->SetPoints(points);
        surface->SetPolys(triangles);
        m_locator->SetDataSet(surface);
        m_locator->BuildLocator();
    }

    double depth(V origin, V ray, double limit) const
    {
        if (!m_locator->GetDataSet()) return infinity;
        const auto end = along(origin, ray, limit);
        const double from[3]{origin.x, origin.y, origin.z}, to[3]{end.x, end.y, end.z};
        double t, point[3], parametric[3];
        int sub = 0;
        vtkIdType cell = 0;
        if (m_locator->IntersectWithLine(from, to, 0, t, point, parametric, sub, cell) && t > 0)
            return t*limit;
        return infinity;
    }

private:
    vtkNew<vtkStaticCellLocator> m_locator;
};

class ProjectedPoints {
public:
    ProjectedPoints(const std::vector<std::array<float, 3>>& points, const PhotoCamera& camera,
                    QSize grid, double farDepth, const std::function<bool()>& cancelled)
        : m_grid(grid), m_depth(std::size_t(grid.width())*grid.height(), infinity)
    {
        for (std::size_t i = 0; i < points.size(); ++i) {
            if (i % 4096 == 0 && cancelled && cancelled()) return;
            const auto [x, y, z] = points[i];
            const auto local = camera.toCamera({x, y, z});
            if (local.z >= farDepth) continue;
            const auto pixel = camera.projectCamera(local);
            if (!pixel || !inPhoto(*pixel, camera.imageSize)) continue;
            auto& depth = m_depth[index(gridCell(*pixel, camera.imageSize, grid))];
            depth = std::min(depth, local.z);
        }
    }

    Visibility classify(QPoint cell, double depth, double gap, double samplingTolerance) const
    {
        const double closest = m_depth[index(cell)];
        if (closest >= depth - gap) return Visibility::Visible;
        // An isolated raw point or a discontinuous neighborhood is ambiguous.
        // Require nearby pixels with matching foreground depths to call it an occluder.
        int consistent = 0;
        for (const auto offset : {QPoint(-1, 0), QPoint(1, 0), QPoint(0, -1), QPoint(0, 1)}) {
            const auto neighbor = cell + offset;
            if (!QRect(QPoint(), m_grid).contains(neighbor)) continue;
            const double nearby = m_depth[index(neighbor)];
            if (nearby < depth - gap && std::abs(nearby - closest) <= samplingTolerance)
                ++consistent;
        }
        return consistent >= 2 ? Visibility::Occluded : Visibility::Unknown;
    }

private:
    std::size_t index(QPoint p) const { return std::size_t(p.y())*m_grid.width() + p.x(); }

    QSize m_grid;
    std::vector<double> m_depth;
};

struct ViewGeometry {
    const PhotoCamera& camera;
    const SurfaceLocator& occluders;
    const ProjectedPoints& points;
    QSize grid;
    V normal;
    double planeUncertainty;

    Visibility classify(QPointF pixel, V ray, double z) const
    {
        const double epsilon = z*1e-8;
        // Compare separation in the plane's normal direction. At an oblique
        // view, two estimates of the same plane can differ much more in Z.
        const double incidence = dot(normal, normal) > 0 ? std::max(.05, std::abs(dot(normal, ray))) : 1.;
        const double gap = std::max(planeUncertainty/incidence, z*1e-5);
        const double hit = occluders.depth(camera.center, ray, z - epsilon);
        if (hit < z - gap) return Visibility::Occluded;
        if (std::isfinite(hit)) return Visibility::Unknown;
        const double sampleWidth = z*camera.imageSize.width()/(grid.width()*camera.fx);
        const double sampleHeight = z*camera.imageSize.height()/(grid.height()*camera.fy);
        const double spacing = std::max(sampleWidth, sampleHeight);
        return points.classify(gridCell(pixel, camera.imageSize, grid), z,
                               std::max(gap, spacing), std::max(2*gap, 3*spacing));
    }
};

void addRun(std::vector<BoundaryRun>& runs, std::size_t loop, std::size_t edge,
            double start, double end, Visibility state, const std::optional<QPointF>& first = {},
            const std::optional<QPointF>& last = {})
{
    if (end <= start) return;
    if (runs.empty() || runs.back().loop != loop || runs.back().edge != edge ||
        runs.back().state != state) {
        runs.push_back({loop, edge, start, end, state, {}});
        if (first) runs.back().pixels.push_back(*first);
    }
    auto& run = runs.back();
    run.end = end;
    if (last) run.pixels.push_back(*last);
}

class EdgeProjection {
public:
    EdgeProjection(const ViewGeometry& view, Bounds& bounds, std::vector<BoundaryRun>& runs,
                   std::size_t loop, std::size_t edge, V a, V b)
        : m_view(view), m_bounds(bounds), m_runs(runs), m_loop(loop), m_edge(edge),
          m_start(view.camera.toCamera(a)), m_direction(delta(view.camera.toCamera(b), m_start))
    {}

    void trace(double nearDepth)
    {
        const double endDepth = m_start.z + m_direction.z;
        if (std::max(m_start.z, endDepth) <= nearDepth) {
            addRun(m_runs, m_loop, m_edge, 0, 1, Visibility::Outside);
            return;
        }
        double start = 0, end = 1;
        if (m_start.z < nearDepth) start = (nearDepth - m_start.z)/m_direction.z;
        if (endDepth < nearDepth) end = (nearDepth - m_start.z)/m_direction.z;
        addRun(m_runs, m_loop, m_edge, 0, start, Visibility::Outside);
        subdivide(start, end, pixel(start), pixel(end), 0);
        addRun(m_runs, m_loop, m_edge, end, 1, Visibility::Outside);
    }

private:
    std::optional<QPointF> pixel(double t) const
    {
        return m_view.camera.projectCamera(along(m_start, m_direction, t));
    }

    void subdivide(double start, double end, const std::optional<QPointF>& a,
                   const std::optional<QPointF>& b, int level)
    {
        const auto& camera = m_view.camera;
        if (a && b && !camera.hasDistortion()) {
            Bounds bounds;
            bounds.add(*a);
            bounds.add(*b);
            if (bounds.pixels(camera.imageSize).isEmpty()) {
                addRun(m_runs, m_loop, m_edge, start, end, Visibility::Outside);
                return;
            }
        }

        const double mid = (start + end)*.5;
        const auto p = pixel(mid);
        const auto length = [&](const std::optional<QPointF>& endpoint) {
            return p && endpoint ? std::hypot(p->x() - endpoint->x(), p->y() - endpoint->y()) : infinity;
        };
        const double resolution = std::max(1., double(camera.imageSize.width())/m_view.grid.width());
        if (level < 13 && std::max(length(a), length(b)) > resolution) {
            subdivide(start, mid, a, p, level + 1);
            subdivide(mid, end, p, b, level + 1);
            return;
        }
        if (!p || !inPhoto(*p, camera.imageSize)) {
            addRun(m_runs, m_loop, m_edge, start, end, p ? Visibility::Outside : Visibility::Unknown, a, b);
            return;
        }
        const double depth = along(m_start, m_direction, mid).z;
        const auto ray = camera.worldRay(*p);
        m_bounds.add(*p);
        if (a) m_bounds.add(*a);
        if (b) m_bounds.add(*b);
        addRun(m_runs, m_loop, m_edge, start, end,
               ray ? m_view.classify(*p, *ray, depth) : Visibility::Unknown, a, b);
    }

    const ViewGeometry& m_view;
    Bounds& m_bounds;
    std::vector<BoundaryRun>& m_runs;
    std::size_t m_loop, m_edge;
    V m_start, m_direction;
};

FacePhotoView projectView(const VisibilityScene& scene, const CalibratedPhoto& photo,
                          const SurfaceLocator& target, const SurfaceLocator& occluders,
                          const std::function<bool()>& cancelled)
{
    FacePhotoView result;
    result.photo = photo;
    const auto& camera = photo.camera;
    auto grid = camera.imageSize.scaled(previewSide, previewSide, Qt::KeepAspectRatio);
    grid = grid.expandedTo(QSize(1, 1)).boundedTo(camera.imageSize);
    result.states = QImage(grid, QImage::Format_Indexed8);
    result.states.fill(0);

    const auto outsidePhoto = [&] {
        for (std::size_t loop = 0; loop < scene.boundaries.size(); ++loop)
            for (std::size_t edge = 0; edge < scene.boundaries[loop].size(); ++edge)
                addRun(result.edges, loop, edge, 0, 1, Visibility::Outside);
        return std::move(result);
    };
    double farDepth = 0;
    bool unclipped = true;
    Bounds vertexBounds;
    for (const auto vertex : scene.target.vertices) {
        const auto local = camera.toCamera(vertex);
        farDepth = std::max(farDepth, local.z);
        if (const auto pixel = camera.projectCamera(local)) vertexBounds.add(*pixel);
        else unclipped = false;
    }
    if (!(farDepth > 0)) return outsidePhoto();
    const auto imageRect = QRect(QPoint(), camera.imageSize);
    const auto candidates = unclipped && !camera.hasDistortion()
        ? vertexBounds.pixels(camera.imageSize, 1.) : imageRect;
    if (candidates.isEmpty()) return outsidePhoto();

    const ProjectedPoints points(scene.otherPoints, camera, grid, farDepth*1.01, cancelled);
    const ViewGeometry view{camera, occluders, points, grid, scene.normal,
                            std::max(3*scene.residual, 2*scene.sampleSpacing)};
    Bounds projected;
    const auto lo = gridCell(candidates.topLeft(), camera.imageSize, grid);
    const auto hi = gridCell(candidates.bottomRight(), camera.imageSize, grid);
    for (int y = lo.y(); y <= hi.y(); ++y) {
        if (cancelled && cancelled()) return result;
        auto* row = result.states.scanLine(y);
        for (int x = lo.x(); x <= hi.x(); ++x) {
            const auto pixel = samplePixel(x, y, camera.imageSize, grid);
            const auto ray = camera.worldRay(pixel);
            if (!ray) continue;
            const double depth = target.depth(camera.center, *ray, farDepth*1.01);
            if (!std::isfinite(depth)) continue;
            const auto state = view.classify(pixel, *ray, depth);
            row[x] = std::uint8_t(state);
            ++result.sampleCounts[std::size_t(state)];
            projected.add(pixel);
        }
    }
    for (std::size_t loop = 0; loop < scene.boundaries.size(); ++loop) {
        const auto& vertices = scene.boundaries[loop];
        for (std::size_t edge = 0; edge < vertices.size(); ++edge) {
            if (cancelled && cancelled()) return result;
            EdgeProjection projection(view, projected, result.edges, loop, edge,
                                      vertices[edge], vertices[(edge + 1) % vertices.size()]);
            projection.trace(farDepth*1e-8);
        }
    }
    if (scene.boundaries.empty()) {
        // A curved patch can have an apparent contour. Trace transitions at
        // the projected patch perimeter, never at an interior occlusion cut.
        for (int y = std::max(0, lo.y() - 1); y <= hi.y(); ++y) {
            if (cancelled && cancelled()) return result;
            for (int x = std::max(0, lo.x() - 1); x <= hi.x(); ++x) {
                const auto add = [&](int nx, int ny, QPoint p, QPoint q) {
                    const auto a = Visibility(result.states.constScanLine(y)[x]);
                    const auto b = Visibility(result.states.constScanLine(ny)[nx]);
                    if ((a == Visibility::Outside) == (b == Visibility::Outside)) return;
                    const auto size = camera.imageSize;
                    const auto pixel = [&](QPoint c) {
                        return QPointF(double(c.x())*size.width()/grid.width(),
                                       double(c.y())*size.height()/grid.height());
                    };
                    result.edges.push_back({0, 0, 0, 1, a == Visibility::Outside ? b : a, {pixel(p), pixel(q)}});
                };
                if (x + 1 < grid.width()) add(x + 1, y, {x + 1, y}, {x + 1, y + 1});
                if (y + 1 < grid.height()) add(x, y + 1, {x, y + 1}, {x + 1, y + 1});
            }
        }
    }
    result.pixelBounds = projected.pixels(camera.imageSize);
    return result;
}

} // namespace

std::vector<FacePhotoView> projectFaceToPhotos(const VisibilityScene& scene,
    const std::vector<CalibratedPhoto>& photos, const std::function<bool()>& cancelled)
{
    if (scene.target.triangles.empty())
        throw std::invalid_argument("The selected face has no supported finite boundary");
    const SurfaceLocator target(&scene.target, {});
    const SurfaceLocator occluders(nullptr, scene.otherSurfaces);
    std::vector<FacePhotoView> views;
    for (const auto& photo : photos) {
        if (cancelled && cancelled()) return {};
        views.push_back(projectView(scene, photo, target, occluders, cancelled));
    }
    if (cancelled && cancelled()) return {};
    auto fraction = [](const FacePhotoView& view, Visibility state) {
        return double(view.sampleCounts[std::size_t(state)])/(view.states.width()*view.states.height());
    };
    std::stable_sort(views.begin(), views.end(), [&](const auto& a, const auto& b) {
        const auto rank = [&](const auto& view) {
            return std::array<double, 3>{fraction(view, Visibility::Visible), !view.pixelBounds.isEmpty() ? 1. : 0.,
                fraction(view, Visibility::Unknown)};
        };
        return rank(a) > rank(b);
    });
    return views;
}

void matchDetectedPhotoEdges(FacePhotoView& view, const QImage& mask,
                             const std::function<bool()>& cancelled)
{
    if (mask.size() != view.photo.camera.imageSize || mask.format() != QImage::Format_Grayscale8 ||
        view.states.isNull())
        throw std::invalid_argument("Image edge map does not match the projected photo");
    view.edgeDetectionPrepared = true;
    view.detectedEdgePixels.clear();
    const int width = mask.width(), height = mask.height();
    const double radius = std::clamp(.006*std::min(width, height), 3., 12.);
    QBitArray accepted(qsizetype(width)*height);
    const auto aligned = [&](int x, int y, QPointF direction) {
        for (int ny = std::max(y - 2, 0); ny <= std::min(y + 2, height - 1); ++ny) {
            const auto* row = mask.constScanLine(ny);
            for (int nx = std::max(x - 2, 0); nx <= std::min(x + 2, width - 1); ++nx) {
                const QPointF offset(nx - x, ny - y);
                if (offset.isNull() || !row[nx]) continue;
                if (std::abs(QPointF::dotProduct(direction, offset)) >= .7*std::hypot(offset.x(), offset.y()))
                    return true;
            }
        }
        return false;
    };
    for (const auto& run : view.edges) {
        if (cancelled && cancelled()) return;
        if (run.state != Visibility::Visible) continue;
        for (std::size_t i = 1; i < run.pixels.size(); ++i) {
            const auto a = run.pixels[i - 1], b = run.pixels[i];
            const auto span = b - a;
            const double length = std::hypot(span.x(), span.y());
            if (length == 0) continue;
            const auto direction = span/length;
            const QRect band = QRectF(a, b).normalized().adjusted(-radius, -radius, radius, radius)
                .toAlignedRect().intersected(mask.rect());
            for (int y = band.top(); y <= band.bottom(); ++y) {
                const auto* row = mask.constScanLine(y);
                for (int x = band.left(); x <= band.right(); ++x) {
                    const auto index = qsizetype(y)*width + x;
                    if (!row[x] || accepted.testBit(index)) continue;
                    const QPointF pixel(x + .5, y + .5);
                    const auto cell = gridCell(pixel, mask.size(), view.states.size());
                    const auto state = Visibility(view.states.constScanLine(cell.y())[cell.x()]);
                    if (state == Visibility::Occluded || state == Visibility::Unknown) continue;
                    const double along = QPointF::dotProduct(pixel - a, direction);
                    if (along < 0 || along > length) continue;
                    const auto offset = pixel - (a + direction*along);
                    if (QPointF::dotProduct(offset, offset) > radius*radius || !aligned(x, y, direction)) continue;
                    accepted.setBit(index);
                    view.detectedEdgePixels.push_back(pixel);
                }
            }
        }
    }
}

} // namespace multiview
