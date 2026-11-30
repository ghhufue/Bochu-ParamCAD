#include "capture/QualityEvaluation.h"
#include <QElapsedTimer>
#include <vtkCellArray.h>
#include <vtkGenericCell.h>
#include <vtkNew.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>
#include <vtkStaticCellLocator.h>
#include <vtkStaticPointLocator.h>
#include <algorithm>
#include <cmath>
#include <random>

namespace capture {
namespace {
using Point = std::array<double, 3>;

Matrix4 readMatrix(const QJsonArray& rows) {
    Matrix4 m{};for(int i=0;i<4;++i)for(int j=0;j<4;++j)m[i*4+j]=rows[i].toArray()[j].toDouble();return m;
}
CoverageView view(const QJsonObject& definition,const Matrix4& rig) {
    CoverageView v;v.device.width=definition["width"].toInt();v.device.height=definition["height"].toInt();
    const auto k=definition["K"].toArray();
    for(int i=0;i<3;++i)for(int j=0;j<3;++j)v.device.K[i*3+j]=k[i].toArray()[j].toDouble();
    v.deviceToWorld=multiply(rig,readMatrix(definition["device_to_rig"].toArray()));return v;
}
bool visible(const Point& p,const CoverageView& view,vtkStaticCellLocator* locator,double epsilon) {
    const auto& m=view.deviceToWorld;double local[3]{};
    for(int i=0;i<3;++i)for(int j=0;j<3;++j)local[i]+=m[j*4+i]*(p[j]-m[j*4+3]);
    if(local[2]<=view.nearPlane || (view.farPlane>0 && local[2]>=view.farPlane))return false;
    const bool parallel=view.parallelHalfHeight>0;
    const double divisor=parallel?view.parallelHalfHeight:local[2];
    const double u=view.device.K[0]*local[0]/divisor+view.device.K[2];
    const double v=view.device.K[4]*local[1]/divisor+view.device.K[5];
    if(u<0 || u>=view.device.width || v<0 || v>=view.device.height)return false;
    double start[3],end[3];
    for(int i=0;i<3;++i) {
        const double direction=parallel?m[i*4+2]:(p[i]-m[i*4+3])/local[2];
        start[i]=p[i]-(local[2]-view.nearPlane)*direction;
        end[i]=p[i]+local[2]*direction*1e-5;
    }
    double t,x[3],pc[3];int sub=0;vtkIdType cell;
    if(!locator->IntersectWithLine(start,end,epsilon,t,x,pc,sub,cell))return false;
    return std::hypot(x[0]-p[0],x[1]-p[1],x[2]-p[2])<epsilon*10;
}

vtkSmartPointer<vtkPolyData> surfaceMesh(const Geometry& geometry)
{
    vtkNew<vtkPoints> vertices;vertices->SetDataTypeToDouble();
    for(const auto& p:geometry.positions)vertices->InsertNextPoint(p.data());
    vtkNew<vtkCellArray> triangles;
    for(const auto& face:geometry.triangles) {
        const vtkIdType ids[3]{face[0],face[1],face[2]};triangles->InsertNextCell(3,ids);
    }
    auto surface=vtkSmartPointer<vtkPolyData>::New();surface->SetPoints(vertices);surface->SetPolys(triangles);
    return surface;
}

double diagonal(vtkPolyData* surface)
{
    double b[6];surface->GetBounds(b);
    return std::hypot(b[1]-b[0],b[3]-b[2],b[5]-b[4]);
}

double triangleArea(const std::array<Point, 3>& triangle)
{
    const auto& [a,b,c] = triangle;
    const Point u{b[0]-a[0],b[1]-a[1],b[2]-a[2]},v{c[0]-a[0],c[1]-a[1],c[2]-a[2]};
    return .5*std::hypot(u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0]);
}
}

std::vector<CoverageStation> scanCoverageStations(const RenderJob& job, bool vtkClipping)
{
    std::vector<CoverageStation> stations;
    stations.reserve(job.stations.size());
    for (const auto& station : job.stations) {
        const auto viewFor = [&](const Device& device, double near, double far) {
            return CoverageView{device, multiply(station.rigToWorld, device.deviceToRig), 0,
                                near, far};
        };
        // Mitsuba's perspective sensor uses fixed clipping planes and its
        // projector emitter tests the full line of sight.
        stations.push_back({viewFor(job.camera, vtkClipping ? job.nearPlane : .001,
                                                vtkClipping ? job.farPlane : 1e9),
            viewFor(job.projector, vtkClipping ? job.nearPlane : 0, vtkClipping ? job.farPlane : 0)});
    }
    return stations;
}

QColor coverageColor(int count, int stationCount)
{
    if (count == 0) return QColor(235, 69, 77);
    const double fraction = static_cast<double>(count - 1) / std::max(1, stationCount - 1);
    return QColor::fromHsvF(0.62 - 0.28 * fraction, 0.83, 0.92);
}

ViewCoverage estimateViewCoverage(const Geometry& geometry, const std::vector<CoverageStation>& stations,
                                  const std::function<bool()>& cancelled)
{
    if (geometry.triangles.empty() || stations.empty()) return {};
    const auto surface = surfaceMesh(geometry);
    vtkNew<vtkStaticCellLocator> locator;
    locator->SetDataSet(surface);
    locator->BuildLocator();
    const double scale = diagonal(surface);
    const double epsilon = std::max(1e-9, scale * 1e-7);
    const double patchSize = scale / 48.0;
    ViewCoverage result;
    result.stationCount = static_cast<int>(stations.size());
    result.patches.reserve(geometry.triangles.size());
    double total = 0, uncovered = 0;

    // A CAD tessellation can represent a large planar face with two triangles.
    // Split long edges so partial shadows and clipped areas can show up on it.
    const auto sample = [&](auto&& self, const std::array<Point, 3>& triangle, double area, int depth) -> bool {
        if (cancelled && cancelled()) return false;
        int edge = 0;
        double longest = 0;
        for (int i = 0; i < 3; ++i) {
            const auto& a = triangle[i];
            const auto& b = triangle[(i + 1) % 3];
            const double length = std::hypot(a[0]-b[0], a[1]-b[1], a[2]-b[2]);
            if (length > longest) {
                longest = length;
                edge = i;
            }
        }
        if (longest > patchSize && depth < 12) {
            auto left = triangle, right = triangle;
            const int next = (edge + 1) % 3;
            for (int axis = 0; axis < 3; ++axis)
                left[next][axis] = right[edge][axis] = (triangle[edge][axis] + triangle[next][axis]) / 2;
            return self(self, left, area / 2, depth + 1) && self(self, right, area / 2, depth + 1);
        }

        Point center{};
        for (int axis = 0; axis < 3; ++axis)
            center[axis] = (triangle[0][axis] + triangle[1][axis] + triangle[2][axis]) / 3;
        int count = 0;
        for (const auto& station : stations) {
            if (visible(center, station.camera, locator, epsilon) &&
                (!station.projector || visible(center, *station.projector, locator, epsilon)))
                ++count;
        }
        result.patches.push_back({triangle, count});
        total += area;
        if (count == 0) uncovered += area;
        return true;
    };
    for (const auto& ids : geometry.triangles) {
        const std::array triangle{geometry.positions[ids[0]], geometry.positions[ids[1]], geometry.positions[ids[2]]};
        const double area = triangleArea(triangle);
        if (area > 0 && !sample(sample, triangle, area, 0)) return {};
    }
    if (total > 0) result.uncoveredFraction = uncovered / total;
    return result;
}

QJsonObject evaluateSurface(const Geometry& geometry,const std::vector<std::array<double,3>>& points,
    const QJsonObject& acquisition,const QJsonObject& calibration,double tolerance,int samples) {
    QElapsedTimer timer;timer.start();
    if(points.empty() || geometry.triangles.empty() || tolerance<=0 || samples<=0)return {{"status","invalid_input"}};
    const auto surface=surfaceMesh(geometry);
    std::vector<double> area;
    for(const auto& face:geometry.triangles)
        area.push_back(triangleArea({geometry.positions[face[0]],geometry.positions[face[1]],geometry.positions[face[2]]}));
    vtkNew<vtkStaticCellLocator> surfaceLocator;surfaceLocator->SetDataSet(surface);surfaceLocator->BuildLocator();
    vtkNew<vtkGenericCell> genericCell;
    std::vector<double> errors;errors.reserve(points.size());int outliers=0;
    vtkNew<vtkPoints> observations;observations->SetDataTypeToDouble();
    for(const auto& p:points) {
        double closest[3],distance2;int sub;vtkIdType cell;
        surfaceLocator->FindClosestPoint(p.data(),closest,genericCell,cell,sub,distance2);
        const double distance=std::sqrt(distance2);errors.push_back(distance);if(distance>tolerance)++outliers;
        observations->InsertNextPoint(p.data());
    }
    vtkNew<vtkPolyData> cloud;cloud->SetPoints(observations);
    vtkNew<vtkStaticPointLocator> pointLocator;pointLocator->SetDataSet(cloud);pointLocator->BuildLocator();
    std::vector<std::pair<CoverageView,CoverageView>> views;
    const auto devices=calibration["devices"].toObject();
    for(const auto& value:acquisition["stations"].toArray()) {
        const auto station=value.toObject();const auto rig=readMatrix(station["rig_to_world"].toArray());
        views.emplace_back(view(devices[station["camera_id"].toString()].toObject(),rig),
                           view(devices[station["projector_id"].toString()].toObject(),rig));
    }
    const double epsilon=std::max(1e-6,diagonal(surface)*1e-7);
    std::mt19937 random(617);std::discrete_distribution<std::size_t> choose(area.begin(),area.end());
    std::uniform_real_distribution<double> unit(0,1);
    int cameraVisible=0,jointVisible=0,covered=0,jointCovered=0;
    for(int i=0;i<samples;++i) {
        const auto& face=geometry.triangles[choose(random)];
        const double u=std::sqrt(unit(random)),v=unit(random);std::array<double,3> p;
        for(int j=0;j<3;++j)p[j]=(1-u)*geometry.positions[face[0]][j]+u*(1-v)*geometry.positions[face[1]][j]+u*v*geometry.positions[face[2]][j];
        bool camera=false,joint=false;
        for(const auto& pair:views) {
            const bool seen=visible(p,pair.first,surfaceLocator,epsilon);camera|=seen;
            if(seen && visible(p,pair.second,surfaceLocator,epsilon)){joint=true;break;}
        }
        if(camera)++cameraVisible;if(joint)++jointVisible;
        const vtkIdType nearest=pointLocator->FindClosestPoint(p.data());
        const auto& q=points[static_cast<std::size_t>(nearest)];
        const bool present=std::hypot(p[0]-q[0],p[1]-q[1],p[2]-q[2])<=tolerance;
        if(present)++covered;if(present && joint)++jointCovered;
    }
    std::sort(errors.begin(),errors.end());
    return {{"schema","paramcad.structured-light.evaluation"},{"version",1},{"status","complete"},
        {"unit","mm"},{"tolerance_mm",tolerance},{"reference_samples",samples},{"sampling_seed",617},
        {"sampling","triangle-area-weighted; reference is rendered tessellation, not exact B-Rep"},
        {"point_count",static_cast<qint64>(points.size())},{"point_error_p50_mm",errors[errors.size()/2]},
        {"point_error_p95_mm",errors[static_cast<std::size_t>(.95*(errors.size()-1))]},
        {"outlier_fraction",static_cast<double>(outliers)/points.size()},
        {"full_surface_coverage",static_cast<double>(covered)/samples},
        {"camera_visible_fraction",static_cast<double>(cameraVisible)/samples},
        {"joint_geometric_visible_fraction",static_cast<double>(jointVisible)/samples},
        {"joint_visible_coverage",jointVisible?QJsonValue(static_cast<double>(jointCovered)/jointVisible):QJsonValue()},
        {"elapsed_ms",timer.elapsed()},{"reference_used_for_reconstruction",false}};
}
} // namespace capture
