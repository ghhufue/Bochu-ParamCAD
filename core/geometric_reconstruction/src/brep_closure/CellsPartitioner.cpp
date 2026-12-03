#include "FaceSampling.h"
#include "reconstruction/data/StageProfile.h"

#include <BOPAlgo_CellsBuilder.hxx>
#include <BRepBndLib.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepGProp.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <GProp_GProps.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <NCollection_IndexedDataMap.hxx>
#include <NCollection_IndexedMap.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS.hxx>

#include <boost/graph/adjacency_list.hpp>
#include <boost/pending/disjoint_sets.hpp>
#include <boost/graph/boykov_kolmogorov_max_flow.hpp>

#include <sstream>

namespace reconstruction::detail::closure {
namespace {

class Partition : public BOPAlgo_CellsBuilder {
public:
    void select(const TopoDS_Solid& cell) {
        // OCCT selects parts by argument membership. A split of the envelope
        // has the same membership as its peers, so bind the individual part
        // to its own key for AddToResult.
        NCollection_List<TopoDS_Shape> take;
        take.Append(cell);
        if (myIndex.Contains(cell)) myIndex.ChangeFromKey(cell) = take;
        else myIndex.Add(cell, take);
        AddToResult(take, {}, 1, false);
    }
};

constexpr std::size_t infiniteCrossings = std::numeric_limits<std::size_t>::max();
constexpr double observedWallSupport = .55;
struct Cell {
    TopoDS_Solid solid;
    std::pair<Vec3, Vec3> box;
    double volume = 0;
    bool exterior = false;
    std::size_t crossings = infiniteCrossings;
};

struct SharedFace {
    std::size_t first, second;
    double area, support;
};

std::size_t componentCount(const std::vector<BrepInspectionCell>& cells, const std::vector<SharedFace>& faces,
                           bool insideOnly) {
    using Label = BrepInspectionCell::Label;
    const auto include = [&](std::size_t i) { return !insideOnly || cells[i].label == Label::Inside; };
    boost::disjoint_sets_with_storage<> components(cells.size());
    auto count = insideOnly ? static_cast<std::size_t>(std::count_if(cells.begin(), cells.end(),
        [](const auto& cell) { return cell.label == Label::Inside; })) : cells.size();
    for (const auto& face : faces) {
        if (!include(face.first) || !include(face.second)) continue;
        const auto first = components.find_set(face.first), second = components.find_set(face.second);
        if (first != second) {
            components.link(first, second);
            --count;
        }
    }
    return count;
}

// Unsigned observations still constrain occupancy. Traverse from the exterior
// with zero cost across unsupported cuts and count observed walls along the
// least-crossing route. Even parity also represents enclosed voids.
void countObservedWalls(std::vector<Cell>& cells, const std::vector<SharedFace>& faces) {
    std::vector<std::vector<std::pair<std::size_t, bool>>> links(cells.size());
    for (const auto& face : faces) {
        const bool observed = face.support >= observedWallSupport;
        links[face.first].emplace_back(face.second, observed);
        links[face.second].emplace_back(face.first, observed);
    }
    using Entry = std::pair<std::size_t, std::size_t>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
    for (std::size_t i = 0; i < cells.size(); ++i)
        if (cells[i].exterior) {
            cells[i].crossings = 0;
            queue.emplace(0, i);
        }
    while (!queue.empty()) {
        const auto [distance, i] = queue.top();
        queue.pop();
        if (distance != cells[i].crossings) continue;
        for (const auto& [neighbor, wall] : links[i])
            if (distance + wall < cells[neighbor].crossings) {
                cells[neighbor].crossings = distance + wall;
                queue.emplace(distance + wall, neighbor);
            }
    }
}

std::optional<double> normalVote(Vec3 p, const PointStore& points, const KdTree& tree, double tolerance) {
    double sum = 0, weights = 0;
    const auto near = tree.nearest(p, 32);
    if (near.empty()) return std::nullopt;
    const double nearest = std::max(near.front().first, tolerance * tolerance);
    for (const auto& [distance, i] : near) {
        if (distance > 4 * nearest) break;
        const auto& sample = points.points()[i];
        if (!sample.normalOrientationKnown || distance <= 0) continue;
        const auto n = sampleNormal(sample);
        if (!n) continue;
        const double side = dot(*n, subtract(sample.position, p)) / std::sqrt(distance);
        const double weight = nearest / std::max(nearest, distance);
        sum += side * weight;
        weights += weight;
    }
    return weights >= 1 ? std::optional<double>(sum / weights) : std::nullopt;
}

double insideEvidence(const Cell& cell, const PointStore& points, const KdTree& tree,
                      double spacing, double tolerance, BrepInspectionCell& report) {
    const auto& [lo, hi] = cell.box;
    const auto size = subtract(hi, lo);
    const auto target = static_cast<std::size_t>(std::clamp(std::cbrt(cell.volume) / spacing * 4, 16., 200.));
    BRepClass3d_SolidClassifier classifier(cell.solid);
    double votes = 0;
    std::size_t n = 0;
    for (std::size_t i = 1; i <= target * 5 + 32 && n < target; ++i) {
        const Vec3 p{lo.x + size.x * radicalInverse(i, 2), lo.y + size.y * radicalInverse(i, 3),
                     lo.z + size.z * radicalInverse(i, 5)};
        classifier.Perform(point(p), std::min(.1 * tolerance, .02 * spacing));
        if (classifier.State() != TopAbs_IN) continue;
        if (const auto vote = normalVote(p, points, tree, tolerance)) {
            votes += *vote;
            ++report.normalVoteSampleCount;
        }
        ++n;
    }
    const double observedWalls = cell.crossings == infiniteCrossings ? 0 : (cell.crossings % 2 ? 1.0 : -1.0);
    report.interiorSampleCount = n;
    if (report.normalVoteSampleCount) report.normalVote = votes / n;
    return .6 * observedWalls + report.normalVote.value_or(0);
}

using Edge = boost::adjacency_list_traits<boost::vecS, boost::vecS, boost::directedS>::edge_descriptor;
using FlowGraph = boost::adjacency_list<boost::vecS, boost::vecS, boost::directedS, boost::no_property,
    boost::property<boost::edge_capacity_t, double,
        boost::property<boost::edge_residual_capacity_t, double,
            boost::property<boost::edge_reverse_t, Edge>>>>;

std::vector<boost::default_color_type> classify(std::vector<Cell>& cells, const std::vector<SharedFace>& faces,
    const PointStore& points, const KdTree& tree, double spacing, double tolerance,
    BrepInspectionAttempt& attempt, const std::function<bool()>& cancelled) {
    countObservedWalls(cells, faces);
    const auto source = cells.size(), sink = source + 1;
    FlowGraph graph(cells.size() + 2);
    const auto capacity = get(boost::edge_capacity, graph);
    const auto reverse = get(boost::edge_reverse, graph);
    const auto connect = [&](std::size_t a, std::size_t b, double ab, double ba) {
        const auto forward = add_edge(a, b, graph).first, backward = add_edge(b, a, graph).first;
        put(capacity, forward, ab);
        put(capacity, backward, ba);
        put(reverse, forward, backward);
        put(reverse, backward, forward);
    };
    double finiteCost = 1;
    for (const auto& face : faces) {
        const double scale = face.area / (spacing * spacing);
        const double weight = scale * (.0001 + .18 * std::pow(1 - face.support, 4));
        connect(face.first, face.second, weight, weight);
        finiteCost += 2 * weight;
    }
    for (std::size_t i = 0; i < cells.size(); ++i) {
        if (cancelled && cancelled()) return {};
        auto& report = attempt.cells[i];
        if (cells[i].crossings != infiniteCrossings) report.observedWallCrossings = cells[i].crossings;
        if (cells[i].exterior) continue;
        const double evidence = insideEvidence(cells[i], points, tree, spacing, tolerance, report);
        report.insideEvidence = evidence;
        const double weight = std::max(1.0, std::pow(cells[i].volume, 2. / 3.) / (spacing * spacing));
        const double inside = weight * std::max(0., -evidence);
        const double outside = weight * std::max(0., evidence);
        connect(source, i, outside, 0);
        connect(i, sink, inside, 0);
        finiteCost += inside + outside;
    }
    for (std::size_t i = 0; i < cells.size(); ++i)
        if (cells[i].exterior) connect(i, sink, finiteCost, 0);
    std::vector<boost::default_color_type> colors(cells.size() + 2);
    const auto index = get(boost::vertex_index, graph);
    boost::boykov_kolmogorov_max_flow(graph, capacity, get(boost::edge_residual_capacity, graph), reverse,
        boost::make_iterator_property_map(colors.begin(), index), index, source, sink);
    return colors;
}
} // namespace

namespace {

bool partitionFailed(Partition& builder, const char* operation, BrepInspectionAttempt& attempt, std::string& error) {
    recordWarnings(builder, operation, attempt);
    builder.ClearWarnings();
    if (!builder.HasErrors()) return false;
    std::ostringstream messages;
    builder.DumpErrors(messages);
    error = std::string("CellsBuilder ") + operation + " failed: " + messages.str();
    return true;
}

bool partitionCells(Partition& builder, const Bnd_Box& envelope, const CuttingGeometry& geometry, double fuzzy,
    const BrepClosureOptions& options, BrepInspectionAttempt& attempt, std::string& error,
    std::vector<Cell>& cells, std::vector<SharedFace>& faces, std::vector<Vec3>& centers,
    std::vector<double>& areas, const std::function<bool()>& cancelled, const PointStore* points,
    const KdTree* tree, double spacing, double tolerance, BrepStepResult* step) {
    using Label = BrepInspectionCell::Label;
    using Stage = BrepInspectionAttempt::Stage;
    const auto [lo, hi] = bounds(envelope);
    builder.AddArgument(BRepPrimAPI_MakeBox(point(lo), point(hi)).Solid());
    for (const auto& face : geometry.faces) builder.AddArgument(face.shape);
    builder.SetFuzzyValue(fuzzy);
    builder.SetNonDestructive(true);
    builder.SetRunParallel(options.enableParallelBop);
    const occ::handle<Message_ProgressIndicator> progress = step && cancelled
        ? new CancellationProgress(cancelled) : nullptr;
    diagnostics::profileStage("brep.cells_builder", [&] { builder.Perform(Message_ProgressIndicator::Start(progress)); });
    if ((cancelled && cancelled()) || partitionFailed(builder, "partition", attempt, error)) return false;
    const auto& parts = builder.GetAllParts();
    NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> solids;
    TopExp::MapShapes(parts, TopAbs_SOLID, solids);
    areas.resize(solids.Extent());
    cells.reserve(solids.Extent());
    centers.reserve(solids.Extent());
    attempt.cells.reserve(solids.Extent());
    const double boundaryTolerance = 2 * fuzzy + Precision::Confusion();
    for (int i = 1; i <= solids.Extent(); ++i) {
        if (cancelled && cancelled()) return false;
        const auto solid = TopoDS::Solid(solids(i));
        Bnd_Box box;
        BRepBndLib::AddOptimal(solid, box, false, false);
        const auto [a, b] = bounds(box);
        const bool exterior = a.x - lo.x <= boundaryTolerance || a.y - lo.y <= boundaryTolerance ||
            a.z - lo.z <= boundaryTolerance || hi.x - b.x <= boundaryTolerance ||
            hi.y - b.y <= boundaryTolerance || hi.z - b.z <= boundaryTolerance;
        GProp_GProps properties;
        BRepGProp::VolumeProperties(solid, properties, true);
        cells.push_back({solid, {a, b}, std::max(0., properties.Mass()), exterior});
        centers.push_back(vector(properties.CentreOfMass()));
        auto& report = attempt.cells.emplace_back();
        if (options.collectInspection) report.solid = solid;
        report.label = exterior ? Label::ExteriorAnchor : Label::Unclassified;
        if (exterior) report.observedWallCrossings = 0;
        report.volumeMm3 = cells.back().volume;
        attempt.exteriorAnchorCount += exterior;
    }
    attempt.stage = Stage::Partitioned;

    NCollection_IndexedDataMap<TopoDS_Shape, NCollection_List<TopoDS_Shape>, TopTools_ShapeMapHasher> ancestors;
    TopExp::MapShapesAndUniqueAncestors(parts, TopAbs_FACE, TopAbs_SOLID, ancestors);
    std::vector<std::vector<std::size_t>> sources(ancestors.Extent());
    for (std::size_t cutter = 0; cutter < geometry.faces.size(); ++cutter) {
        if (cancelled && cancelled()) return false;
        const auto& input = geometry.faces[cutter].shape;
        const auto record = [&](const TopoDS_Shape& shape) {
            const int index = ancestors.FindIndex(shape);
            if (!index) return;
            auto& ids = sources[index - 1];
            if (ids.empty() || ids.back() != cutter + 1) ids.push_back(cutter + 1);
        };
        record(input);
        // CellsBuilder's selected result is still empty at this point.
        // General Fuse images describe the splits in GetAllParts().
        if (const auto* images = builder.Images().Seek(input))
            for (const auto& image : *images) record(image);
    }

    std::vector<BrepStepFace> inspectionFaces;
    auto* splitFaces = step ? &step->splitFaces : options.collectInspection ? &inspectionFaces : nullptr;
    for (int i = 1; i <= ancestors.Extent(); ++i) {
        if (cancelled && cancelled()) return false;
        const auto& owners = ancestors(i);
        const auto& cutters = sources[i - 1];
        const auto face = TopoDS::Face(ancestors.FindKey(i));
        GProp_GProps properties;
        if (!owners.IsEmpty()) {
            BRepGProp::SurfaceProperties(face, properties);
            for (const auto& owner : owners) {
                const auto index = solids.FindIndex(owner);
                if (index) areas[index - 1] += properties.Mass();
            }
            for (const auto id : cutters) ++attempt.cuttingFaceEvidence[id - 1].solidFaceCount;
        }
        if (splitFaces && !cutters.empty()) {
            BrepStepFace record;
            record.shape = face;
            if (step) {
                if (owners.IsEmpty()) BRepGProp::SurfaceProperties(face, properties);
                record.areaMm2 = properties.Mass();
                for (const auto& owner : owners)
                    record.cells.push_back(static_cast<std::size_t>(solids.FindIndex(owner)));
            }
            for (const auto id : cutters) {
                const auto source = geometry.faces[id - 1].patchId;
                if (source && std::find(record.sources.begin(), record.sources.end(), *source) == record.sources.end())
                    record.sources.push_back(*source);
                record.localContourExtension |= geometry.faces[id - 1].localContourExtension;
            }
            splitFaces->push_back(std::move(record));
        }
        if (owners.Extent() != 2) {
            attempt.unownedFaceCount += owners.Extent() == 0;
            attempt.singleOwnerFaceCount += owners.Extent() == 1;
            attempt.multiOwnerFaceCount += owners.Extent() > 2;
            continue;
        }
        const auto first = solids.FindIndex(owners.First()), second = solids.FindIndex(owners.Last());
        if (!first || !second) {
            error = "CellsBuilder returned a shared face with an unknown owner";
            return false;
        }
        ContourMembership insideContour;
        if (!cutters.empty() && std::all_of(cutters.begin(), cutters.end(), [&](std::size_t id) {
                return geometry.faces[id - 1].contour != nullptr;
            })) {
            insideContour = [&](Vec3 p) {
                return std::any_of(cutters.begin(), cutters.end(), [&](std::size_t id) {
                    return (*geometry.faces[id - 1].contour)(p);
                });
            };
        }
        const auto samples = points
            ? sampleFaceSupport(face, *points, *tree, spacing, tolerance, 24, 160, insideContour)
            : FaceSamples{};
        const auto pointSupport = samples.count ? std::optional<double>(double(samples.supported) / samples.count) : std::nullopt;
        const auto contourSupport = samples.count && insideContour
            ? std::optional<double>(double(samples.supportedInsideContour) / samples.count) : std::nullopt;
        // The observed footprint can end at scan gaps. Keep half the weight
        // of point evidence outside it so those gaps can still be closed.
        const auto support = contourSupport ? std::optional<double>(.5 * (*pointSupport + *contourSupport)) : pointSupport;
        for (const auto id : cutters) ++attempt.cuttingFaceEvidence[id - 1].sharedFaceCount;
        faces.push_back({std::size_t(first - 1), std::size_t(second - 1), properties.Mass(), support.value_or(0)});
        if (options.collectDepthEvidence) attempt.depthSharedFaces.push_back(face);
        attempt.sharedFaces.push_back({std::size_t(first), std::size_t(second), cutters, properties.Mass(), support,
                                       support.value_or(0) >= observedWallSupport, pointSupport, contourSupport});
    }
    if (!inspectionFaces.empty()) {
        std::vector<BrepStepEdge> intersections;
        appendCuttingIntersections(inspectionFaces, intersections, cancelled);
        for (auto& edge : intersections) attempt.cuttingIntersectionEdges.push_back(std::move(edge.pointsMm));
    }
    attempt.cellComponentCount = componentCount(attempt.cells, faces, false);
    return true;
}

} // namespace

void inspectPartition(const Bnd_Box& envelope, const CuttingGeometry& geometry, double fuzzy,
    BrepStepResult& result, const std::function<bool()>& cancelled) {
    auto& attempt = result.partition;
    attempt.fuzzyToleranceMm = fuzzy;
    if (geometry.faces.empty()) {
        const auto [lo, hi] = bounds(envelope);
        auto& cell = attempt.cells.emplace_back();
        cell.solid = BRepPrimAPI_MakeBox(point(lo), point(hi)).Solid();
        cell.volumeMm3 = (hi.x - lo.x) * (hi.y - lo.y) * (hi.z - lo.z);
        cell.label = BrepInspectionCell::Label::ExteriorAnchor;
        attempt.exteriorAnchorCount = 1;
        attempt.cellComponentCount = 1;
        attempt.stage = BrepInspectionAttempt::Stage::Partitioned;
        return;
    }
    BrepClosureOptions options;
    options.collectInspection = true;
    for (const auto& face : geometry.faces) {
        attempt.cuttingFaces.push_back(face.shape);
        attempt.cuttingFaceEvidence.push_back({face.kind, face.patchId, 0, 0, {}, false, face.localContourExtension});
    }
    Partition builder;
    std::vector<Cell> cells;
    std::vector<SharedFace> faces;
    std::vector<Vec3> centers;
    std::vector<double> areas;
    partitionCells(builder, envelope, geometry, fuzzy, options, attempt, attempt.error,
        cells, faces, centers, areas, cancelled, nullptr, nullptr, 0, 0, &result);
}

TopoDS_Solid partitionAndSelect(const PointStore& points, const KdTree& tree, const Bnd_Box& envelope,
    const CuttingGeometry& geometry, double spacing, double tolerance, double fuzzy,
    const BrepClosureOptions& options, ClosedBrepResult& result, BrepInspectionAttempt& attempt,
    std::string& error, const std::function<bool()>& cancelled, const SurfaceAnalysisResult& analysis,
    const PointIndex& observationIndex) {
    using Label = BrepInspectionCell::Label;
    using Stage = BrepInspectionAttempt::Stage;
    Partition builder;
    std::vector<Cell> cells;
    std::vector<SharedFace> faces;
    std::vector<Vec3> centers;
    std::vector<double> areas;
    if (!partitionCells(builder, envelope, geometry, fuzzy, options, attempt, error,
            cells, faces, centers, areas, cancelled, &points, &tree, spacing, tolerance, nullptr)) return {};
    result.quality.subSolidCount = cells.size();
    result.quality.insideSolidCount = 0;
    diagnostics::profileStage("brep.thin_cells", [&] {
        const double threshold = std::max({2 * tolerance, .35 * spacing, 3 * fuzzy});
        assessThinCells(geometry, analysis, observationIndex, centers, areas, threshold, fuzzy, tolerance,
                        attempt, cancelled);
    });
    if (cancelled && cancelled()) return {};
    if (cells.size() < 2) {
        error = "Cutting faces did not partition the exterior envelope";
        return {};
    }
    const auto labels = diagnostics::profileStage("brep.graph_cut", [&] {
        return classify(cells, faces, points, tree, spacing, tolerance, attempt, cancelled);
    });
    if (labels.empty()) return {};
    attempt.stage = Stage::Classified;
    for (std::size_t i = 0; i < cells.size(); ++i) {
        if (cells[i].exterior) continue;
        attempt.cells[i].label = labels[i] == labels[cells.size()] ? Label::Inside : Label::Outside;
        result.quality.insideSolidCount += attempt.cells[i].label == Label::Inside;
    }
    attempt.insideComponentCount = componentCount(attempt.cells, faces, true);
    if (!result.quality.insideSolidCount) {
        error = "Point-cloud graph cut found no interior cells";
        return {};
    }
    for (std::size_t i = 0; i < cells.size(); ++i) {
        if (cancelled && cancelled()) return {};
        if (attempt.cells[i].label == Label::Inside) builder.select(cells[i].solid);
    }
    if (partitionFailed(builder, "selection", attempt, error)) return {};
    builder.RemoveInternalBoundaries();
    if (partitionFailed(builder, "remove_internal_boundaries", attempt, error)) return {};
    TopExp_Explorer explorer(builder.Shape(), TopAbs_SOLID);
    if (!explorer.More()) {
        error = "CellsBuilder could not retain the selected cells";
        return {};
    }
    const auto solid = TopoDS::Solid(explorer.Current());
    explorer.Next();
    if (explorer.More()) {
        error = "Point-cloud graph cut produced several disconnected solids";
        return {};
    }
    attempt.stage = Stage::Merged;
    return solid;
}

} // namespace reconstruction::detail::closure
