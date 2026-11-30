#include "contour_fitting/ContourFitting.h"
#include "contour_fitting/ContourParameterization.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>

namespace {

std::vector<contour_fitting::Point2D> readPoints(const char* path)
{
    std::ifstream input(path);
    if (!input) throw std::runtime_error("Cannot open the input CSV");
    std::vector<contour_fitting::Point2D> points;
    std::string line;
    bool first = true;
    std::size_t lineNumber = 0;
    while (std::getline(input, line)) {
        if (++lineNumber == 1 && line.compare(0, 3, "\xEF\xBB\xBF") == 0) line.erase(0, 3);
        const auto begin = line.find_first_not_of(" \t\r");
        if (begin == std::string::npos) continue;
        const auto end = line.find_last_not_of(" \t\r");
        if (first && line.substr(begin, end - begin + 1) == "x,y") {
            first = false;
            continue;
        }
        first = false;
        std::istringstream row(line);
        row.imbue(std::locale::classic());
        contour_fitting::Point2D point;
        char comma = 0;
        if (!(row >> point.x >> comma >> point.y) || comma != ',' || !(row >> std::ws).eof())
            throw std::runtime_error("Expected x,y on CSV line " + std::to_string(lineNumber));
        points.push_back(point);
    }
    if (!input.eof()) throw std::runtime_error("Cannot finish reading the input CSV");
    return points;
}

double readNumber(const char* value)
{
    std::istringstream input(value);
    input.imbue(std::locale::classic());
    double number = 0;
    if (!(input >> number) || !(input >> std::ws).eof())
        throw std::invalid_argument("Expected a numeric fitting option");
    return number;
}

void writeRing(std::ostream& output, const contour_fitting::Ring& ring)
{
    output << '[';
    for (std::size_t i = 0; i < ring.size(); ++i) {
        if (i) output << ',';
        output << '[' << ring[i].x << ',' << ring[i].y << ']';
    }
    output << ']';
}

void writeResult(const char* path, const contour_fitting::Result& result)
{
    std::ofstream output(path);
    if (!output) throw std::runtime_error("Cannot open the output JSON");
    output.imbue(std::locale::classic());
    output << std::setprecision(std::numeric_limits<double>::max_digits10)
           << "{\n  \"unique_points\": " << result.uniquePointCount
           << ",\n  \"alpha_radius\": " << result.alphaRadius
           << ",\n  \"simplification_tolerance\": " << result.simplificationTolerance
           << ",\n  \"contours\": [";
    for (std::size_t i = 0; i < result.contours.size(); ++i) {
        if (i) output << ',';
        const auto& contour = result.contours[i];
        output << "\n    {\"outer\": ";
        writeRing(output, contour.outer);
        output << ", \"holes\": [";
        for (std::size_t j = 0; j < contour.holes.size(); ++j) {
            if (j) output << ',';
            writeRing(output, contour.holes[j]);
        }
        output << "]}";
    }
    output << "\n  ]\n}\n";
    output.close();
    if (!output) throw std::runtime_error("Cannot finish writing the output JSON");
}

std::optional<double> numberOption(int argc, char** argv, int index)
{
    if (argc <= index || std::string(argv[index]) == "auto") return std::nullopt;
    const double number = readNumber(argv[index]);
    if (!std::isfinite(number)) throw std::invalid_argument("Expected a finite fitting option");
    return number;
}

double boundarySpacing(const std::vector<contour_fitting::Contour>& contours)
{
    std::vector<double> lengths;
    const auto append = [&](const contour_fitting::Ring& ring) {
        for (std::size_t i = 0; i < ring.size(); ++i) {
            const auto& a = ring[i];
            const auto& b = ring[(i + 1) % ring.size()];
            const double length = std::hypot(b.x - a.x, b.y - a.y);
            if (length > 0) lengths.push_back(length);
        }
    };
    for (const auto& contour : contours) {
        append(contour.outer);
        for (const auto& hole : contour.holes) append(hole);
    }
    if (lengths.empty()) return 0;
    const auto middle = lengths.begin() + lengths.size() / 2;
    std::nth_element(lengths.begin(), middle, lengths.end());
    return *middle;
}

const char* engineeringStatus(contour_fitting::FitFailure failure)
{
    using contour_fitting::FitFailure;
    switch (failure) {
    case FitFailure::None: return "ok";
    case FitFailure::InvalidBoundary: return "invalid_boundary";
    case FitFailure::EdgeBudget: return "edge_budget";
    case FitFailure::Cancelled: return "cancelled";
    case FitFailure::TouchingHole: return "touching_hole";
    }
    throw std::logic_error("Unknown engineering fit result");
}

void writeCircle(std::ostream& output, const contour_fitting::Circle& circle)
{
    output << "\"center\":[" << circle.center.x << ',' << circle.center.y << "],\"radius\":" << circle.radius;
}

void writeEngineeringRing(std::ostream& output, const contour_fitting::FittedRing& ring)
{
    output << "{\"polyline\":";
    writeRing(output, ring.polyline);
    output << ",\"circle\":";
    if (ring.circle) {
        output << '{';
        writeCircle(output, *ring.circle);
        output << '}';
    } else output << "null";
    output << ",\"arcs\":[";
    for (std::size_t i = 0; i < ring.arcs.size(); ++i) {
        if (i) output << ',';
        if (const auto& arc = ring.arcs[i]) {
            output << '{';
            writeCircle(output, arc->circle);
            output << ",\"start_angle\":" << arc->startAngle << ",\"sweep\":" << arc->sweep << '}';
        } else output << "null";
    }
    output << "]}";
}

void writeEngineeringResult(const char* path,
    const std::optional<contour_fitting::ParameterizationOptions>& options,
    const contour_fitting::ParameterizationResult& result)
{
    std::ofstream output(path);
    if (!output) throw std::runtime_error("Cannot open the engineering output JSON");
    output.imbue(std::locale::classic());
    output << std::setprecision(std::numeric_limits<double>::max_digits10)
           << "{\n  \"schema\": \"paramcad.engineering-contours\",\n  \"version\": 1,\n  \"status\": \""
           << (options ? engineeringStatus(result.failure) : "no_input_boundary") << "\",\n  \"options\": ";
    if (options) {
        const auto& engineering = *options->engineering;
        output << "{\"tolerance\":" << options->tolerance << ",\"maximum_edges\":" << options->maximumEdgesPerContour
               << ",\"spacing\":" << engineering.spacing << ",\"line_tolerance\":" << engineering.maximumLineTolerance
               << ",\"circle_tolerance\":" << engineering.circleTolerance << '}';
    } else output << "null";
    output << ",\n  \"edge_count\": " << result.edgeCount << ",\n  \"circle_count\": " << result.circleCount
           << ",\n  \"arc_count\": " << result.arcCount << ",\n  \"maximum_deviation\": " << result.maximumDeviation
           << ",\n  \"p95_deviation\": " << result.p95Deviation << ",\n  \"contours\": [";
    for (std::size_t i = 0; i < result.contours.size(); ++i) {
        if (i) output << ',';
        const auto& contour = result.contours[i];
        output << "\n    {\"outer\":";
        writeEngineeringRing(output, contour.outer);
        output << ",\"holes\":[";
        for (std::size_t j = 0; j < contour.holes.size(); ++j) {
            if (j) output << ',';
            writeEngineeringRing(output, contour.holes[j]);
        }
        output << "]}";
    }
    output << "\n  ]\n}\n";
    output.close();
    if (!output) throw std::runtime_error("Cannot finish writing the engineering output JSON");
}

int extractAndEngineer(int argc, char** argv)
{
    const contour_fitting::Options extraction{numberOption(argc, argv, 5).value_or(0), numberOption(argc, argv, 6)};
    const auto spacingOption = numberOption(argc, argv, 7);
    const auto tolerance = numberOption(argc, argv, 8);
    const auto lineTolerance = numberOption(argc, argv, 9);
    const auto circleTolerance = numberOption(argc, argv, 10);
    const double maximumEdges = numberOption(argc, argv, 11).value_or(256);
    if (maximumEdges < 1 || maximumEdges > std::numeric_limits<int>::max() ||
        std::floor(maximumEdges) != maximumEdges)
        throw std::invalid_argument("Expected a positive integer engineering edge budget");

    const auto result = contour_fitting::fitContours(readPoints(argv[2]), extraction);
    writeResult(argv[3], result);
    if (result.contours.empty()) {
        writeEngineeringResult(argv[4], std::nullopt, {});
        return 2;
    }
    const double spacing = spacingOption ? *spacingOption : boundarySpacing(result.contours);
    const double line = lineTolerance.value_or(3 * spacing);
    const double circle = circleTolerance.value_or(1.25 * spacing);
    if (!std::isfinite(spacing) || !std::isfinite(line) || !std::isfinite(circle))
        throw std::invalid_argument("Engineering spacing and tolerances must be finite");
    const contour_fitting::ParameterizationOptions options{tolerance.value_or(spacing),
        static_cast<std::size_t>(maximumEdges), true,
        contour_fitting::ParameterizationOptions::Engineering{spacing, line, circle}};
    const auto engineering = contour_fitting::parameterizeContours(result.contours, options);
    writeEngineeringResult(argv[4], options, engineering);
    return engineering.failure == contour_fitting::FitFailure::None ? 0 : 3;
}

} // namespace

int main(int argc, char** argv)
{
    const bool engineering = argc >= 2 && std::string(argv[1]) == "--engineering";
    if (engineering ? argc < 5 || argc > 12 : argc < 3 || argc > 5) {
        std::cerr << "Usage: fit_contour input.csv output.json [alpha_radius] [simplification_tolerance]\n"
                  << "       fit_contour --engineering input.csv contours.json engineering.json "
                     "[alpha] [simplification] [spacing] [tolerance] [line_tolerance] [circle_tolerance] [max_edges]\n";
        return 1;
    }
    try {
        if (engineering) return extractAndEngineer(argc, argv);
        contour_fitting::Options options;
        if (argc >= 4) options.alphaRadius = readNumber(argv[3]);
        if (argc == 5) options.simplificationTolerance = readNumber(argv[4]);
        const auto result = contour_fitting::fitContours(readPoints(argv[1]), options);
        writeResult(argv[2], result);
        if (result.contours.empty()) {
            std::cerr << "No closed contour at the requested scale\n";
            return 2;
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
