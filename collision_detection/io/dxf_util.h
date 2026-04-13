#pragma once

#include <iostream>
#include <vector>
#include <string>
#include <algorithm>
#include <libdxfrw.h>
#include <nlohmann/json.hpp>
#include <numbers>

#include "io/ext_repr.h"

constexpr float JOIN_EPSILON = 0.01f;   // Tolerance for snapping endpoints
constexpr float JOIN_EPSILON_SQ = JOIN_EPSILON * JOIN_EPSILON;
constexpr int ARC_SAMPLES = 12;         // Segments per 90 degrees of arc

// Helper: Calculate signed area to determine winding order and size
float calculateArea(const ExtSPolygon& poly) {
    float area = 0.0f;
    for (size_t i = 0; i < poly.vertices.size(); ++i) {
        auto [x1, y1] = poly.vertices[i];
        auto [x2, y2] = poly.vertices[(i + 1) % poly.vertices.size()];
        area += (x1 * y2 - x2 * y1);
    }
    return area / 2.0f;
}

float get_dist(std::pair<float, float> p1, std::pair<float, float> p2) {
    float dx = p1.first - p2.first;
    float dy = p1.second - p2.second;
    return dx * dx + dy * dy;
}

struct RawSegment {
    std::pair<float, float> start, end;
};

std::vector<ExtSPolygon> stitchSegments(std::vector<RawSegment>& segments) {
    std::vector<ExtSPolygon> loops;
    std::vector<bool> used(segments.size(), false);

    for (size_t i = 0; i < segments.size(); ++i) {
        if (used[i]) continue;

        ExtSPolygon current_loop({ segments[i].start, segments[i].end });
        used[i] = true;

        bool added;
        do {
            added = false;
            std::pair<float, float> tip = current_loop.vertices.back();

            for (size_t j = 0; j < segments.size(); ++j) {
                if (used[j]) continue;

                // Try matching start or end (allowing for reversed segments)
                if (get_dist(tip, segments[j].start) < JOIN_EPSILON_SQ) {
                    current_loop.vertices.push_back(segments[j].end);
                    used[j] = true;
                    added = true;
                }
                else if (get_dist(tip, segments[j].end) < JOIN_EPSILON_SQ) {
                    current_loop.vertices.push_back(segments[j].start);
                    used[j] = true;
                    added = true;
                }

                if (added) {
                    tip = current_loop.vertices.back();
                    // Check if we closed the loop
                    if (get_dist(tip, current_loop.vertices.front()) < JOIN_EPSILON_SQ) {
                        current_loop.vertices.pop_back(); // Remove redundant end point
                        loops.push_back(std::move(current_loop));
                        added = false; // Break inner loop to finalize this polygon
                        goto next_chain;
                    }
                }
            }
        } while (added);
        if (!added) {
            if (get_dist(current_loop.vertices.back(), current_loop.vertices.front()) >= JOIN_EPSILON_SQ) {
                std::cout << "Warning: Not closed shape detected!\n";
                for (const auto& v : current_loop.vertices) {
                    std::cout << v.first << ", " << v.second << std::endl;
                }
            }
        }
    next_chain:;
    }
    return loops;
}

void flatten_bulge(ExtSPolygon& poly, std::pair<float, float> p1, std::pair<float, float> p2, double bulge) {
    if (std::abs(bulge) < 1e-6) return;

    // Bulge math: bulge = tan(theta/4)
    float angle = static_cast<float>(4.0 * std::atan(std::abs(bulge)));
    float chord_len_sq = get_dist(p1, p2);
    float chord_len = std::sqrt(chord_len_sq);
    if (chord_len < 1e-6f) return;
    float radius = chord_len / (2.0 * std::sin(angle / 2.0));
    
    // Find arc center
    float mid_x = (p1.first + p2.first) / 2.0;
    float mid_y = (p1.second + p2.second) / 2.0;
    float d_to_center = std::sqrt(std::max(0.0f, radius * radius - 0.25f * chord_len_sq));

    float dx = (p2.first - p1.first) / chord_len;
    float dy = (p2.second - p1.second) / chord_len;
    float nx = -dy; // Normal vector
    float ny = dx;

    if (bulge < 0) { nx = -nx; ny = -ny; } // Reverse normal for negative bulge

    float cx = mid_x + nx * d_to_center;
    float cy = mid_y + ny * d_to_center;

    float start_ang = std::atan2(p1.second - cy, p1.first - cx);
    float end_ang = std::atan2(p2.second - cy, p2.first - cx);

    // Adjust angles for direction
    if (bulge > 0 && end_ang < start_ang) end_ang += 2.0 * std::numbers::pi_v<float>;
    if (bulge < 0 && end_ang > start_ang) end_ang -= 2.0 * std::numbers::pi_v<float>;

    size_t steps = static_cast<size_t>(std::max(2.0, std::abs(end_ang - start_ang) / (std::numbers::pi_v<float> / 2.0) * ARC_SAMPLES));
    poly.vertices.reserve(steps + 1);
    for (int i = 1; i < steps; ++i) {
        double a = start_ang + (end_ang - start_ang) * (double)i / steps;
        poly.vertices.push_back({ static_cast<float>(cx + radius * std::cos(a)),
                                  static_cast<float>(cy + radius * std::sin(a)) });
    }
}

//evaluate a NURBS/B-Spline point at parameter u
std::pair<float, float> evaluateSpline(const DRW_Spline* data, double u) {
    int p = data->degree;
    const auto& U = data->knotslist;

    // 1. Find the knot span 'k' such that U[k] <= u < U[k+1]
    int k = p;
    for (int i = p; i < data->nknots - 1; ++i) {
        if (u >= U[i] && u < U[i + 1]) {
            k = i;
            break;
        }
        if (u == U[data->nknots - 1 - p]) {
            k = data->nknots - p - 2;
        }
    }

    // 2. Initialize temporary points with weights (Rational Spline check)
    std::vector<std::array<double, 3>> d(p + 1);

    for (int j = 0; j <= p; ++j) {
        int idx = std::clamp(k - p + j, 0, data->ncontrol - 1);
        double w = (idx < (int)data->weightlist.size()) ? data->weightlist[idx] : 1.0;

        d[j][0] = data->controllist[idx]->x * w;
        d[j][1] = data->controllist[idx]->y * w;
        d[j][2] = w;
    }

    // 3. De Boor's recursion
    for (int r = 1; r <= p; ++r) {
        for (int j = p; j >= r; --j) {
            double denom = U[k + 1 + j - r] - U[k - p + j];
            double alpha = (denom != 0.0) ? (u - U[k - p + j]) / denom : 0.0;

            for (int c = 0; c < 3; ++c)
                d[j][c] = (1.0 - alpha) * d[j - 1][c] + alpha * d[j][c];
        }
    }

    // 4. Divide by weight (Homogeneous coordinate)
    double w = d[p][2];
    if (std::abs(w) < 1e-12) return { 0.0f, 0.0f };

    return {
        static_cast<float>(d[p][0] / w),
        static_cast<float>(d[p][1] / w)
    };
}

// DXF Interface implementation
class DxfToPolygonReader : public DRW_Interface {
public:
    std::vector<RawSegment> raw_segments;

    // We focus on LWPolylines (Modern 2D polylines)
    void addLWPolyline(const DRW_LWPolyline& pl) override {
        const size_t n = pl.vertlist.size();
        raw_segments.reserve(n);
        for (size_t i = 0; i < n; ++i) {
            size_t next_idx = (i + 1) % n;
            if (i == n - 1 && !(pl.flags & 1)) break; // Skip wrap if not closed

            std::pair<float, float> p1 = { (float)pl.vertlist[i]->x, (float)pl.vertlist[i]->y };
            std::pair<float, float> p2 = { (float)pl.vertlist[next_idx]->x, (float)pl.vertlist[next_idx]->y };

            if (pl.vertlist[i]->bulge != 0) {
                ExtSPolygon arc;
                arc.vertices.push_back(p1);
                flatten_bulge(arc, p1, p2, pl.vertlist[i]->bulge);
                arc.vertices.push_back(p2);
                raw_segments.reserve(raw_segments.size() + arc.vertices.size() - 1);
                for (size_t k = 0; k < arc.vertices.size() - 1; ++k) {
                    raw_segments.push_back({ arc.vertices[k], arc.vertices[k + 1] });
                }
            }
            else {
                raw_segments.push_back({ p1, p2 });
            }
        }
    }

    // Support for legacy Polylines
    void addPolyline(const DRW_Polyline& pl) override {
        const size_t n = pl.vertlist.size();
        for (size_t i = 0; i < n; ++i) {
            size_t next_idx = (i + 1) % n;
            if (i == n - 1 && !(pl.flags & 1)) break; // Skip wrap if not closed
            std::pair<float, float> p1 = { (float)pl.vertlist[i]->basePoint.x, (float)pl.vertlist[i]->basePoint.y };
            std::pair<float, float> p2 = { (float)pl.vertlist[next_idx]->basePoint.x, (float)pl.vertlist[next_idx]->basePoint.y };

            if (pl.vertlist[i]->bulge != 0) {
                ExtSPolygon arc;
                arc.vertices.push_back(p1);
                flatten_bulge(arc, p1, p2, pl.vertlist[i]->bulge);
                arc.vertices.push_back(p2);
                raw_segments.reserve(raw_segments.capacity() + arc.vertices.size() - 1);
                for (size_t k = 0; k < arc.vertices.size() - 1; ++k) {
                    raw_segments.push_back({ arc.vertices[k], arc.vertices[k + 1] });
                }
            }
            else {
                raw_segments.push_back({ p1, p2 });
            }
        }
    }

    void addLine(const DRW_Line& l) override {
        // Ignore Paper Space (space 0 = Model, 1 = Paper/Layout)
        //if (l.space != 0) return;
        raw_segments.push_back({
            {(float)l.basePoint.x, (float)l.basePoint.y},
            {(float)l.secPoint.x, (float)l.secPoint.y}
            });
    }

    void addArc(const DRW_Arc& data) override {
        float start = data.staangle;// *std::numbers::pi_v<float> / 180.0f;
        float end = data.endangle;// *std::numbers::pi_v<float> / 180.0f;
        if (end < start) end += 2 * std::numbers::pi_v<float>;

        int steps = std::max(2, static_cast<int>(std::abs(end - start) / (std::numbers::pi_v<float> / 2.0) * ARC_SAMPLES));

        std::pair<float, float> prev_p = {
            (float)(data.basePoint.x + data.radious * std::cos(start)),
            (float)(data.basePoint.y + data.radious * std::sin(start))
        };

        for (int i = 1; i <= steps; ++i) {
            float t = start + (end - start) * (float(i) / steps);
            std::pair<float, float> curr_p = {
                (float)(data.basePoint.x + data.radious * std::cos(t)),
                (float)(data.basePoint.y + data.radious * std::sin(t))
            };
            raw_segments.push_back({ prev_p, curr_p });
            prev_p = curr_p;
        }
    }

    void addSpline(const DRW_Spline* data) override {
        if (data->ncontrol < data->degree + 1) return;

        // Determine parameter range from knots
        // Standard NURBS knots range from U[p] to U[m-p]
        double u_start = data->knotslist[data->degree];
        double u_end = data->knotslist[data->nknots - 1 - data->degree];

        // Sampling density: 4-8 segments per control point is usually enough for nesting
        int segments_count = data->ncontrol * 8;

        std::pair<float, float> prev_p = evaluateSpline(data, u_start);

        for (int i = 1; i <= segments_count; ++i) {
            double u = u_start + (u_end - u_start) * (double(i) / segments_count);

            // Clamp u slightly to avoid out-of-bounds due to precision
            if (u >= u_end) u = u_end - 1e-9;

            std::pair<float, float> curr_p = evaluateSpline(data, u);

            raw_segments.push_back({ prev_p, curr_p });
            prev_p = curr_p;
        }

        // If the spline is flagged as closed, ensure the last point snaps to the first
        if (data->flags & 1) {
            std::pair<float, float> first_p = evaluateSpline(data, u_start);
            if (get_dist(prev_p, first_p) > JOIN_EPSILON_SQ) {
                raw_segments.push_back({ prev_p, first_p });
            }
        }
    }

    // Ignored entities for 2D nesting
    void addCircle(const DRW_Circle&) override {}
    void addText(const DRW_Text&) override {}
    
    // ... implement other stubs as needed ...
    void addEllipse(const DRW_Ellipse& data) override {}
    void addHeader(const DRW_Header*) override {}
    void addLType(const DRW_LType&) override {}
    void addLayer(const DRW_Layer&) override {}
    void addDimStyle(const DRW_Dimstyle&) override {}
    void addVport(const DRW_Vport&) override {}
    void addTextStyle(const DRW_Textstyle&) override {}
    void addBlock(const DRW_Block&) override {}
    void endBlock() override {}
    void addInsert(const DRW_Insert&) override {}
    void addMText(const DRW_MText&) override {}
    void addDimAlign(const DRW_DimAligned*) override {}
    void addDimLinear(const DRW_DimLinear*) override {}
    void addDimRadial(const DRW_DimRadial*) override {}
    void addDimDiametric(const DRW_DimDiametric*) override {}
    void addDimAngular(const DRW_DimAngular*) override {}
    void addDimAngular3P(const DRW_DimAngular3p*) override {}
    void addDimOrdinate(const DRW_DimOrdinate*) override {}
    void addLeader(const DRW_Leader*) override {}
    void addHatch(const DRW_Hatch*) override {}
    void addViewport(const DRW_Viewport&) override {}
    void addImage(const DRW_Image*) override {}
    void linkImage(const DRW_ImageDef*) override {}

    void addAppId(const DRW_AppId& data) override {}
    void addComment(const char* comment)override {}
    

    void addXline(const DRW_Xline& data) override {}
    void addKnot(const DRW_Entity& data) override {}
    void addTrace(const DRW_Trace& data) override {}
    void add3dFace(const DRW_3Dface& data) override {}
    void addSolid(const DRW_Solid& data) override {}
    void addPlotSettings(const DRW_PlotSettings* data) override {}
    void setBlock(const int handle) override {}
    void addPoint(const DRW_Point& data) override {}
    void addRay(const DRW_Ray& data) override {}
    void writeHeader(DRW_Header& data) override {}
    void writeBlocks() override {}
    void writeBlockRecords() override {}
    void writeEntities() override {}
    void writeLTypes() override {}
    void writeLayers() override {}
    void writeTextstyles() override {}
    void writeVports() override {}
    void writeDimstyles() override {}
    void writeObjects() override {}
    void writeAppId() override {}
};

// Main Import Function
ExtPolygon importDxf(const std::string& filename) {
    dxfRW dxf(filename.c_str());
    DxfToPolygonReader reader;

    if (!dxf.read(&reader, true)) {
        throw std::runtime_error("Failed to read DXF file");
    }

    std::vector<ExtSPolygon> all_loops = stitchSegments(reader.raw_segments);
    if (all_loops.empty()) return {};

    // Logic to distinguish Outer from Inner:
    // Sort by absolute area descending. Largest is usually the boundary.
    std::sort(all_loops.begin(), all_loops.end(), [](const auto& a, const auto& b) {
        return std::abs(calculateArea(a)) > std::abs(calculateArea(b));
        });

    // Simplest heuristic for a single nested shape:
    // First loop is outer, all others are holes.
    ExtPolygon poly;
    poly.outer = std::move(all_loops[0]);

    if (all_loops.size() > 1) {
        const size_t n = all_loops.size();
        poly.inner.reserve(n - 1);
        for (size_t i = 1; i < n; ++i) {
            poly.inner.push_back(std::move(all_loops[i]));
        }
    }
    
    return poly;
}