#include "Geometries/Arc.h"
#include "Geometries/CubicSpline.h"
#include "Geometries/ParamPoly3.h"
#include "Geometries/Spiral.h"
#include "Lane.h"
#include "LaneSection.h"
#include "OpenDriveMap.h"
#include "Road.h"
#include "RoadMark.h"

#include <cmath>
#include <iostream>
#include <map>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#if defined(__unix__) || defined(__APPLE__)
#include <fcntl.h>
#include <functional>
#include <unistd.h>
#endif

namespace
{
void require(bool condition, const std::string& message)
{
    if (!condition)
        throw std::runtime_error(message);
}

bool finite(const odr::Vec2D& point) { return std::isfinite(point[0]) && std::isfinite(point[1]); }
bool finite(const odr::Vec3D& point) { return std::isfinite(point[0]) && std::isfinite(point[1]) && std::isfinite(point[2]); }

double distance_to_chord(const odr::Vec2D& point, const odr::Vec2D& chord_start, const odr::Vec2D& chord_end)
{
    const double dx = chord_end[0] - chord_start[0];
    const double dy = chord_end[1] - chord_start[1];
    const double chord_length = std::hypot(dx, dy);
    if (chord_length == 0)
        return std::hypot(point[0] - chord_start[0], point[1] - chord_start[1]);
    return std::abs(dx * (chord_start[1] - point[1]) - (chord_start[0] - point[0]) * dy) / chord_length;
}

template<typename Geometry>
void verify_midpoint_error(const Geometry& geometry, const double eps)
{
    const std::set<double> samples = geometry.approximate_linear(eps);
    require(samples.size() >= 2, "geometry approximation returned fewer than two samples");
    for (auto sample = samples.begin(); std::next(sample) != samples.end(); ++sample)
    {
        const double      next_s = *std::next(sample);
        const odr::Vec2D& chord_start = geometry.get_xy(*sample);
        const odr::Vec2D& chord_end = geometry.get_xy(next_s);
        const odr::Vec2D& midpoint = geometry.get_xy(0.5 * (*sample + next_s));
        require(distance_to_chord(midpoint, chord_start, chord_end) <= eps * 1.000001, "geometry approximation exceeds eps");
    }
}

void verify_geometry_primitives()
{
    odr::Poly3 quadratic;
    quadratic.a = 0;
    quadratic.b = 4;
    quadratic.c = -1;
    require(std::abs(quadratic.get_max(0, 5) - 4.0) < 1e-12, "Poly3::get_max missed quadratic maximum");

    odr::Poly3 cubic;
    cubic.a = 0;
    cubic.b = -3;
    cubic.c = 0;
    cubic.d = 1;
    require(std::abs(cubic.get_max(-2, 2) - 2.0) < 1e-12, "Poly3::get_max missed cubic endpoint/stationary point");

    odr::Poly3 non_finite;
    non_finite.c = std::numeric_limits<double>::infinity();
    bool rejected_non_finite = false;
    try
    {
        (void)non_finite.approximate_linear(0.01, 0.0, 1.0);
    }
    catch (const std::invalid_argument&)
    {
        rejected_non_finite = true;
    }
    require(rejected_non_finite, "non-finite Poly3 coefficient was accepted");

    odr::Poly3 unbounded_sampling;
    unbounded_sampling.c = std::numeric_limits<double>::max();
    bool rejected_unbounded_sampling = false;
    try
    {
        (void)unbounded_sampling.approximate_linear(0.01, 0.0, 1.0);
    }
    catch (const std::length_error&)
    {
        rejected_unbounded_sampling = true;
    }
    require(rejected_unbounded_sampling,
            "unbounded Poly3 approximation was not capped");

    bool rejected_unbounded_arc = false;
    try
    {
        // Use a normal radius and an enormous sweep.  An enormous curvature
        // alone has a sub-epsilon radius and can legitimately be represented
        // by one chord in absolute-error terms.
        const odr::Arc unbounded_arc(0.0, 0.0, 0.0, 0.0, 1e150, 1.0);
        (void)unbounded_arc.approximate_linear(0.01);
    }
    catch (const std::length_error&)
    {
        rejected_unbounded_arc = true;
    }
    require(rejected_unbounded_arc, "unbounded arc approximation was not capped");

    verify_midpoint_error(odr::Arc(0, 0, 0, 0, 25, 0.15), 0.01);
    verify_midpoint_error(odr::Spiral(0, 0, 0, 0, 30, 0.0, 0.18), 0.01);

    const odr::Spiral constant_curvature(0, 0, 0, 0, 10, 0.1, 0.1);
    require(finite(constant_curvature.get_xy(5)), "constant-curvature spiral produced non-finite coordinates");

    const odr::ParamPoly3 normalized(0, 0, 0, 0, 10, 0, 10, 0, 0, 0, 0, 1, 0, true);
    const odr::Vec2D      normalized_mid = normalized.get_xy(5);
    require(std::abs(normalized_mid[0] - 5.0) < 1e-9 && std::abs(normalized_mid[1] - 0.25) < 1e-9,
            "normalized paramPoly3 did not use p=(s-s0)/length");

    const odr::ParamPoly3 arc_length_range(0, 0, 0, 0, 10, 0, 1, 0, 0, 0, 0, 0, 0, false);
    require(std::abs(arc_length_range.get_xy(5)[0] - 5.0) < 1e-9, "arcLength paramPoly3 parameter scaling is incorrect");
}

void verify_lane_boundaries()
{
    odr::LaneSection section("r", 0);
    section.id_to_lane.emplace(0, odr::Lane("r", 0, 0, false, "none"));
    section.id_to_lane.emplace(-1, odr::Lane("r", 0, -1, false, "driving"));
    section.id_to_lane.emplace(-2, odr::Lane("r", 0, -2, false, "driving"));
    section.id_to_lane.at(0).outer_border.s0_to_poly[0] = odr::Poly3(0, 0, 0, 0, 0);
    section.id_to_lane.at(-1).outer_border.s0_to_poly[0] = odr::Poly3(0, -3, 0, 0, 0);
    section.id_to_lane.at(-2).outer_border.s0_to_poly[0] = odr::Poly3(0, -3, 0, 0, 0);
    require(section.get_lane_id(0, -3) == -1, "zero-width boundary did not select the inner lane");
    require(section.get_lane_id(0, -4) == -2, "point beyond a zero-width boundary did not select the outer lane");

    odr::Lane roadmark_lane("r", 0, -1, false, "driving");
    odr::RoadMarkGroup group("r", 0, -1, 0.12, 0, 0, "broken", "standard", "white", "", "both");
    group.roadmark_lines.emplace("r", 0, -1, 0, 0.12, 2, 2, 0, 0, "", "none");
    roadmark_lane.roadmark_groups.emplace(group);
    const std::vector<odr::RoadMark> marks = roadmark_lane.get_roadmarks(1, 5.2);
    require(marks.size() == 2, "partial road-mark query returned an unexpected dash count");
    require(marks.front().s_start == 1 && marks.front().s_end == 2, "first road-mark dash was not clipped to query start");
    require(marks.back().s_start == 4 && std::abs(marks.back().s_end - 5.2) < 1e-12, "last road-mark dash crossed query end");
}

void verify_border_fixture(const std::string& root)
{
    odr::OpenDriveMap map(root + "/tests/data/parser_border_only.xodr");
    require(map.is_valid(), "border fixture did not parse");
    const odr::Road& road = map.id_to_road.at("border");
    const odr::LaneSection& section = road.s_to_lanesection.begin()->second;
    require(section.id_to_lane.at(1).outer_border.get(5) == 3, "border-only lane 1 outer border is incorrect");
    require(section.id_to_lane.at(2).outer_border.get(5) == 7, "border-only lane 2 outer border is incorrect");
    require(section.id_to_lane.at(-1).outer_border.get(5) == -4, "width did not take precedence over border");
    require(section.id_to_lane.at(-2).outer_border.get(5) == -8, "negative border-only lane outer border is incorrect");
}

void verify_reference_validation(const std::string& root)
{
#if defined(__unix__) || defined(__APPLE__)
    const std::string fixture = root + "/tests/data/parser_reference_validation.xodr";
    const odr::OpenDriveMap valid(fixture);
    require(valid.is_valid(), "reference validation fixture did not parse: " + valid.get_parse_error());

    const auto reject_mutation = [&fixture](
        const std::function<void(pugi::xml_document&)>& mutate,
        const std::string& expected_error) {
        pugi::xml_document document;
        require(document.load_file(fixture.c_str()), "could not load mutation fixture");
        mutate(document);
        char path[] = "/tmp/newmap-parser-validation-XXXXXX";
        const int fd = mkstemp(path);
        require(fd >= 0, "could not allocate parser mutation path");
        close(fd);
        require(document.save_file(path), "could not save parser mutation fixture");
        const odr::OpenDriveMap map(path);
        unlink(path);
        require(!map.is_valid(), "invalid parser mutation was accepted: " + expected_error);
        require(map.get_parse_error().find(expected_error) != std::string::npos,
                "unexpected parser mutation error: " + map.get_parse_error());
    };

    reject_mutation([](pugi::xml_document& document) {
        document.child("OpenDRIVE").child("road").attribute("length").set_value("10oops");
    }, "length");
    reject_mutation([](pugi::xml_document& document) {
        document.child("OpenDRIVE").child("road").child("elevationProfile").child("elevation").attribute("a").set_value("nan");
    }, "profile polynomial");
    reject_mutation([](pugi::xml_document& document) {
        pugi::xml_node road = document.child("OpenDRIVE").child("road");
        road.child("elevationProfile").append_copy(road.child("elevationProfile").child("elevation"));
    }, "duplicate profile polynomial");
    reject_mutation([](pugi::xml_document& document) {
        document.child("OpenDRIVE").child("road").child("lanes").child("laneSection").child("right").child("lane").child("roadMark").child("type").child("line").attribute("length").set_value("nan");
    }, "roadMark line");
    reject_mutation([](pugi::xml_document& document) {
        pugi::xml_node lane = document.child("OpenDRIVE").child("road").child("lanes").child("laneSection").child("right").child("lane");
        lane.append_copy(lane.child("roadMark"));
    }, "duplicate roadMark sOffset");
    reject_mutation([](pugi::xml_document& document) {
        pugi::xml_node profile = document.child("OpenDRIVE").child("road").append_child("lateralProfile");
        pugi::xml_node crossfall = profile.append_child("crossfall");
        crossfall.append_attribute("s").set_value("0");
        crossfall.append_attribute("a").set_value("0");
        crossfall.append_attribute("b").set_value("0");
        crossfall.append_attribute("c").set_value("0");
        crossfall.append_attribute("d").set_value("0");
        crossfall.append_attribute("side").set_value("middle");
    }, "invalid crossfall side");
    reject_mutation([](pugi::xml_document& document) {
        document.child("OpenDRIVE").child("road").child("signals").child("signal").attribute("t").set_value("oops");
    }, "numeric attribute 't'");
    reject_mutation([](pugi::xml_document& document) {
        document.child("OpenDRIVE").child("junction").child("controller").attribute("sequence").set_value("-1");
    }, "invalid sequence");
    reject_mutation([](pugi::xml_document& document) {
        document.child("OpenDRIVE").child("junction").child("connection").child("laneLink").attribute("from").set_value("-2");
    }, "missing incoming lane");
    reject_mutation([](pugi::xml_document& document) {
        pugi::xml_node road = document.child("OpenDRIVE").child("road");
        pugi::xml_node successor = road.child("link").child("successor");
        successor.attribute("elementType").set_value("road");
        successor.attribute("elementId").set_value("2");
        successor.append_attribute("contactPoint").set_value("start");
        road.child("lanes").child("laneSection").child("right").child("lane").child("link").append_child("successor").append_attribute("id").set_value("-2");
    }, "references missing lane");
#else
    (void)root;
#endif
}

void verify_empty_and_invalid_maps(const std::string& root)
{
    odr::OpenDriveMap empty(root + "/tests/data/parser_empty.xodr");
    require(empty.is_valid() && empty.id_to_road.empty(), "well-formed empty OpenDRIVE should remain queryable");
    require(empty.get_routing_graph().edges.empty(), "empty OpenDRIVE produced routing edges");
    require(empty.get_road_network_mesh(0.1).get_mesh().vertices.empty(), "empty OpenDRIVE produced mesh vertices");

    odr::OpenDriveMap malformed(root + "/zhidao.xodr");
    require(!malformed.is_valid(), "malformed zhidao.xodr was silently accepted");
    require(!malformed.get_parse_error().empty() && malformed.id_to_road.empty(), "malformed XML did not expose parse failure atomically");
    require(malformed.get_routing_graph().edges.empty(), "malformed XML produced routing edges");

    odr::OpenDriveMap missing(root + "/tests/data/does-not-exist.xodr");
    require(!missing.is_valid() && !missing.get_parse_error().empty(), "missing file was not reported as invalid");

    odr::OpenDriveMap semantic_gap(root + "/tests/data/parser_semantic_gap.xodr");
    require(!semantic_gap.is_valid(),
            "reference-line coverage gap was silently accepted");
    require(semantic_gap.get_parse_error().find("do not cover") !=
                std::string::npos,
            "semantic parse failure did not explain the uncovered road extent");

    odr::OpenDriveMap duplicate_id(
        root + "/tests/data/parser_duplicate_id.xodr");
    require(!duplicate_id.is_valid(),
            "duplicate required road id was silently renamed and accepted");
    require(duplicate_id.id_to_road.size() == 1 &&
                duplicate_id.id_to_road.count("1") == 1 &&
                duplicate_id.id_to_road.count("1_dup") == 0,
            "duplicate road id manufactured a synthetic OpenDRIVE identity");

    odr::OpenDriveMap duplicate_geometry(
        root + "/tests/data/parser_duplicate_geometry.xodr");
    require(!duplicate_geometry.is_valid(),
            "duplicate planView geometry was skipped into a different, valid-looking model");

    odr::OpenDriveMap duplicate_lanesection(
        root + "/tests/data/parser_duplicate_lanesection.xodr");
    require(!duplicate_lanesection.is_valid(),
            "duplicate laneSection was skipped into a different, valid-looking model");

    odr::OpenDriveMap invalid_lane_numeric(
        root + "/tests/data/parser_invalid_lane_numeric.xodr");
    require(!invalid_lane_numeric.is_valid(),
            "non-numeric required lane width was silently converted to zero");
}

void verify_sample_maps(const std::string& root)
{
    const std::map<std::string, std::size_t> expected_roads = {{"1111.xodr", 1},
                                                               {"1126.xodr", 31},
                                                               {"2222.xodr", 1},
                                                               {"4444.xodr", 1},
                                                               {"5555.xodr", 9},
                                                               {"Crossing8Course.xodr", 18},
                                                               {"SHIZI.xodr", 31},
                                                               {"xingche1.xodr", 16}};

    std::cout << "sample,roads,geometries,lane_sections,lanes,signals,mesh_vertices,routing_edges,status\n";
    for (const auto& sample : expected_roads)
    {
        odr::OpenDriveMap map(root + "/" + sample.first);
        require(map.is_valid(), sample.first + " failed XML parsing: " + map.get_parse_error());
        require(map.id_to_road.size() == sample.second, sample.first + " road count changed");

        std::size_t geometry_count = 0;
        std::size_t lane_section_count = 0;
        std::size_t lane_count = 0;
        std::size_t signal_count = 0;
        for (const auto& road_entry : map.id_to_road)
        {
            const odr::Road& road = road_entry.second;
            require(road.length > 0 && !road.ref_line.s0_to_geometry.empty(), sample.first + " contains unusable road geometry");
            require(!road.s_to_lanesection.empty(), sample.first + " contains road without a usable lane section");
            const std::set<double> samples = road.ref_line.approximate_linear(0.2, 0, road.length);
            require(samples.size() >= 2 && finite(road.ref_line.get_xyz(0)) && finite(road.ref_line.get_xyz(road.length)),
                    sample.first + " reference line is not finite/covered");

            geometry_count += road.ref_line.s0_to_geometry.size();
            lane_section_count += road.s_to_lanesection.size();
            signal_count += road.id_to_signal.size();
            for (const auto& section_entry : road.s_to_lanesection)
            {
                const odr::LaneSection& section = section_entry.second;
                require(section.id_to_lane.find(0) != section.id_to_lane.end(), sample.first + " lane section lost center lane");
                lane_count += section.id_to_lane.size();
                for (const auto& lane_entry : section.id_to_lane)
                    require(std::isfinite(lane_entry.second.outer_border.get(section.s0)), sample.first + " lane border is non-finite");
            }
        }

        const odr::RoadNetworkMesh network_mesh = map.get_road_network_mesh(0.2);
        const odr::Mesh3D          combined_mesh = network_mesh.get_mesh();
        for (const odr::Vec3D& vertex : combined_mesh.vertices)
            require(finite(vertex), sample.first + " generated a non-finite mesh vertex");
        const odr::RoutingGraph routing_graph = map.get_routing_graph();
        for (const odr::RoutingGraphEdge& edge : routing_graph.edges)
            require(std::isfinite(edge.weight) && edge.weight >= 0, sample.first + " generated invalid routing edge weight");

        std::cout << sample.first << ',' << map.id_to_road.size() << ',' << geometry_count << ',' << lane_section_count << ',' << lane_count << ','
                  << signal_count << ',' << combined_mesh.vertices.size() << ',' << routing_graph.edges.size() << ",ok\n";
    }

    odr::OpenDriveMap curved(root + "/Crossing8Course.xodr");
    const odr::Road& curved_road = curved.id_to_road.begin()->second;
    const odr::Lane& curved_lane = curved_road.s_to_lanesection.begin()->second.id_to_lane.begin()->second;
    require(curved_road.approximate_lane_border_linear(curved_lane, 0.02, false) ==
                curved_road.approximate_lane_border_linear(curved_lane,
                                                           curved_lane.key.lanesection_s0,
                                                           curved_road.get_lanesection_end(curved_lane.key.lanesection_s0),
                                                           0.02,
                                                           false),
            "lane-border convenience overload did not forward eps/outer correctly");
}
} // namespace

int main(int argc, char** argv)
{
    try
    {
        const std::string root = argc > 1 ? argv[1] : ".";
        verify_geometry_primitives();
        verify_lane_boundaries();
        verify_border_fixture(root);
        verify_reference_validation(root);
        verify_empty_and_invalid_maps(root);
        verify_sample_maps(root);
        std::cout << "parser_core_test: PASS\n";
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "parser_core_test: FAIL: " << error.what() << '\n';
        return 1;
    }
}
