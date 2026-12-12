// Unit tests for the pure helpers extracted from the legacy application
// (MainCode/include/LegacyValueParsing.h).

#include "LegacyValueParsing.h"
#include "TestSupport.h"

#include <cstring>
#include <limits>
#include <string>

using namespace newmap::legacy;

namespace
{
void test_parse_strict_legacy_int()
{
    int value = -999;
    CHECK(parse_strict_legacy_int("42", value) && value == 42);
    CHECK(parse_strict_legacy_int("-7", value) && value == -7);
    CHECK(parse_strict_legacy_int("+5", value) && value == 5);
    CHECK(parse_strict_legacy_int("0", value) && value == 0);
    CHECK(parse_strict_legacy_int("007", value) && value == 7);
    CHECK(parse_strict_legacy_int(std::string("123"), value) && value == 123);

    const int int_max = std::numeric_limits<int>::max();
    const int int_min = std::numeric_limits<int>::min();
    CHECK(parse_strict_legacy_int("2147483647", value) && value == int_max);
    CHECK(parse_strict_legacy_int("-2147483648", value) && value == int_min);

    // Every rejected input must leave the output untouched.
    value = 1234;
    const char* bad_inputs[] = {nullptr,       "",           "+",          "-",
                                "1a",          "a1",         " 1",         "1 ",
                                "1.0",         "1e3",        "0x10",       "--1",
                                "2147483648",  "-2147483649", "99999999999999999999"};
    for (const char* text : bad_inputs)
    {
        CHECK(!parse_strict_legacy_int(text, value));
        CHECK(value == 1234);
    }
    CHECK(!parse_strict_legacy_int(std::string(), value));
    CHECK(value == 1234);
}

void test_encode_legacy_lane_id()
{
    int encoded = 0;
    CHECK(encode_legacy_lane_id(3, -1, 10, encoded) && encoded == 29);
    CHECK(encode_legacy_lane_id(0, 2, 10, encoded) && encoded == 2);
    CHECK(encode_legacy_lane_id(5, 1, 100, encoded) && encoded == 501);
    CHECK(encode_legacy_lane_id(-2, -3, 10, encoded) && encoded == -23);

    encoded = 77;
    const int int_max = std::numeric_limits<int>::max();
    const int int_min = std::numeric_limits<int>::min();
    CHECK(!encode_legacy_lane_id(int_max, 1, 10, encoded));
    CHECK(!encode_legacy_lane_id(int_min, -1, 10, encoded));
    CHECK(!encode_legacy_lane_id(int_max / 10 + 1, 0, 10, encoded));
    CHECK(encoded == 77); // untouched on overflow
    // Exact boundary still fits.
    CHECK(encode_legacy_lane_id(0, int_max, 10, encoded) && encoded == int_max);
    CHECK(encode_legacy_lane_id(0, int_min, 10, encoded) && encoded == int_min);
}

void test_parse_strict_finite_double()
{
    double value = -1.0;
    CHECK(parse_strict_finite_double("1.5", value) && value == 1.5);
    CHECK(parse_strict_finite_double("-2e3", value) && value == -2000.0);
    CHECK(parse_strict_finite_double("0", value) && value == 0.0);
    CHECK(parse_strict_finite_double(".5", value) && value == 0.5);

    value = 42.0;
    const char* bad_inputs[] = {nullptr, "", "abc", "1.5x", "1.5 ", "nan", "NaN",
                                "inf",   "-inf", "1e999", "-1e999", "--1"};
    for (const char* text : bad_inputs)
    {
        CHECK(!parse_strict_finite_double(text, value));
        CHECK(value == 42.0);
    }
}

void test_parse_speed_kmh()
{
    double kmh = 0.0;
    CHECK(parse_speed_kmh("10", "m/s", kmh));
    CHECK_NEAR(kmh, 36.0, 1e-9);
    // OpenDRIVE default unit is m/s.
    CHECK(parse_speed_kmh("10", nullptr, kmh));
    CHECK_NEAR(kmh, 36.0, 1e-9);
    CHECK(parse_speed_kmh("10", "", kmh));
    CHECK_NEAR(kmh, 36.0, 1e-9);
    CHECK(parse_speed_kmh("50", "km/h", kmh));
    CHECK_NEAR(kmh, 50.0, 1e-9);
    CHECK(parse_speed_kmh("30", "mph", kmh));
    CHECK_NEAR(kmh, 30 * 1.609344, 1e-9);
    CHECK(parse_speed_kmh("0.5", "m/s", kmh));
    CHECK_NEAR(kmh, 1.8, 1e-9);

    kmh = 123.0;
    CHECK(!parse_speed_kmh("0", "km/h", kmh));       // non-positive
    CHECK(!parse_speed_kmh("-5", "km/h", kmh));
    CHECK(!parse_speed_kmh("10", "knots", kmh));     // unknown unit
    CHECK(!parse_speed_kmh("10", "KM/H", kmh));      // units are case sensitive
    CHECK(!parse_speed_kmh("fast", "km/h", kmh));
    CHECK(!parse_speed_kmh("nan", "km/h", kmh));
    CHECK(!parse_speed_kmh(nullptr, "km/h", kmh));
    CHECK(!parse_speed_kmh("1e308", "m/s", kmh));    // would overflow to inf

    // Wrapper over odr::SpeedRecord.
    CHECK(parse_road_speed_kmh(odr::SpeedRecord("20", "m/s"), kmh));
    CHECK_NEAR(kmh, 72.0, 1e-9);
    CHECK(parse_road_speed_kmh(odr::SpeedRecord("80", "km/h"), kmh));
    CHECK_NEAR(kmh, 80.0, 1e-9);
    CHECK(!parse_road_speed_kmh(odr::SpeedRecord("", "km/h"), kmh));
    CHECK(!parse_road_speed_kmh(odr::SpeedRecord("20", "furlongs"), kmh));
}

void test_copy_fixed_string()
{
    char buffer[8];
    std::memset(buffer, 'x', sizeof(buffer));
    copy_fixed_string(buffer, "abc");
    CHECK(std::string(buffer) == "abc");
    for (std::size_t i = 3; i < sizeof(buffer); ++i)
        CHECK(buffer[i] == '\0'); // tail is zero filled, no stale bytes

    // Truncates and always NUL terminates.
    copy_fixed_string(buffer, "0123456789");
    CHECK(std::string(buffer) == "0123456");
    CHECK(buffer[7] == '\0');

    // Exactly N - 1 characters fit.
    copy_fixed_string(buffer, "abcdefg");
    CHECK(std::string(buffer) == "abcdefg");

    copy_fixed_string(buffer, "");
    CHECK(buffer[0] == '\0');

    char one[1];
    one[0] = 'x';
    copy_fixed_string(one, "abc");
    CHECK(one[0] == '\0');

    // Embedded NUL in std::string is copied byte-wise.
    char nul_buffer[4];
    copy_fixed_string(nul_buffer, std::string("a\0b", 3));
    CHECK(nul_buffer[0] == 'a' && nul_buffer[1] == '\0' && nul_buffer[2] == 'b');
}

odr::Lane make_lane(int id)
{
    return odr::Lane("r", 0.0, id, false, "driving");
}

void test_get_effective_lane_width()
{
    using namespace odr;

    LaneSection section("r", 0.0);

    // width takes precedence over border.
    Lane with_width = make_lane(-1);
    with_width.lane_width.s0_to_poly[0.0] = Poly3(0.0, 3.5, 0.0, 0.0, 0.0);
    with_width.lane_border.s0_to_poly[0.0] = Poly3(0.0, 9.0, 0.0, 0.0, 0.0);
    CubicSpline result = get_effective_lane_width(section, with_width);
    CHECK(!result.empty());
    CHECK_NEAR(result.get(5.0), 3.5, 1e-12);

    // Lane 0 never has a width.
    Lane center = make_lane(0);
    center.lane_border.s0_to_poly[0.0] = Poly3(0.0, 1.0, 0.0, 0.0, 0.0);
    CHECK(get_effective_lane_width(section, center).empty());

    // No width and no border -> empty.
    CHECK(get_effective_lane_width(section, make_lane(-1)).empty());

    // Border only, right side: outer borders are absolute (negative) t values.
    Lane right_inner = make_lane(-1);
    right_inner.outer_border.s0_to_poly[0.0] = Poly3(0.0, -3.0, 0.0, 0.0, 0.0);
    Lane right_outer = make_lane(-2);
    right_outer.lane_border.s0_to_poly[0.0] = Poly3(0.0, -6.0, 0.0, 0.0, 0.0);
    right_outer.outer_border.s0_to_poly[0.0] = Poly3(0.0, -6.0, 0.0, 0.0, 0.0);
    section.id_to_lane.emplace(-1, right_inner);
    section.id_to_lane.emplace(-2, right_outer);
    result = get_effective_lane_width(section, right_outer);
    CHECK(!result.empty());
    CHECK_NEAR(result.get(1.0), 3.0, 1e-9);

    // Border only, left side.
    Lane left_inner = make_lane(1);
    left_inner.outer_border.s0_to_poly[0.0] = Poly3(0.0, 3.0, 0.0, 0.0, 0.0);
    Lane left_outer = make_lane(2);
    left_outer.lane_border.s0_to_poly[0.0] = Poly3(0.0, 7.0, 0.0, 0.0, 0.0);
    left_outer.outer_border.s0_to_poly[0.0] = Poly3(0.0, 7.0, 0.0, 0.0, 0.0);
    section.id_to_lane.emplace(1, left_inner);
    section.id_to_lane.emplace(2, left_outer);
    result = get_effective_lane_width(section, left_outer);
    CHECK(!result.empty());
    CHECK_NEAR(result.get(1.0), 4.0, 1e-9);

    // Border-only lane whose inner neighbour is missing: no invented value.
    LaneSection lonely("r", 0.0);
    Lane orphan = make_lane(-3);
    orphan.lane_border.s0_to_poly[0.0] = Poly3(0.0, -9.0, 0.0, 0.0, 0.0);
    CHECK(get_effective_lane_width(lonely, orphan).empty());
}
} // namespace

int main()
{
    test_parse_strict_legacy_int();
    test_encode_legacy_lane_id();
    test_parse_strict_finite_double();
    test_parse_speed_kmh();
    test_copy_fixed_string();
    test_get_effective_lane_width();
    return newmap_test::finish("legacy_value_parsing_test");
}
