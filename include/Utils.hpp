#pragma once
#include "Math.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

#define ODR_CHECK(expr, msg)                                                                                                                         \
    {                                                                                                                                                \
        if (!(expr))                                                                                                                                 \
            log_msg(LogLevel::Warn, "[%s] check failed: %s", __FUNCTION__, msg);                                                                     \
    }

#define ODR_CHECK_AND_REPAIR(check_expr, msg, repair_expr)                                                                                           \
    {                                                                                                                                                \
        if (!(check_expr))                                                                                                                           \
        {                                                                                                                                            \
            log_msg(LogLevel::Warn, "[%s] check failed: %s", __FUNCTION__, msg);                                                                     \
            repair_expr;                                                                                                                             \
        }                                                                                                                                            \
    }

namespace odr
{
template<class C, class T, T C::*member>
struct PtrCmp
{
    bool operator()(const C* lhs, const C* rhs) const { return (*lhs).*member < (*rhs).*member; }
};

template<class K, class V>
std::set<K> get_map_keys(const std::map<K, V>& input_map)
{
    // A map is already ordered and unique. Extract in that order without
    // instantiating another ordered container before the key type's complete
    // comparator declarations are visible.
    std::set<K> retval;
    for (const auto& entry : input_map)
        retval.insert(retval.end(), entry.first);
    return retval;
}

template<class K, class V>
std::vector<V> get_map_values(const std::map<K, V>& input_map)
{
    std::vector<V> retval;
    std::transform(input_map.begin(), input_map.end(), std::back_inserter(retval), [](const auto& pair) { return pair.second; });
    return retval;
}

template<class K, class V>
V get_nearest_lower_val(const std::map<K, V>& input_map, const K& k)
{
    if (input_map.empty())
        throw std::runtime_error("cannot query an empty index map");

    auto kv_iter = input_map.upper_bound(k);
    if (kv_iter != input_map.begin())
        kv_iter--;
    return kv_iter->second;
}

template<class K, class V>
K get_nearest_key(const std::map<K, V>& input_map, const K& k)
{
    if (input_map.empty())
        throw std::runtime_error("map empty");

    auto kv_iter = input_map.upper_bound(k);
    if (kv_iter == input_map.end())
        return std::prev(kv_iter)->first;

    if (kv_iter == input_map.begin())
        return kv_iter->first;

    auto prev_kv_iter = std::prev(kv_iter);
    auto nearest_key = std::abs(prev_kv_iter->first - k) < std::abs(kv_iter->first - k) ? prev_kv_iter->first : kv_iter->first;
    return nearest_key;
}

template<class K, class V>
std::array<K, 2> get_key_interval(const std::map<K, V>& input_map, const K& k, const K& end_k)
{
    if (input_map.empty())
        throw std::runtime_error("cannot query an empty index map");

    auto kv_iter = input_map.upper_bound(k);
    if (kv_iter != input_map.begin())
        kv_iter--;
    const std::size_t start_idx = kv_iter->first;
    const std::size_t end_idx = (std::next(kv_iter) == input_map.end()) ? end_k : std::next(kv_iter)->first;

    return {start_idx, end_idx};
}

template<template<typename...> class Map, typename K, typename V>
V try_get_val(const Map<K, V>& m, const K& key, const V& default_val)
{
    auto iter = m.find(key);
    if (iter == m.end())
        return default_val;
    else
        return iter->second;
}

template<typename T, typename std::enable_if_t<std::is_arithmetic<T>::value>* = nullptr>
T golden_section_search(const std::function<T(T)>& f, T a, T b, const T& tol)
{
    const T invphi = (std::sqrt(5) - 1) / 2;
    const T invphi2 = (3 - std::sqrt(5)) / 2;

    T h = b - a;
    if (h <= tol)
        return 0.5 * (a + b);

    // Required steps to achieve tolerance
    int n = static_cast<int>(std::ceil(std::log(tol / h) / std::log(invphi)));

    T c = a + invphi2 * h;
    T d = a + invphi * h;
    T yc = f(c);
    T yd = f(d);

    for (int k = 0; k < (n - 1); k++)
    {
        if (yc < yd)
        {
            b = d;
            d = c;
            yd = yc;
            h = invphi * h;
            c = a + invphi2 * h;
            yc = f(c);
        }
        else
        {
            a = c;
            c = d;
            yc = yd;
            h = invphi * h;
            d = a + invphi * h;
            yd = f(d);
        }
    }

    if (yc < yd)
        return 0.5 * (a + d);

    return 0.5 * (c + b);
}

template<typename T, std::size_t Dim, typename std::enable_if_t<std::is_arithmetic<T>::value>* = nullptr>
void rdp(const std::vector<Vec<T, Dim>>& points,
         const T&                        epsilon,
         std::vector<Vec<T, Dim>>&       out,
         const std::size_t               start_idx = 0,
         const std::size_t               step = 1,
         const int                       _end_idx = -1)
{
    std::size_t end_idx = (_end_idx > 0) ? static_cast<size_t>(_end_idx) : points.size();
    std::size_t last_idx = static_cast<size_t>((end_idx - start_idx - 1) / step) * step + start_idx;

    if ((last_idx + 1 - start_idx) < 2)
        return;

    /* find the point with the maximum distance from line BETWEEN start and end */
    T           d_max(0);
    std::size_t d_max_idx = 0;
    for (std::size_t idx = start_idx + step; idx < last_idx; idx += step)
    {
        std::array<T, Dim> delta;
        for (std::size_t dim = 0; dim < Dim; dim++)
            delta[dim] = points.at(last_idx)[dim] - points.at(start_idx)[dim];

        // Normalise
        T mag(0);
        for (std::size_t dim = 0; dim < Dim; dim++)
            mag += std::pow(delta.at(dim), 2.0);
        mag = std::sqrt(mag);
        if (mag > 0.0)
        {
            for (std::size_t dim = 0; dim < Dim; dim++)
                delta.at(dim) = delta.at(dim) / mag;
        }

        std::array<T, Dim> pv;
        for (std::size_t dim = 0; dim < Dim; dim++)
            pv[dim] = points.at(idx)[dim] - points.at(start_idx)[dim];

        // Get dot product (project pv onto normalized direction)
        T pvdot(0);
        for (std::size_t dim = 0; dim < Dim; dim++)
            pvdot += delta.at(dim) * pv.at(dim);

        // Scale line direction vector
        std::array<T, Dim> ds;
        for (std::size_t dim = 0; dim < Dim; dim++)
            ds[dim] = pvdot * delta.at(dim);

        // Subtract this from pv
        std::array<T, Dim> a;
        for (std::size_t dim = 0; dim < Dim; dim++)
            a[dim] = pv.at(dim) - ds.at(dim);

        T d(0);
        for (std::size_t dim = 0; dim < Dim; dim++)
            d += std::pow(a.at(dim), 2.0);
        d = std::sqrt(d);

        if (d > d_max)
        {
            d_max = d;
            d_max_idx = idx;
        }
    }

    if (d_max > epsilon)
    {
        std::vector<Vec<T, Dim>> rec_results_1;
        rdp<T, Dim>(points, epsilon, rec_results_1, start_idx, step, d_max_idx + 1);
        std::vector<Vec<T, Dim>> rec_results_2;
        rdp<T, Dim>(points, epsilon, rec_results_2, d_max_idx, step, end_idx);

        out.assign(rec_results_1.begin(), rec_results_1.end() - 1);
        out.insert(out.end(), rec_results_2.begin(), rec_results_2.end());
    }
    else
    {
        out.clear();
        out.push_back(points.at(start_idx));
        out.push_back(points.at(last_idx));
    }
}

template<typename T, std::size_t Dim, typename std::enable_if_t<std::is_arithmetic<T>::value>* = nullptr>
std::vector<T> approximate_linear_quad_bezier(const std::array<Vec<T, Dim>, 3>& ctrl_pts, const T& eps)
{
    if (!std::isfinite(eps) || eps <= 0)
        throw std::invalid_argument("quadratic Bezier approximation requires finite eps > 0");
    for (const Vec<T, Dim>& point : ctrl_pts)
        for (std::size_t dim = 0; dim < Dim; ++dim)
            if (!std::isfinite(point[dim]))
                throw std::invalid_argument("quadratic Bezier approximation requires finite control points");

    Vec<T, Dim> param_c;
    for (std::size_t dim = 0; dim < Dim; dim++)
        param_c[dim] = ctrl_pts[0][dim] - 2 * ctrl_pts[1][dim] + ctrl_pts[2][dim];

    const T curvature = norm(param_c);
    if (!std::isfinite(curvature))
        throw std::invalid_argument("quadratic Bezier curvature is not finite");
    if (curvature == 0)
        return {T(0), T(1)};
    const T step_size = std::min<T>(std::sqrt((4 * eps) / curvature), T(1));
    if (!std::isfinite(step_size) || step_size <= 0)
        throw std::length_error("quadratic Bezier approximation step is not representable");
    const double required_segments = std::ceil(1.0 / static_cast<double>(step_size));
    constexpr double kMaximumSegments = 1000000.0;
    if (!std::isfinite(required_segments) || required_segments > kMaximumSegments)
        throw std::length_error("quadratic Bezier approximation exceeds the sample limit");
    const std::size_t segments =
        std::max<std::size_t>(1, static_cast<std::size_t>(required_segments));

    std::vector<T> p_vals;
    p_vals.reserve(segments + 1);
    for (std::size_t index = 0; index <= segments; ++index)
        p_vals.push_back(static_cast<T>(index) / static_cast<T>(segments));

    return p_vals;
}

template<typename T>
inline std::vector<T> get_triangle_strip_outline_indices(const std::size_t num_vertices)
{
    std::vector<T> out_indices;
    if (num_vertices < 2)
        return out_indices;

    out_indices.reserve(num_vertices + 4);

    for (std::size_t idx = 0; idx < num_vertices - 2; idx += 2)
    {
        out_indices.push_back(idx);
        out_indices.push_back(idx + 2);
    }
    for (std::size_t idx = 0 + 1; idx < num_vertices - 2; idx += 2)
    {
        out_indices.push_back(idx);
        out_indices.push_back(idx + 2);
    }

    out_indices.push_back(0);
    out_indices.push_back(1);
    out_indices.push_back(num_vertices - 2);
    out_indices.push_back(num_vertices - 1);

    return out_indices;
}

template<typename... Args>
std::string string_format(const std::string& format, Args... args)
{
    int size_s = std::snprintf(nullptr, 0, format.c_str(), args...) + 1; // Extra space for '\0'
    if (size_s <= 0)
    {
        throw std::runtime_error("Error during formatting.");
    }
    auto size = static_cast<size_t>(size_s);
    auto buf = std::make_unique<char[]>(size);
    std::snprintf(buf.get(), size, format.c_str(), args...);
    return std::string(buf.get(), buf.get() + size - 1); // We don't want the '\0' inside
}

template<class T, typename F>
bool compare_class_members(const T&, const T&, F)
{
    return false;
};

template<class T, typename S, typename F, typename... Ss>
bool compare_class_members(const T& obj_a, const T& obj_b, F cmp, S field, Ss... fields)
{
    if (obj_a.*field != obj_b.*field)
        return cmp(obj_a.*field, obj_b.*field);
    return compare_class_members(obj_a, obj_b, cmp, fields...);
};

template<class T>
bool check_class_members_equal(const T&, const T&)
{
    return true;
};

// run '==' operator for class members in order
template<class T, typename S, typename... Ss>
bool check_class_members_equal(const T& obj_a, const T& obj_b, S field, Ss... fields)
{
    if (!(std::equal_to<T>{}(obj_a.*field, obj_b.*field)))
        return false;
    return check_class_members_equal(obj_a, obj_b, fields...);
};

inline int next_towards_zero(const int value)
{
    if (value > 0)
    {
        return value - 1;
    }
    else if (value < 0)
    {
        return value + 1;
    }
    return 0;
}

} // namespace odr
