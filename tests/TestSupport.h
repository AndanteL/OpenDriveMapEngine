#pragma once
// Minimal shared test helpers (no external framework).
//
//   REQUIRE(cond)              fatal: print file:line + expression, exit(1)
//   CHECK(cond)                non-fatal: record failure, keep running
//   CHECK_NEAR(a, b, tol)      non-fatal floating-point comparison
//   CHECK_THROWS(Exc, expr)    non-fatal: expr must throw Exc (or a subclass)
//   newmap_test::finish(name)  print "<name>: x/y checks passed", return exit code
//
// Unlike assert(), these are unaffected by NDEBUG, report the failing
// expression with its location, and (for CHECK*) report every failure in a run.

#include <cmath>
#include <cstdlib>
#include <iostream>

namespace newmap_test
{
inline int& check_count()
{
    static int n = 0;
    return n;
}

inline int& failure_count()
{
    static int n = 0;
    return n;
}

inline void report(const char* kind, const char* expr, const char* file, int line)
{
    ++failure_count();
    std::cerr << file << ":" << line << ": " << kind << " failed: " << expr << "\n";
}

// Returns EXIT_SUCCESS when no CHECK failed, EXIT_FAILURE otherwise.
inline int finish(const char* name)
{
    const int total = check_count();
    const int failed = failure_count();
    std::cout << name << ": " << (total - failed) << "/" << total << " checks passed\n";
    if (failed != 0)
    {
        std::cerr << name << ": " << failed << " FAILED\n";
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
} // namespace newmap_test

#define REQUIRE(cond)                                                                \
    do                                                                               \
    {                                                                                \
        ++newmap_test::check_count();                                                \
        if (!(cond))                                                                 \
        {                                                                            \
            newmap_test::report("REQUIRE", #cond, __FILE__, __LINE__);               \
            std::exit(EXIT_FAILURE);                                                 \
        }                                                                            \
    } while (0)

#define CHECK(cond)                                                                  \
    do                                                                               \
    {                                                                                \
        ++newmap_test::check_count();                                                \
        if (!(cond))                                                                 \
            newmap_test::report("CHECK", #cond, __FILE__, __LINE__);                 \
    } while (0)

#define CHECK_NEAR(a, b, tol)                                                        \
    do                                                                               \
    {                                                                                \
        ++newmap_test::check_count();                                                \
        const double va_ = (a), vb_ = (b);                                           \
        if (!(std::fabs(va_ - vb_) <= (tol)))                                        \
        {                                                                            \
            newmap_test::report("CHECK_NEAR", #a " ~ " #b, __FILE__, __LINE__);      \
            std::cerr << "    lhs = " << va_ << ", rhs = " << vb_                    \
                      << ", tol = " << (tol) << "\n";                                \
        }                                                                            \
    } while (0)

#define CHECK_THROWS(Exception, expr)                                                \
    do                                                                               \
    {                                                                                \
        ++newmap_test::check_count();                                                \
        bool threw_expected_ = false;                                                \
        try                                                                          \
        {                                                                            \
            expr;                                                                    \
        }                                                                            \
        catch (const Exception&)                                                     \
        {                                                                            \
            threw_expected_ = true;                                                  \
        }                                                                            \
        catch (...)                                                                  \
        {                                                                            \
        }                                                                            \
        if (!threw_expected_)                                                        \
            newmap_test::report("CHECK_THROWS", #Exception ": " #expr, __FILE__,     \
                                __LINE__);                                           \
    } while (0)
