#pragma once

#include <boost/multiprecision/cpp_int.hpp>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>

namespace nantrobot {

using BigInt = boost::multiprecision::cpp_int;
using Fraction = boost::multiprecision::cpp_rational;

namespace detail {

inline std::string_view trim_view(std::string_view raw) {
    const auto start = raw.find_first_not_of(" \t\r\n");
    if (start == std::string_view::npos) {
        return {};
    }
    const auto end = raw.find_last_not_of(" \t\r\n");
    return raw.substr(start, end - start + 1);
}

inline bool is_ascii_digit(char c) {
    return c >= '0' && c <= '9';
}

inline BigInt pow10_bigint(std::size_t exp) {
    BigInt result = 1;
    BigInt base = 10;
    while (exp > 0) {
        if ((exp & 1U) != 0U) {
            result *= base;
        }
        exp >>= 1U;
        if (exp > 0) {
            base *= base;
        }
    }
    return result;
}

inline BigInt parse_decimal_bigint(std::string_view raw) {
    std::string_view s = trim_view(raw);
    if (s.empty()) {
        throw std::invalid_argument("Chaine vide pour parse_decimal_bigint.");
    }

    bool neg = false;
    if (s.front() == '+' || s.front() == '-') {
        neg = (s.front() == '-');
        s.remove_prefix(1);
    }

    if (s.empty()) {
        throw std::invalid_argument("Entier invalide dans to_fraction.");
    }
    for (char c : s) {
        if (!is_ascii_digit(c)) {
            throw std::invalid_argument("Caractere non numerique dans to_fraction.");
        }
    }

    const auto first_nonzero = s.find_first_not_of('0');
    if (first_nonzero == std::string_view::npos) {
        return BigInt(0);
    }
    s.remove_prefix(first_nonzero);

    const std::string decimal_str(s);
    BigInt value(decimal_str);
    return neg ? -value : value;
}

inline int64_t parse_exponent(std::string_view raw) {
    constexpr int64_t kMaxAbsExp = 10000;
    std::string_view s = trim_view(raw);
    if (s.empty()) {
        throw std::invalid_argument("Exposant vide dans to_fraction.");
    }

    bool neg = false;
    if (s.front() == '+' || s.front() == '-') {
        neg = (s.front() == '-');
        s.remove_prefix(1);
    }
    if (s.empty()) {
        throw std::invalid_argument("Exposant invalide dans to_fraction.");
    }

    int64_t exp_val = 0;
    for (char c : s) {
        if (!is_ascii_digit(c)) {
            throw std::invalid_argument("Exposant non numerique dans to_fraction.");
        }
        exp_val = exp_val * 10 + (c - '0');
        if (exp_val > kMaxAbsExp) {
            throw std::invalid_argument("Exposant hors limites dans to_fraction (|exp| > 10000).");
        }
    }
    return neg ? -exp_val : exp_val;
}

}  // namespace detail

inline double to_double(const Fraction& val) {
    return val.convert_to<double>();
}

inline Fraction abs_fraction(const Fraction& val) {
    return boost::multiprecision::abs(val);
}

inline Fraction to_fraction(const Fraction& value) {
    return value;
}

template <typename T, typename = std::enable_if_t<std::is_integral_v<T>>>
inline Fraction to_fraction(T value) {
    return Fraction(BigInt(value));
}

inline Fraction to_fraction(double value) {
    if (!std::isfinite(value)) {
        throw std::invalid_argument("Impossible de convertir NaN ou Inf en Fraction.");
    }
    if (value == 0.0) {
        return Fraction(0);
    }
    int exp = 0;
    double mant = std::frexp(value, &exp);
    constexpr int shift = 53;
    int64_t num = static_cast<int64_t>(std::ldexp(mant, shift));
    int pow2 = exp - shift;
    if (pow2 >= 0) {
        return Fraction(BigInt(num) << pow2, BigInt(1));
    }
    return Fraction(BigInt(num), BigInt(1) << (-pow2));
}

inline Fraction to_fraction(std::string_view raw) {
    std::string_view s = detail::trim_view(raw);
    if (s.empty()) {
        throw std::invalid_argument("Chaine vide pour to_fraction.");
    }

    // Format rationnel "a/b" (espaces et signes autorises)
    if (const auto slash = s.find('/'); slash != std::string_view::npos) {
        if (s.find('/', slash + 1) != std::string_view::npos) {
            throw std::invalid_argument("Format rationnel invalide (plusieurs '/').");
        }
        BigInt num = detail::parse_decimal_bigint(s.substr(0, slash));
        BigInt den = detail::parse_decimal_bigint(s.substr(slash + 1));
        if (den == 0) {
            throw std::invalid_argument("Denominateur nul dans to_fraction.");
        }
        return Fraction(num, den);
    }

    // Format entier, decimal ou notation scientifique (e/E)
    std::string_view mantissa = s;
    int64_t parsed_exp = 0;
    if (const auto exp_pos = s.find_first_of("eE"); exp_pos != std::string_view::npos) {
        if (s.find_first_of("eE", exp_pos + 1) != std::string_view::npos) {
            throw std::invalid_argument("Notation scientifique invalide (plusieurs 'e'/'E').");
        }
        mantissa = s.substr(0, exp_pos);
        parsed_exp = detail::parse_exponent(s.substr(exp_pos + 1));
    }

    if (mantissa.empty()) {
        throw std::invalid_argument("Mantisse vide dans to_fraction.");
    }

    bool neg = false;
    if (mantissa.front() == '+' || mantissa.front() == '-') {
        neg = (mantissa.front() == '-');
        mantissa.remove_prefix(1);
    }

    std::string_view int_part = mantissa;
    std::string_view frac_part;
    if (const auto dot = mantissa.find('.'); dot != std::string_view::npos) {
        if (mantissa.find('.', dot + 1) != std::string_view::npos) {
            throw std::invalid_argument("Format decimal invalide (plusieurs '.').");
        }
        int_part = mantissa.substr(0, dot);
        frac_part = mantissa.substr(dot + 1);
    }

    if (int_part.empty() && frac_part.empty()) {
        throw std::invalid_argument("Aucun chiffre dans to_fraction.");
    }
    for (char c : int_part) {
        if (!detail::is_ascii_digit(c)) {
            throw std::invalid_argument("Caractere invalide dans la partie entiere de to_fraction.");
        }
    }
    for (char c : frac_part) {
        if (!detail::is_ascii_digit(c)) {
            throw std::invalid_argument("Caractere invalide dans la partie decimale de to_fraction.");
        }
    }

    std::string digits;
    digits.reserve(int_part.size() + frac_part.size());
    digits.append(int_part);
    digits.append(frac_part);

    const auto first_nonzero = digits.find_first_not_of('0');
    if (first_nonzero == std::string::npos) {
        return Fraction(0);
    }
    digits.erase(0, first_nonzero);

    BigInt num(digits);
    if (neg) {
        num = -num;
    }

    const int64_t exp10 = parsed_exp - static_cast<int64_t>(frac_part.size());
    if (exp10 >= 0) {
        return Fraction(num * detail::pow10_bigint(static_cast<std::size_t>(exp10)));
    }
    return Fraction(num, detail::pow10_bigint(static_cast<std::size_t>(-exp10)));
}

inline Fraction to_fraction(const char* value) {
    return to_fraction(std::string_view(value));
}

inline Fraction to_fraction(const std::string& value) {
    return to_fraction(std::string_view(value));
}

/**
 * Approximation rationnelle la plus proche avec denominateur <= max_denom
 * (algorithme des fractions continues, identique a Python Fraction.limit_denominator).
 */
inline Fraction limit_denominator(const Fraction& val, int64_t max_denom = 1000000000LL) {
    if (max_denom < 1) {
        throw std::invalid_argument("max_denom doit etre >= 1.");
    }
    using boost::multiprecision::denominator;
    using boost::multiprecision::numerator;

    BigInt max_d(max_denom);
    if (denominator(val) <= max_d) {
        return val;
    }

    BigInt p0 = 0, q0 = 1;
    BigInt p1 = 1, q1 = 0;
    BigInt n = numerator(val);
    BigInt d = denominator(val);
    bool neg = (n < 0);
    if (neg) {
        n = -n;
    }

    while (true) {
        BigInt a = n / d;
        BigInt q2 = q0 + a * q1;
        if (q2 > max_d) {
            break;
        }
        BigInt p2 = p0 + a * p1;
        p0 = p1;
        q0 = q1;
        p1 = p2;
        q1 = q2;

        BigInt r = n - a * d;
        if (r == 0) {
            break;
        }
        n = d;
        d = r;
    }

    BigInt k = (max_d - q0) / q1;
    Fraction bound1(p0 + k * p1, q0 + k * q1);
    Fraction bound2(p1, q1);
    Fraction abs_val = neg ? -val : val;

    Fraction best = (abs_fraction(bound2 - abs_val) <= abs_fraction(bound1 - abs_val))
                        ? bound2
                        : bound1;
    return neg ? -best : best;
}

/**
 * Racine carree exacte si `val` est un carre parfait, sinon approximation rationnelle.
 */
inline Fraction sqrt_fraction(const Fraction& val, int64_t max_denom = 1000000000LL) {
    if (val < 0) {
        throw std::invalid_argument("Racine carree d'un nombre negatif impossible.");
    }
    if (val == 0) {
        return Fraction(0);
    }
    BigInt num = boost::multiprecision::numerator(val);
    BigInt den = boost::multiprecision::denominator(val);
    BigInt rn = boost::multiprecision::sqrt(num);
    BigInt rd = boost::multiprecision::sqrt(den);
    if (rn * rn == num && rd * rd == den) {
        return Fraction(rn, rd);
    }
    return limit_denominator(to_fraction(std::sqrt(to_double(val))), max_denom);
}

}  // namespace nantrobot
