#include "core/SolarLighting.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

namespace openbus {
namespace {
constexpr double pi = 3.14159265358979323846;
constexpr double radians = pi / 180.0;

double brightnessForAltitude(double altitudeDegrees) {
    const double t = std::clamp((altitudeDegrees + 8.0) / 18.0, 0.0, 1.0);
    return 0.06 + 0.94 * t * t * (3.0 - 2.0 * t);
}

double normalizeDegrees(double degrees) {
    degrees = std::fmod(degrees, 360.0);
    return degrees < 0.0 ? degrees + 360.0 : degrees;
}

double sineDegrees(double degrees) {
    return std::sin(normalizeDegrees(degrees) * radians);
}
} // namespace

SolarLighting solarLighting(int dayOfYear, double timeSeconds, double latitudeDegrees) {
    if (dayOfYear < 1 || dayOfYear > 366 || !std::isfinite(timeSeconds) || timeSeconds < 0 ||
        timeSeconds >= 86400 || !std::isfinite(latitudeDegrees) || latitudeDegrees < -90 ||
        latitudeDegrees > 90) {
        throw std::invalid_argument("Solar date, time or latitude is invalid");
    }
    const double declination = 23.44 * radians * std::sin(2.0 * pi * (dayOfYear - 80.0) / 365.2422);
    const double hourAngle = (timeSeconds / 3600.0 - 12.0) * 15.0 * radians;
    const double latitude = latitudeDegrees * radians;
    const double east = -std::cos(declination) * std::sin(hourAngle);
    const double north = std::cos(latitude) * std::sin(declination) -
                         std::sin(latitude) * std::cos(declination) * std::cos(hourAngle);
    const double up = std::sin(latitude) * std::sin(declination) +
                      std::cos(latitude) * std::cos(declination) * std::cos(hourAngle);
    const double altitude = std::asin(std::clamp(up, -1.0, 1.0)) / radians;
    return {altitude, {east, north, up}, brightnessForAltitude(altitude)};
}

SolarLighting solarLightingWithAltitude(const SolarLighting& solar, double altitudeDegrees) {
    if (!std::isfinite(altitudeDegrees) || altitudeDegrees < -90 || altitudeDegrees > 90)
        throw std::invalid_argument("Sun altitude must be finite and between -90 and 90 degrees");
    const double horizontal = std::hypot(solar.direction[0], solar.direction[1]);
    const double east = horizontal > 1e-12 ? solar.direction[0] / horizontal : 0.0;
    const double north = horizontal > 1e-12 ? solar.direction[1] / horizontal : -1.0;
    const double elevation = altitudeDegrees * radians;
    return {altitudeDegrees,
            {east * std::cos(elevation), north * std::cos(elevation), std::sin(elevation)},
            brightnessForAltitude(altitudeDegrees)};
}

LunarLighting lunarLighting(int yearValue, int dayOfYear, double timeSeconds,
                            double latitudeDegrees) {
    using namespace std::chrono;
    const year_month_day firstDay{year{yearValue}, January, day{1}};
    const int daysInYear = year{yearValue}.is_leap() ? 366 : 365;
    if (!firstDay.ok() || yearValue < 1800 || yearValue > 2200 || dayOfYear < 1 ||
        dayOfYear > daysInYear || !std::isfinite(timeSeconds) || timeSeconds < 0.0 ||
        timeSeconds >= 86400.0 || !std::isfinite(latitudeDegrees) || latitudeDegrees < -90.0 ||
        latitudeDegrees > 90.0) {
        throw std::invalid_argument("Lunar date, time or latitude is invalid");
    }

    const double julianDate =
        2440587.5 +
        static_cast<double>((sys_days{firstDay} + days{dayOfYear - 1}).time_since_epoch().count()) +
        timeSeconds / 86400.0;
    const double daysSinceEpoch = julianDate - 2451543.5;
    const double daysSinceJ2000 = julianDate - 2451545.0;

    const double solarPerihelionDegrees = 282.9404 + 4.70935e-5 * daysSinceEpoch;
    const double solarEccentricity = 0.016709 - 1.151e-9 * daysSinceEpoch;
    const double solarMeanAnomalyDegrees =
        normalizeDegrees(356.0470 + 0.9856002585 * daysSinceEpoch);
    const double solarMeanAnomaly = solarMeanAnomalyDegrees * radians;
    const double solarEccentricAnomaly =
        solarMeanAnomaly + solarEccentricity * std::sin(solarMeanAnomaly) *
                               (1.0 + solarEccentricity * std::cos(solarMeanAnomaly));
    const double solarTrueAnomaly =
        std::atan2(std::sqrt(1.0 - solarEccentricity * solarEccentricity) *
                       std::sin(solarEccentricAnomaly),
                   std::cos(solarEccentricAnomaly) - solarEccentricity) /
        radians;
    const double solarLongitudeDegrees =
        normalizeDegrees(solarPerihelionDegrees + solarTrueAnomaly);

    const double lunarMeanLongitudeDegrees =
        normalizeDegrees(218.3164477 + 13.17639648 * daysSinceJ2000);
    const double meanElongationDegrees =
        normalizeDegrees(297.8501921 + 12.19074912 * daysSinceJ2000);
    const double lunarMeanAnomalyDegrees =
        normalizeDegrees(134.9633964 + 13.06499295 * daysSinceJ2000);
    const double argumentOfLatitudeDegrees =
        normalizeDegrees(93.2720950 + 13.22935024 * daysSinceJ2000);
    const double longitudeCorrectionDegrees =
        6.289 * sineDegrees(lunarMeanAnomalyDegrees) +
        1.274 * sineDegrees(2.0 * meanElongationDegrees - lunarMeanAnomalyDegrees) +
        0.658 * sineDegrees(2.0 * meanElongationDegrees) +
        0.214 * sineDegrees(2.0 * lunarMeanAnomalyDegrees) -
        0.186 * sineDegrees(solarMeanAnomalyDegrees) -
        0.114 * sineDegrees(2.0 * argumentOfLatitudeDegrees) +
        0.059 * sineDegrees(2.0 * meanElongationDegrees - 2.0 * lunarMeanAnomalyDegrees) +
        0.057 * sineDegrees(2.0 * meanElongationDegrees - lunarMeanAnomalyDegrees -
                            solarMeanAnomalyDegrees) +
        0.053 * sineDegrees(2.0 * meanElongationDegrees + lunarMeanAnomalyDegrees) +
        0.046 * sineDegrees(2.0 * meanElongationDegrees - solarMeanAnomalyDegrees) +
        0.041 * sineDegrees(lunarMeanAnomalyDegrees - solarMeanAnomalyDegrees) -
        0.035 * sineDegrees(meanElongationDegrees) -
        0.031 * sineDegrees(lunarMeanAnomalyDegrees + solarMeanAnomalyDegrees) -
        0.015 * sineDegrees(2.0 * argumentOfLatitudeDegrees - 2.0 * meanElongationDegrees) +
        0.011 * sineDegrees(2.0 * meanElongationDegrees - 4.0 * lunarMeanAnomalyDegrees);
    const double lunarLongitudeDegrees =
        normalizeDegrees(lunarMeanLongitudeDegrees + longitudeCorrectionDegrees);
    const double lunarLatitudeDegrees =
        5.128 * sineDegrees(argumentOfLatitudeDegrees) +
        0.280 * sineDegrees(lunarMeanAnomalyDegrees + argumentOfLatitudeDegrees) +
        0.277 * sineDegrees(lunarMeanAnomalyDegrees - argumentOfLatitudeDegrees) +
        0.173 * sineDegrees(2.0 * meanElongationDegrees - argumentOfLatitudeDegrees) +
        0.055 * sineDegrees(2.0 * meanElongationDegrees + argumentOfLatitudeDegrees -
                            lunarMeanAnomalyDegrees) +
        0.046 * sineDegrees(2.0 * meanElongationDegrees - argumentOfLatitudeDegrees -
                            lunarMeanAnomalyDegrees) +
        0.033 * sineDegrees(2.0 * meanElongationDegrees + argumentOfLatitudeDegrees) +
        0.017 * sineDegrees(2.0 * lunarMeanAnomalyDegrees + argumentOfLatitudeDegrees) +
        0.009 * sineDegrees(2.0 * meanElongationDegrees + lunarMeanAnomalyDegrees -
                            argumentOfLatitudeDegrees) +
        0.009 * sineDegrees(2.0 * meanElongationDegrees - lunarMeanAnomalyDegrees -
                            argumentOfLatitudeDegrees) +
        0.008 * sineDegrees(2.0 * meanElongationDegrees - argumentOfLatitudeDegrees -
                            solarMeanAnomalyDegrees);

    const double obliquity = (23.4393 - 3.563e-7 * daysSinceEpoch) * radians;
    const double solarLongitude = solarLongitudeDegrees * radians;
    const double lunarLongitude = lunarLongitudeDegrees * radians;
    const double lunarLatitude = lunarLatitudeDegrees * radians;
    const double solarRightAscension =
        std::atan2(std::sin(solarLongitude) * std::cos(obliquity), std::cos(solarLongitude));
    const double lunarRightAscension = std::atan2(std::sin(lunarLongitude) * std::cos(obliquity) -
                                                      std::tan(lunarLatitude) * std::sin(obliquity),
                                                  std::cos(lunarLongitude));
    const double lunarDeclination =
        std::asin(std::sin(lunarLatitude) * std::cos(obliquity) +
                  std::cos(lunarLatitude) * std::sin(obliquity) * std::sin(lunarLongitude));

    const double localSolarHourAngle = (timeSeconds / 3600.0 - 12.0) * 15.0 * radians;
    const double lunarHourAngle =
        std::remainder(localSolarHourAngle + solarRightAscension - lunarRightAscension, 2.0 * pi);
    const double latitude = latitudeDegrees * radians;
    const double east = -std::cos(lunarDeclination) * std::sin(lunarHourAngle);
    const double north = std::cos(latitude) * std::sin(lunarDeclination) -
                         std::sin(latitude) * std::cos(lunarDeclination) * std::cos(lunarHourAngle);
    const double up = std::sin(latitude) * std::sin(lunarDeclination) +
                      std::cos(latitude) * std::cos(lunarDeclination) * std::cos(lunarHourAngle);
    const double length = std::hypot(east, north, up);
    if (!std::isfinite(length) || length <= 1.0e-12) {
        throw std::runtime_error("Lunar position calculation produced an invalid direction");
    }

    const double elongation =
        normalizeDegrees(lunarLongitudeDegrees - solarLongitudeDegrees) * radians;
    return {std::asin(std::clamp(up / length, -1.0, 1.0)) / radians,
            {east / length, north / length, up / length},
            std::clamp(0.5 * (1.0 - std::cos(elongation)), 0.0, 1.0)};
}
} // namespace openbus
