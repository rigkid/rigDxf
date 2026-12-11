#include <glm/glm.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numeric>
#include <string>
#include <utility>
#include <vector>

#include "DxfInternal.h"
#include "DxfLoader.h"
#include "PathFitOps.h"

namespace rigkit {
namespace dxf {
namespace {

using Cmd = ecs::CPath::Cmd;

/**
 * @brief Centered algebraic circle fit (Kasa) - centroid fit fails for open arc fillets.
 * @details Subtracting the point mean before solving keeps precision for drawings far from (0,0).
 * @return false when the span is degenerate or the radial error exceeds @p maxRelativeError.
 */
bool fitCircle(const std::vector<glm::vec2>& pts, float maxRelativeError, glm::vec2& center,
			   float& radius) {
	if (pts.size() < 3) {
		return false;
	}

	const double n = static_cast<double>(pts.size());
	double mx = 0.0;
	double my = 0.0;
	for (const auto& p : pts) {
		mx += static_cast<double>(p.x);
		my += static_cast<double>(p.y);
	}
	mx /= n;
	my /= n;

	double sumX = 0.0;
	double sumY = 0.0;
	double sumX2 = 0.0;
	double sumY2 = 0.0;
	double sumXY = 0.0;
	double sumX3 = 0.0;
	double sumY3 = 0.0;
	double sumX2Y = 0.0;
	double sumXY2 = 0.0;
	for (const auto& p : pts) {
		const double x = static_cast<double>(p.x) - mx;
		const double y = static_cast<double>(p.y) - my;
		const double x2 = x * x;
		const double y2 = y * y;
		sumX += x;
		sumY += y;
		sumX2 += x2;
		sumY2 += y2;
		sumXY += x * y;
		sumX3 += x2 * x;
		sumY3 += y2 * y;
		sumX2Y += x2 * y;
		sumXY2 += x * y2;
	}

	// | sumX2  sumXY  sumX |   | D |   | -(sumX3 + sumXY2) |
	// | sumXY  sumY2  sumY | * | E | = | -(sumX2Y + sumY3) |
	// | sumX   sumY   n    |   | F |   | -(sumX2 + sumY2)  |
	const double a11 = sumX2;
	const double a12 = sumXY;
	const double a13 = sumX;
	const double a21 = sumXY;
	const double a22 = sumY2;
	const double a23 = sumY;
	const double a31 = sumX;
	const double a32 = sumY;
	const double a33 = n;
	const double b1 = -(sumX3 + sumXY2);
	const double b2 = -(sumX2Y + sumY3);
	const double b3 = -(sumX2 + sumY2);

	const double det = a11 * (a22 * a33 - a23 * a32) - a12 * (a21 * a33 - a23 * a31) +
					   a13 * (a21 * a32 - a22 * a31);
	if (std::abs(det) < 1e-12) {
		return false;
	}
	const double detD =
		b1 * (a22 * a33 - a23 * a32) - a12 * (b2 * a33 - a23 * b3) + a13 * (b2 * a32 - a22 * b3);
	const double detE =
		a11 * (b2 * a33 - a23 * b3) - b1 * (a21 * a33 - a23 * a31) + a13 * (a21 * b3 - b2 * a31);
	const double detF =
		a11 * (a22 * b3 - b2 * a32) - a12 * (a21 * b3 - b2 * a31) + b1 * (a21 * a32 - a22 * a31);
	const double D = detD / det;
	const double E = detE / det;
	const double F = detF / det;

	const double dcx = -0.5 * D;
	const double dcy = -0.5 * E;
	const double r2 = dcx * dcx + dcy * dcy - F;
	if (!(r2 > 1e-8) || !std::isfinite(r2)) {
		return false;
	}
	const double r = std::sqrt(r2);
	if (r <= 1e-4 || !std::isfinite(r)) {
		return false;
	}
	const double cx = mx + dcx;
	const double cy = my + dcy;

	double maxErr = 0.0;
	for (const auto& p : pts) {
		const double dx = static_cast<double>(p.x) - cx;
		const double dy = static_cast<double>(p.y) - cy;
		maxErr = std::max(maxErr, std::abs(std::sqrt(dx * dx + dy * dy) - r));
	}
	if (maxErr > r * static_cast<double>(maxRelativeError)) {
		return false;
	}

	center = {static_cast<float>(cx), static_cast<float>(cy)};
	radius = static_cast<float>(r);
	return true;
}

/** @brief Scale-invariant signed turn angle (radians) at @p b for a-b-c. */
float signedTurnRad(const glm::vec2& a, const glm::vec2& b, const glm::vec2& c) {
	const glm::vec2 u = b - a;
	const glm::vec2 v = c - b;
	const float lu = glm::length(u);
	const float lv = glm::length(v);
	if (lu < 1e-6f || lv < 1e-6f) {
		return 0.f;
	}
	const glm::vec2 un = u / lu;
	const glm::vec2 vn = v / lv;
	const float cross = un.x * vn.y - un.y * vn.x;
	const float dot = std::clamp(glm::dot(un, vn), -1.f, 1.f);
	return std::atan2(cross, dot);
}

/**
 * @brief True when pts[i0..i1] is a genuine circular arc (not corners or a straight).
 * @details Rejects sharp interior corners (> 45 deg), sign reversals, large angular jumps,
 * and near-straights so polygon corners (like small glyph bars) never become giant arcs.
 */
bool spanIsFacetedArc(const std::vector<glm::vec2>& pts, std::size_t i0, std::size_t i1,
					  float maxRelativeError, glm::vec2& center, float& radius, float& sweepDeg) {
	if (i1 < i0 + 3 || i1 >= pts.size()) {
		return false;
	}

	constexpr float kMaxCornerRad = 45.f * detail::kDegToRad;
	constexpr float kNoiseRad = 2.f * detail::kDegToRad;
	float sign = 0.f;
	for (std::size_t i = i0 + 1; i < i1; ++i) {
		const float t = signedTurnRad(pts[i - 1], pts[i], pts[i + 1]);
		if (std::abs(t) > kMaxCornerRad) {
			return false;
		}
		if (std::abs(t) > kNoiseRad) {
			if (sign == 0.f) {
				sign = t > 0.f ? 1.f : -1.f;
			} else if (t * sign < 0.f) {
				return false;
			}
		}
	}
	if (sign == 0.f) {
		return false;
	}

	std::vector<glm::vec2> span(pts.begin() + static_cast<std::ptrdiff_t>(i0),
								pts.begin() + static_cast<std::ptrdiff_t>(i1) + 1);
	if (!fitCircle(span, maxRelativeError, center, radius)) {
		return false;
	}

	// Reject near-straights: chord error tiny vs length, or radius huge vs chord.
	const float chord = glm::distance(pts[i0], pts[i1]);
	if (chord <= 1e-4f || radius > 50.f * chord) {
		return false;
	}
	float maxChordErr = 0.f;
	const glm::vec2 dir = (pts[i1] - pts[i0]) / chord;
	for (std::size_t i = i0 + 1; i < i1; ++i) {
		const glm::vec2 w = pts[i] - pts[i0];
		const float lat = std::abs(w.x * dir.y - w.y * dir.x);
		maxChordErr = std::max(maxChordErr, lat);
	}
	if (maxChordErr < std::max(0.02f, 0.015f * chord)) {
		return false;
	}

	// Every chord step around the fitted center must advance monotonically by <= 45 deg.
	float totalSweep = 0.f;
	float prevAngle = std::atan2(span[0].y - center.y, span[0].x - center.x) * detail::kRadToDeg;
	for (std::size_t i = 1; i < span.size(); ++i) {
		const float a = std::atan2(span[i].y - center.y, span[i].x - center.x) * detail::kRadToDeg;
		float step = a - prevAngle;
		while (step > 180.f) {
			step -= 360.f;
		}
		while (step <= -180.f) {
			step += 360.f;
		}
		if (step * sign <= 0.f || std::abs(step) > 45.f) {
			return false;
		}
		totalSweep += step;
		prevAngle = a;
	}
	sweepDeg = totalSweep;
	if (std::abs(sweepDeg) < 8.f || std::abs(sweepDeg) > 350.f) {
		return false;
	}
	return true;
}

/**
 * @brief Replace faceted arc and spline runs inside a Path with ArcTo / CubicTo commands.
 * @details Delegates to shared PathFitOps with circular arc preference, so true fillets
 * recover exact ArcTo and non-circular faceted curves (ellipses/splines) recover CubicTo.
 * @return Number of curve commands introduced.
 */
int promoteArcSpansInPath(ecs::CPath& path, const CurvePromotionSettings& settings) {
	(void)settings;
	auto countCurves = [](const ecs::CPath& p) {
		int n = 0;
		for (const auto& cmd : p.commands) {
			if (cmd.type == Cmd::ArcTo || cmd.type == Cmd::CubicTo || cmd.type == Cmd::QuadTo) {
				++n;
			}
		}
		return n;
	};
	const int curvesBefore = countCurves(path);
	pathEdit::CurveFitOptions fitOpts;
	fitOpts.tolMm = 0.05f;
	fitOpts.cornerAngleDeg = 35.f;
	fitOpts.preferArcs = true;
	fitOpts.refitExistingCurves = false;
	ecs::CPath fitted = pathEdit::fitPathToCurves(path, fitOpts);
	if (fitted.commands.size() < 2) {
		return 0;
	}
	const int curvesAfter = countCurves(fitted);
	const bool shrank = fitted.commands.size() < path.commands.size();
	if (!shrank && curvesAfter <= curvesBefore) {
		return 0;
	}
	path = std::move(fitted);
	return std::max(0, curvesAfter - curvesBefore);
}

bool edgesAreEven(const std::vector<glm::vec2>& pts, float maxVariance) {
	std::vector<float> lengths;
	lengths.reserve(pts.size());
	for (std::size_t i = 0; i < pts.size(); ++i) {
		lengths.push_back(glm::distance(pts[i], pts[(i + 1) % pts.size()]));
	}
	const float mean =
		std::accumulate(lengths.begin(), lengths.end(), 0.f) / static_cast<float>(lengths.size());
	if (mean <= 1e-4f) {
		return false;
	}
	for (float len : lengths) {
		if (std::abs(len - mean) / mean > maxVariance) {
			return false;
		}
	}
	return true;
}

} // namespace

CurvePromotionResult promoteCurves(Document& doc, const CurvePromotionSettings& settings) {
	CurvePromotionResult result;

	// Bulge arcs already land as Arc entities during load, so the bulge settings
	// have nothing left to recover - only faceted polylines are candidates here.
	const bool wantFaceted = settings.promoteFacetedCircles || settings.promoteFacetedArcs;

	for (auto& layer : doc.layers) {
		for (auto& entity : layer.entities) {
			++result.entitiesExamined;
			if (!wantFaceted || entity.kind != Entity::Kind::Path) {
				continue;
			}

			std::vector<glm::vec2> pts;
			bool closed = false;
			const bool purePolyline = detail::polylineAnchors(entity.path, pts, closed);

			if (purePolyline) {
				glm::vec2 center{0.f, 0.f};
				float radius = 0.f;

				if (closed && settings.promoteFacetedCircles &&
					pts.size() >= static_cast<std::size_t>(settings.facetedCircleMinVertices) &&
					fitCircle(pts, settings.facetedCircleMaxRelativeError, center, radius) &&
					edgesAreEven(pts, settings.facetedCircleMaxEdgeVariance)) {
					const glm::vec4 color = entity.color;
					const std::string layerName = entity.layer;
					const bool filled = entity.filled;
					const float width = entity.strokeWidthMm;
					const bool dim = entity.fromDimension;
					const std::string lt = entity.linetype;
					const std::vector<float> dash = entity.dashPatternMm;
					entity = detail::makeCircleEntity(center, radius);
					entity.color = color;
					entity.layer = layerName;
					entity.filled = filled;
					entity.strokeWidthMm = width;
					entity.fromDimension = dim;
					entity.linetype = lt;
					entity.dashPatternMm = dash;
					++result.circlesPromoted;
					continue;
				}

				float sweepDeg = 0.f;
				if (!closed && settings.promoteFacetedArcs &&
					pts.size() >= static_cast<std::size_t>(settings.facetedArcMinVertices) &&
					spanIsFacetedArc(pts, 0, pts.size() - 1, settings.facetedCircleMaxRelativeError,
									 center, radius, sweepDeg)) {
					const float startDeg =
						std::atan2(pts.front().y - center.y, pts.front().x - center.x) *
						detail::kRadToDeg;
					const glm::vec4 color = entity.color;
					const std::string layerName = entity.layer;
					const bool filled = entity.filled;
					const float width = entity.strokeWidthMm;
					const bool dim = entity.fromDimension;
					const std::string lt = entity.linetype;
					const std::vector<float> dash = entity.dashPatternMm;
					entity = detail::makeArcEntity(center, radius, startDeg, startDeg + sweepDeg);
					entity.color = color;
					entity.layer = layerName;
					entity.filled = filled;
					entity.strokeWidthMm = width;
					entity.fromDimension = dim;
					entity.linetype = lt;
					entity.dashPatternMm = dash;
					++result.arcsPromoted;
					continue;
				}
			}

			// Filleted outlines / rounded rects / non-circular faceted curves (works on
			// mixed and multi-contour paths too).
			if (settings.promoteFacetedArcs) {
				result.arcsPromoted += promoteArcSpansInPath(entity.path, settings);
			}
		}
	}

	if (result.circlesPromoted > 0 || result.arcsPromoted > 0) {
		detail::recomputeBounds(doc);
	}
	return result;
}

} // namespace dxf
} // namespace rigkit
