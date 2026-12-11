#include <glm/glm.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "DxfInternal.h"
#include "PathEllipticArc.h"
#include "PathFitOps.h"
#include "PathFlatten.h"
#include "PrimitiveVertices.h"

namespace rigkit {
namespace dxf {
namespace detail {
namespace {

using Cmd = ecs::CPath::Cmd;

/// Segment count for a full turn that keeps the chord within @p tolMm.
int segmentsForTolerance(float radius, float tolMm) {
	if (radius <= 0.f) {
		return 12;
	}
	const float tol = tolMm > 0.f ? tolMm : 0.25f;
	const float ratio = std::clamp(1.f - tol / radius, -1.f, 1.f);
	const float step = 2.f * std::acos(ratio);
	if (step <= 1e-5f) {
		return 2048;
	}
	return std::clamp(static_cast<int>(std::ceil(kTwoPi / step)), 12, 2048);
}

glm::vec2 rotateAbout(const glm::vec2& p, const glm::vec2& center, float cosT, float sinT) {
	const glm::vec2 d = p - center;
	return {center.x + d.x * cosT - d.y * sinT, center.y + d.x * sinT + d.y * cosT};
}

/// CArc samples with the entity rotation folded in (CArc itself is axis aligned).
std::vector<glm::vec2> arcPolyline(const ecs::CArc& arc, float rotationDegrees, float tolMm) {
	std::vector<glm::vec2> pts =
		ecs::verticesOf(arc, segmentsForTolerance(arc.majorRadius(), tolMm));
	if (std::abs(rotationDegrees) > 1e-6f) {
		const float rad = rotationDegrees * kDegToRad;
		const float c = std::cos(rad);
		const float s = std::sin(rad);
		const glm::vec2 center{arc.cx, arc.cy};
		for (auto& p : pts) {
			p = rotateAbout(p, center, c, s);
		}
	}
	return pts;
}

ecs::CArc fullTurnOf(const ecs::CEllipse& ellipse) {
	ecs::CArc arc;
	arc.cx = ellipse.cx;
	arc.cy = ellipse.cy;
	arc.rx = ellipse.rx;
	arc.ry = ellipse.ry;
	arc.startAngleDegrees = 0.f;
	arc.endAngleDegrees = 360.f;
	return arc;
}

float chordError(const glm::vec2& mid, const glm::vec2& a, const glm::vec2& b) {
	const glm::vec2 ab = b - a;
	const float len2 = glm::dot(ab, ab);
	if (len2 < 1e-12f) {
		return glm::length(mid - a);
	}
	const float t = glm::dot(mid - a, ab) / len2;
	return glm::length(mid - (a + t * ab));
}

std::vector<glm::vec2> splinePolyline(const ecs::CSpline& spline, float tolMm) {
	if (ecs::verticesOf(spline, 2).empty()) {
		std::vector<glm::vec2> pts =
			spline.controlPoints.empty() ? spline.fitPoints : spline.controlPoints;
		if (spline.closed && pts.size() > 2) {
			pts.push_back(pts.front());
		}
		return pts;
	}

	const float tol = tolMm > 0.f ? tolMm : 0.25f;
	constexpr int kSeeds = 16;
	constexpr int kMaxDepth = 12;
	constexpr int kMaxPoints = 4096;

	std::vector<glm::vec2> pts;
	pts.reserve(static_cast<std::size_t>(kSeeds) + 1);
	int remaining = kMaxPoints;
	pts.push_back(ecs::pointOn(spline, 0.f));

	const auto subdiv = [&](auto& self, const glm::vec2& a, const glm::vec2& b, float t0, float t1,
							int depth) -> void {
		if (remaining <= 0) {
			pts.push_back(b);
			return;
		}
		const float tm = 0.5f * (t0 + t1);
		const glm::vec2 mid = ecs::pointOn(spline, tm);
		if (chordError(mid, a, b) <= tol || depth >= kMaxDepth) {
			pts.push_back(b);
			--remaining;
			return;
		}
		self(self, a, mid, t0, tm, depth + 1);
		self(self, mid, b, tm, t1, depth + 1);
	};

	for (int i = 0; i < kSeeds; ++i) {
		const float t0 = static_cast<float>(i) / static_cast<float>(kSeeds);
		const float t1 = static_cast<float>(i + 1) / static_cast<float>(kSeeds);
		subdiv(subdiv, ecs::pointOn(spline, t0), ecs::pointOn(spline, t1), t0, t1, 0);
	}
	if (spline.closed && pts.size() > 2 && glm::distance(pts.front(), pts.back()) > 1e-6f) {
		pts.push_back(pts.front());
	}
	return pts;
}

/// AutoCAD's construction-point layer never belongs in the artwork extents.
bool skipLayerForBounds(const std::string& name) {
	std::string lower = name;
	std::transform(lower.begin(), lower.end(), lower.begin(),
				   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
	return lower == "defpoints";
}

/**
 * @brief Circular arc described by a polyline bulge (tangent of a quarter sweep).
 * @details The bulge is signed: it carries the whole included angle, so the
 * centre offset along the chord normal and the sweep both come straight out of
 * it - no side-of-the-chord guesswork, and half-turns fall out at h = 0.
 * @return Empty when the bulge is flat or the chord has no length.
 */
std::optional<ecs::CArc> arcFromBulge(const glm::vec2& p1, const glm::vec2& p2, double bulge) {
	if (std::abs(bulge) < 1e-10) {
		return std::nullopt;
	}
	const double chordLen = static_cast<double>(glm::distance(p1, p2));
	const double theta = 4.0 * std::atan(bulge);
	const double halfSin = std::sin(theta * 0.5);
	const double halfTan = std::tan(theta * 0.5);
	if (chordLen < 1e-10 || std::abs(halfSin) < 1e-12) {
		return std::nullopt;
	}

	const double radius = std::abs(chordLen / (2.0 * halfSin));
	const glm::vec2 mid = (p1 + p2) * 0.5f;
	const glm::vec2 chord = p2 - p1;
	const glm::vec2 normal = glm::normalize(glm::vec2(-chord.y, chord.x));
	const float offset =
		std::abs(halfTan) < 1e-9 ? 0.f : static_cast<float>((chordLen * 0.5) / halfTan);
	const glm::vec2 center = mid + normal * offset;

	ecs::CArc arc;
	arc.cx = center.x;
	arc.cy = center.y;
	arc.setRadius(static_cast<float>(radius));
	arc.startAngleDegrees = std::atan2(p1.y - center.y, p1.x - center.x) * kRadToDeg;
	arc.endAngleDegrees = arc.startAngleDegrees + static_cast<float>(theta) * kRadToDeg;
	normalizeArcAngles(arc);
	return arc;
}

glm::vec2 xformVector(const InsertXform& t, glm::vec2 v) {
	v.x *= t.sx;
	v.y *= t.sy;
	if (std::abs(t.angleDegrees) > 1e-9f) {
		const float rad = t.angleDegrees * kDegToRad;
		const float c = std::cos(rad);
		const float s = std::sin(rad);
		v = {c * v.x - s * v.y, s * v.x + c * v.y};
	}
	return v;
}

glm::vec2 xformPoint(const InsertXform& t, const glm::vec2& p) {
	return xformVector(t, p - t.base) + t.offset;
}

/**
 * @brief Move an axis-aligned-plus-rotation arc through an INSERT transform.
 * @details `P(u) = c + major·cos u + minor·sin u` survives any affine map, so the
 * parameter is untouched and only the principal axes have to be recovered (Rytz).
 * That keeps non-uniform block scale exact instead of demoting the arc to chords.
 */
void xformArcAxes(const InsertXform& t, float& cx, float& cy, float& rx, float& ry,
				  float& rotationDegrees, float& startDegrees, float& endDegrees) {
	const float rot = rotationDegrees * kDegToRad;
	const float cr = std::cos(rot);
	const float sr = std::sin(rot);
	const glm::vec2 major = xformVector(t, {rx * cr, rx * sr});
	const glm::vec2 minor = xformVector(t, {-ry * sr, ry * cr});
	const glm::vec2 center = xformPoint(t, {cx, cy});

	cx = center.x;
	cy = center.y;

	const float mm = glm::dot(major, major);
	const float nn = glm::dot(minor, minor);
	const float mn = glm::dot(major, minor);
	float uStar = 0.f;
	if (std::abs(mn) > 1e-12f || std::abs(mm - nn) > 1e-12f) {
		uStar = 0.5f * std::atan2(2.f * mn, mm - nn);
	}
	const float cu = std::cos(uStar);
	const float su = std::sin(uStar);
	const glm::vec2 axisA = major * cu + minor * su;
	const glm::vec2 axisB = minor * cu - major * su;

	rx = glm::length(axisA);
	ry = glm::length(axisB);
	if (rx <= 1e-9f) {
		return;
	}
	rotationDegrees = std::atan2(axisA.y, axisA.x) * kRadToDeg;

	// A mirroring transform flips the parameter direction with the handedness.
	const float handed = (axisA.x * axisB.y - axisA.y * axisB.x) < 0.f ? -1.f : 1.f;
	const float shift = uStar * kRadToDeg;
	startDegrees = handed * (startDegrees - shift);
	endDegrees = handed * (endDegrees - shift);
}

std::string cleanDxfText(std::string s) {
	std::string out;
	out.reserve(s.size());
	for (std::size_t i = 0; i < s.size(); ++i) {
		if (i + 2 < s.size() && s[i] == '%' && s[i + 1] == '%') {
			const char code = static_cast<char>(std::tolower(static_cast<unsigned char>(s[i + 2])));
			if (code == 'd') {
				out += " deg";
				i += 2;
				continue;
			}
			if (code == 'c') {
				out += "D";
				i += 2;
				continue;
			}
			if (code == 'p') {
				out += "+/-";
				i += 2;
				continue;
			}
		}
		if (s[i] == '\\' && i + 1 < s.size()) {
			const char n = s[i + 1];
			if (n == 'P' || n == 'p' || n == '~') {
				out.push_back(' ');
				++i;
				continue;
			}
			if (n == '\\' || n == '{' || n == '}') {
				out.push_back(n);
				++i;
				continue;
			}
			// Skip a formatting code until ';' or end of token.
			std::size_t j = i + 1;
			while (j < s.size() && s[j] != ';' && s[j] != '\\' && s[j] != '{') {
				++j;
			}
			if (j < s.size() && s[j] == ';') {
				i = j;
				continue;
			}
		}
		if (s[i] == '{' || s[i] == '}') {
			continue;
		}
		out.push_back(s[i]);
	}
	return out;
}

glm::vec2 ellipsePoint(float cx, float cy, float rx, float ry, float angleDeg, float rotDeg) {
	const float a = angleDeg * kDegToRad;
	const float localX = rx * std::cos(a);
	const float localY = ry * std::sin(a);
	if (std::abs(rotDeg) < 1e-6f) {
		return {cx + localX, cy + localY};
	}
	const float r = rotDeg * kDegToRad;
	const float c = std::cos(r);
	const float s = std::sin(r);
	return {cx + c * localX - s * localY, cy + s * localX + c * localY};
}

/** @brief Append SVG ArcTo slices for a CArc (full turns become two half-arcs). */
void appendArcCommands(ecs::CPath& path, const ecs::CArc& arc, float rotationDegrees,
					   bool closePie) {
	const float start = arc.startAngleDegrees;
	float end = arc.endAngleDegrees;
	float sweep = end - start;
	if (std::abs(sweep) < 1e-4f) {
		return;
	}
	if (sweepIsFullTurn(start, end)) {
		sweep = sweep >= 0.f ? 360.f : -360.f;
		end = start + sweep;
	}

	const glm::vec2 p0 = ellipsePoint(arc.cx, arc.cy, arc.rx, arc.ry, start, rotationDegrees);
	if (path.commands.empty()) {
		path.commands.push_back({Cmd::MoveTo, p0, {}, {}});
	} else {
		path.commands.push_back({Cmd::LineTo, p0, {}, {}});
	}

	auto emitSlice = [&](float a0, float a1) {
		const float slice = a1 - a0;
		if (std::abs(slice) < 1e-4f) {
			return;
		}
		const glm::vec2 p1 = ellipsePoint(arc.cx, arc.cy, arc.rx, arc.ry, a1, rotationDegrees);
		path.commands.push_back(path::makeArcTo(p1, std::abs(arc.rx), std::abs(arc.ry),
												rotationDegrees, std::abs(slice) > 180.f,
												slice > 0.f));
	};

	// Full turns need two ArcTos (SVG ArcTo cannot close a full ellipse alone).
	if (std::abs(sweep) >= 359.9f) {
		const float mid = start + 0.5f * sweep;
		emitSlice(start, mid);
		emitSlice(mid, end);
	} else {
		emitSlice(start, end);
	}
	if (closePie) {
		path.commands.push_back({Cmd::LineTo, {arc.cx, arc.cy}, {}, {}});
		path.commands.push_back({Cmd::Close, {}, {}, {}});
	} else if (std::abs(sweep) >= 359.9f) {
		path.commands.push_back({Cmd::Close, {}, {}, {}});
	}
}

} // namespace

// -------------------- Colour & linetype helpers --------------------

glm::vec4 color24ToRgba(int color24) {
	if (color24 < 0) {
		return {0.f, 0.f, 0.f, 1.f};
	}
	return {static_cast<float>((color24 >> 16) & 0xFF) / 255.f,
			static_cast<float>((color24 >> 8) & 0xFF) / 255.f,
			static_cast<float>(color24 & 0xFF) / 255.f, 1.f};
}

/// Fallback hue for layers that say BYLAYER without ever declaring a colour.
glm::vec4 paletteColor(int index) {
	static const glm::vec4 kPalette[] = {{1.00f, 0.31f, 0.31f, 1.f}, {0.31f, 0.78f, 0.31f, 1.f},
										 {0.31f, 0.55f, 1.00f, 1.f}, {1.00f, 0.78f, 0.24f, 1.f},
										 {0.78f, 0.31f, 1.00f, 1.f}, {0.31f, 0.86f, 0.86f, 1.f},
										 {1.00f, 0.55f, 0.24f, 1.f}, {0.78f, 0.78f, 0.78f, 1.f}};
	const int count = static_cast<int>(sizeof(kPalette) / sizeof(kPalette[0]));
	return kPalette[((index % count) + count) % count];
}

std::string upperAscii(std::string s) {
	for (char& c : s) {
		if (c >= 'a' && c <= 'z') {
			c = static_cast<char>(c - 'a' + 'A');
		}
	}
	return s;
}

/**
 * @brief Standard AutoCAD ISO / ACAD linetype fallback definitions (mm).
 * @details Used when an entity references a standard name not defined in LTYPE.
 */
std::vector<double> builtinLinetypeDashes(const std::string& upperName) {
	if (upperName == "DASHED" || upperName == "ACAD_ISO02W100") {
		return {12.0, -3.0};
	}
	if (upperName == "DASHED2") {
		return {6.0, -3.0};
	}
	if (upperName == "DASHEDX2") {
		return {24.0, -6.0};
	}
	if (upperName == "HIDDEN") {
		return {6.35, -3.175};
	}
	if (upperName == "HIDDEN2") {
		return {3.175, -1.5875};
	}
	if (upperName == "HIDDENX2") {
		return {12.7, -6.35};
	}
	if (upperName == "CENTER" || upperName == "ACAD_ISO08W100") {
		return {24.0, -3.0, 6.0, -3.0};
	}
	if (upperName == "CENTER2") {
		return {12.0, -1.5, 3.0, -1.5};
	}
	if (upperName == "CENTERX2") {
		return {48.0, -6.0, 12.0, -6.0};
	}
	if (upperName == "DASHDOT" || upperName == "ACAD_ISO04W100") {
		return {12.0, -3.0, 0.0, -3.0};
	}
	if (upperName == "DASHDOT2") {
		return {6.0, -1.5, 0.0, -1.5};
	}
	if (upperName == "DASHDOTX2") {
		return {24.0, -6.0, 0.0, -6.0};
	}
	if (upperName == "DOT" || upperName == "ACAD_ISO07W100") {
		return {0.0, -3.0};
	}
	if (upperName == "DOT2") {
		return {0.0, -1.5};
	}
	if (upperName == "DOTX2") {
		return {0.0, -6.0};
	}
	if (upperName == "PHANTOM" || upperName == "ACAD_ISO05W100") {
		return {24.0, -3.0, 0.0, -3.0, 0.0, -3.0};
	}
	if (upperName == "PHANTOM2") {
		return {12.0, -1.5, 0.0, -1.5, 0.0, -1.5};
	}
	if (upperName == "DIVIDE" || upperName == "ACAD_ISO06W100") {
		return {12.0, -3.0, 0.0, -3.0, 0.0, -3.0};
	}
	if (upperName == "ACAD_ISO03W100") {
		return {12.0, -18.0};
	}
	return {};
}

/**
 * @brief Convert DXF signed LTYPE pattern elements (+dash, 0 dot, -gap) to
 * alternating positive SVG dash lengths [on, off, on, off, ...] in mm.
 */
std::vector<float> dxfElementsToSvgDashMm(const std::vector<double>& raw, float scale) {
	if (raw.empty() || !(scale > 0.f)) {
		return {};
	}
	bool hasGap = false;
	double gapSum = 0.0;
	int gapCount = 0;
	for (double v : raw) {
		if (v < -1e-9) {
			hasGap = true;
			gapSum += -v;
			++gapCount;
		}
	}
	if (!hasGap) {
		return {};
	}
	const float dotMm = std::max(
		0.15f, std::min(0.5f, static_cast<float>((gapSum / std::max(1, gapCount)) * scale * 0.12)));

	struct Run {
		bool on = true;
		float len = 0.f;
	};
	std::vector<Run> runs;
	runs.reserve(raw.size());
	for (double v : raw) {
		const bool on = v >= -1e-9;
		const float len = (std::abs(v) <= 1e-9) ? dotMm : static_cast<float>(std::abs(v)) * scale;
		if (!runs.empty() && runs.back().on == on) {
			runs.back().len += len;
		} else {
			runs.push_back({on, len});
		}
	}
	// Rotate so pattern starts with an "on" dash.
	if (!runs.empty() && !runs.front().on) {
		Run first = runs.front();
		runs.erase(runs.begin());
		if (!runs.empty() && !runs.back().on) {
			runs.back().len += first.len;
		} else {
			runs.push_back(first);
		}
	}
	if (runs.size() < 2) {
		return {};
	}
	std::vector<float> out;
	out.reserve(runs.size() + 1);
	for (const auto& r : runs) {
		out.push_back(std::max(1e-3f, r.len));
	}
	if ((out.size() & 1u) != 0u) {
		out.push_back(out.back());
	}
	return out;
}

/** @brief Convert SVG alternating [on, off, ...] dash lengths to DXF signed group-49 elements. */
std::vector<double> svgDashToDxfElements(const std::vector<float>& dash, double& outTotalLen) {
	outTotalLen = 0.0;
	std::vector<float> pat;
	pat.reserve(dash.size() * 2);
	for (float v : dash) {
		if (!std::isfinite(v) || v < 0.f) {
			return {};
		}
		pat.push_back(v);
	}
	if (pat.empty()) {
		return {};
	}
	if ((pat.size() & 1u) != 0u) {
		pat.insert(pat.end(), pat.begin(), pat.end());
	}
	std::vector<double> elems;
	elems.reserve(pat.size());
	for (std::size_t i = 0; i < pat.size(); ++i) {
		const bool on = (i & 1u) == 0u;
		const double len = static_cast<double>(pat[i]);
		elems.push_back(on ? len : -std::max(1e-4, len));
		outTotalLen += std::abs(elems.back());
	}
	if (outTotalLen <= 1e-6) {
		elems.clear();
		outTotalLen = 0.0;
	}
	return elems;
}

// -------------------- Geometry & bounds --------------------

bool sweepIsFullTurn(float startDegrees, float endDegrees) {
	return std::abs(endDegrees - startDegrees) >= 359.9f;
}

/// Contours in document space. Path keeps its curves; the rest are sampled.
std::vector<std::vector<glm::vec2>> contoursOfEntity(const Entity& entity, float tolMm) {
	switch (entity.kind) {
	case Entity::Kind::Path:
		return path::flattenPathContours(entity.path, tolMm);
	case Entity::Kind::Arc: {
		auto pts = arcPolyline(entity.arc, entity.rotationDegrees, tolMm);
		if (pts.size() < 2) {
			return {};
		}
		return {std::move(pts)};
	}
	case Entity::Kind::Ellipse: {
		auto pts = arcPolyline(fullTurnOf(entity.ellipse), entity.rotationDegrees, tolMm);
		if (pts.size() < 2) {
			return {};
		}
		return {std::move(pts)};
	}
	case Entity::Kind::Spline: {
		auto pts = splinePolyline(entity.spline, tolMm);
		if (pts.size() < 2) {
			return {};
		}
		return {std::move(pts)};
	}
	case Entity::Kind::Point:
	case Entity::Kind::Text:
	case Entity::Kind::Image:
	case Entity::Kind::XLine:
	case Entity::Kind::Ray:
		return {};
	}
	return {};
}

/// Single point of a Point entity; false when the entity carries no anchor.
bool pointOfEntity(const Entity& entity, glm::vec2& out) {
	if (entity.kind != Entity::Kind::Point || entity.path.commands.empty()) {
		return false;
	}
	out = entity.path.commands.front().p;
	return true;
}

void recomputeBounds(Document& doc) {
	Bounds b;
	for (const auto& layer : doc.layers) {
		if (skipLayerForBounds(layer.name)) {
			continue;
		}
		for (const auto& entity : layer.entities) {
			if (entity.kind == Entity::Kind::Text) {
				b.add(entity.text.baseline);
				continue;
			}
			if (entity.kind == Entity::Kind::Image) {
				b.add(entity.image.pos);
				b.add(entity.image.pos + entity.image.size);
				continue;
			}
			if (entity.kind == Entity::Kind::XLine || entity.kind == Entity::Kind::Ray) {
				b.add(entity.xlineOrigin);
				continue;
			}
			glm::vec2 point{0.f, 0.f};
			if (pointOfEntity(entity, point)) {
				b.add(point);
				continue;
			}
			for (const auto& contour : contoursOfEntity(entity, 0.25f)) {
				for (const auto& p : contour) {
					b.add(p);
				}
			}
		}
	}
	doc.minX = b.empty ? 0.f : b.minX;
	doc.minY = b.empty ? 0.f : b.minY;
	doc.contentW = b.empty ? 0.f : (b.maxX - b.minX);
	doc.contentH = b.empty ? 0.f : (b.maxY - b.minY);
}

// -------------------- Entity construction --------------------

Entity makePolylineEntity(const std::vector<glm::vec2>& pts) {
	Entity e;
	e.kind = Entity::Kind::Path;
	if (pts.size() < 2) {
		return e;
	}
	std::size_t last = pts.size();
	bool close = false;
	if (pts.size() > 2 && glm::distance(pts.front(), pts.back()) < 1e-6f) {
		--last;
		close = true;
	}
	e.path.commands.push_back({Cmd::MoveTo, pts[0], {}, {}});
	for (std::size_t i = 1; i < last; ++i) {
		e.path.commands.push_back({Cmd::LineTo, pts[i], {}, {}});
	}
	if (close) {
		e.path.commands.push_back({Cmd::Close, {}, {}, {}});
	}
	return e;
}

Entity makeLineEntity(const glm::vec2& a, const glm::vec2& b) {
	Entity e;
	e.kind = Entity::Kind::Path;
	e.path.commands.push_back({Cmd::MoveTo, a, {}, {}});
	e.path.commands.push_back({Cmd::LineTo, b, {}, {}});
	return e;
}

Entity makeCircleEntity(const glm::vec2& center, float radius) {
	Entity e;
	e.kind = Entity::Kind::Ellipse;
	e.ellipse.cx = center.x;
	e.ellipse.cy = center.y;
	e.ellipse.rx = radius;
	e.ellipse.ry = radius;
	return e;
}

Entity makeArcEntity(const glm::vec2& center, float radius, float startDegrees, float endDegrees) {
	Entity e;
	e.kind = Entity::Kind::Arc;
	e.arc.cx = center.x;
	e.arc.cy = center.y;
	e.arc.setRadius(radius);
	e.arc.startAngleDegrees = startDegrees;
	e.arc.endAngleDegrees = endDegrees;
	return e;
}

/**
 * @brief DXF ELLIPSE data as a typed entity.
 * @details A full turn is an Ellipse; anything shorter is an elliptical Arc.
 * Both carry the major-axis angle in `rotationDegrees`.
 */
Entity makeEllipseEntity(const glm::vec2& center, const glm::vec2& majorAxis, float ratio,
						 double startParam, double endParam) {
	Entity e;
	const float majorLen = glm::length(majorAxis);
	const float minorLen = majorLen * ratio;
	e.rotationDegrees = std::atan2(majorAxis.y, majorAxis.x) * kRadToDeg;

	// DXF ellipse parameters run counter-clockwise from angle1 to angle2.
	double start = startParam;
	double end = endParam;
	while (end < start) {
		end += kTwoPiD;
	}
	if (end - start >= kTwoPiD - 1e-6) {
		e.kind = Entity::Kind::Ellipse;
		e.ellipse.cx = center.x;
		e.ellipse.cy = center.y;
		e.ellipse.rx = majorLen;
		e.ellipse.ry = minorLen;
		return e;
	}
	e.kind = Entity::Kind::Arc;
	e.arc.cx = center.x;
	e.arc.cy = center.y;
	e.arc.rx = majorLen;
	e.arc.ry = minorLen;
	e.arc.startAngleDegrees = static_cast<float>(start) * kRadToDeg;
	e.arc.endAngleDegrees = static_cast<float>(end) * kRadToDeg;
	return e;
}

Entity makeTextEntity(const std::string& utf8, const glm::vec2& baseline, float height,
					  float rotationDegrees) {
	Entity e;
	e.kind = Entity::Kind::Text;
	e.text.text = cleanDxfText(utf8);
	e.text.size = height > 0.f ? height : 2.5f;
	e.text.baseline = baseline;
	e.text.rotationDegrees = rotationDegrees;
	return e;
}

Entity makeXLineEntity(Entity::Kind kind, const glm::vec2& origin, const glm::vec2& dir) {
	Entity e;
	e.kind = kind;
	e.xlineOrigin = origin;
	const float len = glm::length(dir);
	e.xlineDir = len > 1e-12f ? dir / len : glm::vec2{1.f, 0.f};
	return e;
}

/// Put the start angle in [0, 360) without touching the sweep.
void normalizeArcAngles(ecs::CArc& arc) {
	const float sweep = arc.endAngleDegrees - arc.startAngleDegrees;
	float start = std::fmod(arc.startAngleDegrees, 360.f);
	if (start < 0.f) {
		start += 360.f;
	}
	arc.startAngleDegrees = start;
	arc.endAngleDegrees = start + sweep;
}

/**
 * @brief Split a bulge polyline into straight Path runs and standalone Arc entities.
 * @details Arcs stay exact instead of riding along as chords on a CPath.
 */
void appendBulgePolyline(const std::vector<BulgeVertex>& verts, bool closed,
						 std::vector<Entity>& out) {
	const std::size_t count = verts.size();
	if (count < 2) {
		return;
	}
	const std::size_t segments = closed ? count : count - 1;

	std::vector<glm::vec2> run;
	auto flushRun = [&]() {
		if (run.size() >= 2) {
			out.push_back(makePolylineEntity(run));
		}
		run.clear();
	};

	for (std::size_t i = 0; i < segments; ++i) {
		const glm::vec2 a = verts[i].pos;
		const glm::vec2 b = verts[(i + 1) % count].pos;
		if (auto arc = arcFromBulge(a, b, verts[i].bulge)) {
			flushRun();
			Entity e;
			e.kind = Entity::Kind::Arc;
			e.arc = *arc;
			out.push_back(std::move(e));
			continue;
		}
		if (run.empty()) {
			run.push_back(a);
		}
		run.push_back(b);
	}
	flushRun();
}

Entity xformEntity(const Entity& src, const InsertXform& t) {
	Entity e = src;
	switch (e.kind) {
	case Entity::Kind::Path:
	case Entity::Kind::Point: {
		const float rad = t.angleDegrees * kDegToRad;
		const float ca = std::cos(rad);
		const float sa = std::sin(rad);
		for (auto& cmd : e.path.commands) {
			if (cmd.type == Cmd::CubicTo) {
				cmd.c1 = xformPoint(t, cmd.c1);
				cmd.c2 = xformPoint(t, cmd.c2);
			} else if (cmd.type == Cmd::QuadTo) {
				cmd.c1 = xformPoint(t, cmd.c1);
			} else if (cmd.type == Cmd::ArcTo) {
				path::applyLinear(cmd, ca * t.sx, sa * t.sx, -sa * t.sy, ca * t.sy);
			}
			if (cmd.type != Cmd::Close) {
				cmd.p = xformPoint(t, cmd.p);
			}
		}
		break;
	}
	case Entity::Kind::Arc:
		xformArcAxes(t, e.arc.cx, e.arc.cy, e.arc.rx, e.arc.ry, e.rotationDegrees,
					 e.arc.startAngleDegrees, e.arc.endAngleDegrees);
		break;
	case Entity::Kind::Ellipse: {
		float start = 0.f;
		float end = 360.f;
		xformArcAxes(t, e.ellipse.cx, e.ellipse.cy, e.ellipse.rx, e.ellipse.ry, e.rotationDegrees,
					 start, end);
		break;
	}
	case Entity::Kind::Spline:
		for (auto& p : e.spline.controlPoints) {
			p = xformPoint(t, p);
		}
		for (auto& p : e.spline.fitPoints) {
			p = xformPoint(t, p);
		}
		break;
	case Entity::Kind::Text:
		e.text.baseline = xformPoint(t, e.text.baseline);
		e.text.rotationDegrees += t.angleDegrees;
		e.text.size *= std::max(std::abs(t.sx), std::abs(t.sy));
		break;
	case Entity::Kind::Image:
		e.image.pos = xformPoint(t, e.image.pos);
		e.image.size.x *= std::abs(t.sx);
		e.image.size.y *= std::abs(t.sy);
		break;
	case Entity::Kind::XLine:
	case Entity::Kind::Ray:
		e.xlineOrigin = xformPoint(t, e.xlineOrigin);
		e.xlineDir = xformVector(t, e.xlineDir);
		break;
	}
	const float avgScale = 0.5f * (std::abs(t.sx) + std::abs(t.sy));
	if (avgScale > 1e-6f && std::abs(avgScale - 1.f) > 1e-6f) {
		for (float& d : e.dashPatternMm) {
			d *= avgScale;
		}
	}
	return e;
}

// Clip infinite / half line to an AABB (Liang-Barsky).
bool clipAxisLine(const glm::vec2& origin, const glm::vec2& dir, float minX, float minY, float maxX,
				  float maxY, bool ray, glm::vec2& a, glm::vec2& b) {
	if (maxX <= minX || maxY <= minY) {
		return false;
	}
	float t0 = ray ? 0.f : -1e6f;
	float t1 = 1e6f;
	const float p[4] = {-dir.x, dir.x, -dir.y, dir.y};
	const float q[4] = {origin.x - minX, maxX - origin.x, origin.y - minY, maxY - origin.y};
	for (int i = 0; i < 4; ++i) {
		if (std::abs(p[i]) < 1e-12f) {
			if (q[i] < 0.f) {
				return false;
			}
			continue;
		}
		const float t = q[i] / p[i];
		if (p[i] < 0.f) {
			t0 = std::max(t0, t);
		} else {
			t1 = std::min(t1, t);
		}
	}
	if (t0 > t1) {
		return false;
	}
	a = origin + dir * t0;
	b = origin + dir * t1;
	return glm::length(b - a) > 1e-6f;
}

ecs::CPath pathOfEntity(const Entity& entity, float tolMm) {
	if (entity.kind == Entity::Kind::Path) {
		return entity.path;
	}
	if (entity.kind == Entity::Kind::Point || entity.kind == Entity::Kind::Text ||
		entity.kind == Entity::Kind::Image || entity.kind == Entity::Kind::XLine ||
		entity.kind == Entity::Kind::Ray) {
		return {};
	}

	if (entity.kind == Entity::Kind::Arc) {
		ecs::CPath path;
		appendArcCommands(path, entity.arc, entity.rotationDegrees, entity.arc.pie);
		return path;
	}
	if (entity.kind == Entity::Kind::Ellipse) {
		ecs::CPath path;
		appendArcCommands(path, fullTurnOf(entity.ellipse), entity.rotationDegrees, false);
		return path;
	}

	const float sampleTol = std::min(tolMm > 0.f ? tolMm * 0.5f : 0.05f, 0.05f);
	auto pts = splinePolyline(entity.spline, sampleTol);
	if (pts.size() < 2) {
		return {};
	}
	pathEdit::CurveFitOptions fitOpts;
	fitOpts.tolMm = tolMm > 0.f ? tolMm : 0.1f;
	fitOpts.cornerAngleDeg = 35.f;
	fitOpts.preferArcs = false;
	return pathEdit::fitPolylineToPath(pts, entity.spline.closed, fitOpts);
}

/// Anchors of a single-contour straight polyline; false when curves are present.
bool polylineAnchors(const ecs::CPath& path, std::vector<glm::vec2>& out, bool& closed) {
	out.clear();
	closed = false;
	int moveCount = 0;
	for (const auto& cmd : path.commands) {
		switch (cmd.type) {
		case Cmd::MoveTo:
			if (++moveCount > 1) {
				return false;
			}
			out.push_back(cmd.p);
			break;
		case Cmd::LineTo:
			out.push_back(cmd.p);
			break;
		case Cmd::Close:
			closed = true;
			break;
		default:
			return false;
		}
	}
	if (out.size() >= 2 && glm::distance(out.front(), out.back()) < 1e-5f) {
		out.pop_back();
		closed = true;
	}
	return out.size() >= 2;
}

} // namespace detail
} // namespace dxf
} // namespace rigkit
