#include <glm/glm.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <ios>
#include <map>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "DxfInternal.h"
#include "PathEllipticArc.h"
#include "dl_attributes.h"
#include "dl_codes.h"
#include "dl_dxf.h"
#include "dl_entities.h"
#include "dl_writer_ascii.h"

namespace rigkit {
namespace dxf {
namespace detail {
namespace {

using Cmd = ecs::CPath::Cmd;

/// Chord error used when a curve has to leave the typed lane (DXF write).
constexpr float kExportTolerance = 0.05f;

void writeArcOrEllipse(DL_Dxf& dxf, DL_WriterA& dw, const DL_Attributes& attrib, float cx, float cy,
					   float rx, float ry, float rotationDegrees, float startDegrees,
					   float endDegrees) {
	if (rx <= 0.f || ry <= 0.f) {
		return;
	}
	// DXF only stores counter-clockwise sweeps; a clockwise arc is the same
	// geometry read the other way round.
	if (endDegrees < startDegrees) {
		std::swap(startDegrees, endDegrees);
	}
	while (startDegrees < 0.f) {
		startDegrees += 360.f;
		endDegrees += 360.f;
	}
	while (startDegrees >= 360.f) {
		startDegrees -= 360.f;
		endDegrees -= 360.f;
	}
	if (endDegrees - startDegrees > 360.f) {
		endDegrees = startDegrees + 360.f;
	}

	if (std::abs(rx - ry) <= 1e-4f * std::max(rx, ry) && std::abs(rotationDegrees) < 1e-4f) {
		dxf.writeArc(dw, DL_ArcData(cx, cy, 0.0, rx, startDegrees, endDegrees), attrib);
		return;
	}

	float majorLen = rx;
	float minorLen = ry;
	float majorAngle = rotationDegrees;
	float startParam = startDegrees;
	float endParam = endDegrees;
	if (minorLen > majorLen) {
		// DXF wants ratio = minor / major <= 1, so step to the other axis.
		std::swap(majorLen, minorLen);
		majorAngle += 90.f;
		startParam -= 90.f;
		endParam -= 90.f;
	}
	const float rad = majorAngle * kDegToRad;
	dxf.writeEllipse(dw,
					 DL_EllipseData(cx, cy, 0.0, majorLen * std::cos(rad), majorLen * std::sin(rad),
									0.0, minorLen / majorLen, startParam * kDegToRad,
									endParam * kDegToRad),
					 attrib);
}

bool writeSplineEntity(DL_Dxf& dxf, DL_WriterA& dw, const ecs::CSpline& spline,
					   const DL_Attributes& attrib) {
	const int degree = spline.degree;
	const int nControl = static_cast<int>(spline.controlPoints.size());
	const int nKnots = static_cast<int>(spline.knots.size());
	const int nFit = static_cast<int>(spline.fitPoints.size());
	if (degree < 1 || nControl < degree + 1 || nKnots != nControl + degree + 1) {
		return false;
	}

	dxf.writeSpline(dw, DL_SplineData(degree, nKnots, nControl, nFit, spline.closed ? 1 : 0),
					attrib);
	for (float k : spline.knots) {
		dxf.writeKnot(dw, DL_KnotData(k));
	}
	for (std::size_t i = 0; i < spline.controlPoints.size(); ++i) {
		const double w = i < spline.weights.size() ? spline.weights[i] : 1.0;
		dxf.writeControlPoint(
			dw, DL_ControlPointData(spline.controlPoints[i].x, spline.controlPoints[i].y, 0.0, w));
	}
	for (const auto& p : spline.fitPoints) {
		dxf.writeFitPoint(dw, DL_FitPointData(p.x, p.y, 0.0));
	}
	return true;
}

void writeContours(DL_Dxf& dxf, DL_WriterA& dw, const Entity& entity, const DL_Attributes& attrib) {
	auto contours = contoursOfEntity(entity, kExportTolerance);
	for (auto& contour : contours) {
		bool closed = false;
		if (contour.size() > 2 && glm::distance(contour.front(), contour.back()) < 1e-6f) {
			contour.pop_back();
			closed = true;
		}
		if (contour.size() < 2) {
			continue;
		}
		dxf.writePolyline(
			dw, DL_PolylineData(static_cast<int>(contour.size()), 0, 0, closed ? 1 : 0), attrib);
		for (const auto& v : contour) {
			dxf.writeVertex(dw, DL_VertexData(v.x, v.y, 0.0));
		}
		dxf.writePolylineEnd(dw);
	}
}

bool writeFilledHatch(DL_Dxf& dxf, DL_WriterA& dw, const Entity& entity,
					  const DL_Attributes& attrib) {
	auto contours = contoursOfEntity(entity, kExportTolerance);
	int loops = 0;
	for (auto& contour : contours) {
		if (contour.size() > 2 && glm::distance(contour.front(), contour.back()) < 1e-6f) {
			contour.pop_back();
		}
		if (contour.size() >= 3) {
			++loops;
		}
	}
	if (loops <= 0) {
		return false;
	}
	const DL_HatchData hatch(loops, true, 1.0, 0.0, "SOLID");
	dxf.writeHatch1(dw, hatch, attrib);
	for (const auto& contour : contours) {
		if (contour.size() < 3) {
			continue;
		}
		const int n = static_cast<int>(contour.size());
		dxf.writeHatchLoop1(dw, DL_HatchLoopData(n));
		for (int i = 0; i < n; ++i) {
			const auto& a = contour[static_cast<std::size_t>(i)];
			const auto& b = contour[static_cast<std::size_t>((i + 1) % n)];
			dxf.writeHatchEdge(dw, DL_HatchEdgeData(a.x, a.y, b.x, b.y));
		}
		dxf.writeHatchLoop2(dw, DL_HatchLoopData(n));
	}
	dxf.writeHatch2(dw, hatch, attrib);
	return true;
}

struct PendingImageWrite {
	unsigned long handle = 0;
	DL_ImageData data{"", 0, 0, 0, 1, 0, 0, 0, 1, 0, 1, 1, 50, 50, 0};
};

struct WriteFlags {
	bool flattenCurves = false;
	bool flattenSplines = false;
	bool isR12 = false;
};

struct PathExportSeg {
	enum class Kind : uint8_t { Line, CircularArc, EllipticArc, Cubic } kind = Kind::Line;
	glm::vec2 p0{0.f, 0.f};
	glm::vec2 p1{0.f, 0.f};
	glm::vec2 c1{0.f, 0.f};
	glm::vec2 c2{0.f, 0.f};
	path::ArcCenter arc;
};

/// Emit a contiguous run of straight segments and circular arcs as LINE / ARC / CIRCLE / bulge
/// LWPOLYLINE.
void writeBulgeRun(DL_Dxf& dxf, DL_WriterA& dw, const DL_Attributes& attrib,
				   const std::vector<PathExportSeg>& segs, bool closed) {
	if (segs.empty()) {
		return;
	}
	if (!closed && segs.size() == 1) {
		const auto& s = segs[0];
		if (s.kind == PathExportSeg::Kind::Line) {
			dxf.writeLine(dw, DL_LineData(s.p0.x, s.p0.y, 0.0, s.p1.x, s.p1.y, 0.0), attrib);
			return;
		}
		if (s.kind == PathExportSeg::Kind::CircularArc) {
			const float startDeg = (s.arc.phi + s.arc.theta1) * kRadToDeg;
			const float endDeg = (s.arc.phi + s.arc.theta1 + s.arc.dTheta) * kRadToDeg;
			writeArcOrEllipse(dxf, dw, attrib, s.arc.center.x, s.arc.center.y, s.arc.rx, s.arc.ry,
							  0.f, startDeg, endDeg);
			return;
		}
	}
	if (closed && segs.size() == 2 && segs[0].kind == PathExportSeg::Kind::CircularArc &&
		segs[1].kind == PathExportSeg::Kind::CircularArc) {
		const auto& a = segs[0].arc;
		const auto& b = segs[1].arc;
		const float rRef = std::max(a.rx, b.rx);
		const float sweepDeg = std::abs(a.dTheta + b.dTheta) * kRadToDeg;
		if (rRef > 1e-4f && glm::distance(a.center, b.center) <= 1e-3f * rRef &&
			std::abs(a.rx - b.rx) <= 1e-3f * rRef && sweepDeg >= 359.f && sweepDeg <= 361.f) {
			dxf.writeCircle(dw, DL_CircleData(a.center.x, a.center.y, 0.0, a.rx), attrib);
			return;
		}
	}

	std::vector<BulgeVertex> verts;
	verts.reserve(segs.size() + 2);
	constexpr float kMaxSingleBulgeRad = 350.f * kDegToRad;
	for (const auto& s : segs) {
		if (s.kind == PathExportSeg::Kind::Line) {
			verts.push_back({s.p0, 0.0});
		} else {
			if (std::abs(s.arc.dTheta) > kMaxSingleBulgeRad) {
				const float half = 0.5f * s.arc.dTheta;
				const float midAngle = s.arc.phi + s.arc.theta1 + half;
				const glm::vec2 midPt{s.arc.center.x + s.arc.rx * std::cos(midAngle),
									  s.arc.center.y + s.arc.ry * std::sin(midAngle)};
				const double halfBulge = std::tan(static_cast<double>(half) * 0.25);
				verts.push_back({s.p0, halfBulge});
				verts.push_back({midPt, halfBulge});
			} else {
				const double bulge = std::tan(static_cast<double>(s.arc.dTheta) * 0.25);
				verts.push_back({s.p0, bulge});
			}
		}
	}
	if (!closed) {
		verts.push_back({segs.back().p1, 0.0});
	}
	if (verts.size() < 2) {
		return;
	}
	dxf.writePolyline(dw, DL_PolylineData(static_cast<int>(verts.size()), 0, 0, closed ? 1 : 0),
					  attrib);
	for (const auto& v : verts) {
		dxf.writeVertex(dw, DL_VertexData(v.pos.x, v.pos.y, 0.0, v.bulge));
	}
	dxf.writePolylineEnd(dw);
}

/// Emit a contiguous chain of cubic Beziers as one exact clamped degree-3 SPLINE (or polyline if
/// flattened).
void writeCubicRun(DL_Dxf& dxf, DL_WriterA& dw, const DL_Attributes& attrib,
				   const std::vector<PathExportSeg>& segs, bool closed, const WriteFlags& flags) {
	if (segs.empty()) {
		return;
	}
	if (flags.flattenSplines) {
		ecs::CPath tmp;
		tmp.commands.push_back({Cmd::MoveTo, segs[0].p0, {}, {}});
		for (const auto& s : segs) {
			tmp.commands.push_back({Cmd::CubicTo, s.p1, s.c1, s.c2});
		}
		if (closed) {
			tmp.commands.push_back({Cmd::Close, {}, {}, {}});
		}
		Entity fallback;
		fallback.kind = Entity::Kind::Path;
		fallback.path = std::move(tmp);
		writeContours(dxf, dw, fallback, attrib);
		return;
	}

	ecs::CSpline spline;
	spline.degree = 3;
	spline.closed = closed;
	const int k = static_cast<int>(segs.size());
	spline.controlPoints.reserve(static_cast<std::size_t>(3 * k + 1));
	spline.controlPoints.push_back(segs[0].p0);
	for (const auto& s : segs) {
		spline.controlPoints.push_back(s.c1);
		spline.controlPoints.push_back(s.c2);
		spline.controlPoints.push_back(s.p1);
	}
	spline.knots.reserve(static_cast<std::size_t>(3 * k + 5));
	for (int i = 0; i < 4; ++i) {
		spline.knots.push_back(0.f);
	}
	for (int j = 1; j < k; ++j) {
		const float kv = static_cast<float>(j);
		spline.knots.push_back(kv);
		spline.knots.push_back(kv);
		spline.knots.push_back(kv);
	}
	for (int i = 0; i < 4; ++i) {
		spline.knots.push_back(static_cast<float>(k));
	}
	writeSplineEntity(dxf, dw, spline, attrib);
}

void writeEllipticSeg(DL_Dxf& dxf, DL_WriterA& dw, const DL_Attributes& attrib,
					  const PathExportSeg& s, const WriteFlags& flags) {
	if (flags.isR12) {
		ecs::CPath tmp;
		tmp.commands.push_back({Cmd::MoveTo, s.p0, {}, {}});
		path::EllipticArc ea;
		ea.start = s.p0;
		ea.end = s.p1;
		ea.rx = s.arc.rx;
		ea.ry = s.arc.ry;
		ea.xRotDeg = s.arc.phi * kRadToDeg;
		ea.largeArc = std::abs(s.arc.dTheta) > kPi;
		ea.sweep = s.arc.dTheta > 0.f;
		std::vector<glm::vec2> pts;
		pts.push_back(s.p0);
		path::flatten(ea, kExportTolerance, pts);
		for (std::size_t i = 1; i < pts.size(); ++i) {
			tmp.commands.push_back({Cmd::LineTo, pts[i], {}, {}});
		}
		Entity fallback;
		fallback.kind = Entity::Kind::Path;
		fallback.path = std::move(tmp);
		writeContours(dxf, dw, fallback, attrib);
		return;
	}
	writeArcOrEllipse(dxf, dw, attrib, s.arc.center.x, s.arc.center.y, s.arc.rx, s.arc.ry,
					  s.arc.phi * kRadToDeg, s.arc.theta1 * kRadToDeg,
					  (s.arc.theta1 + s.arc.dTheta) * kRadToDeg);
}

/// Write a CPath preserving native DXF curves (LINE, ARC, CIRCLE, ELLIPSE, bulge LWPOLYLINE,
/// SPLINE).
void writePathEntity(DL_Dxf& dxf, DL_WriterA& dw, const ecs::CPath& path,
					 const DL_Attributes& attrib, const WriteFlags& flags) {
	struct Contour {
		std::vector<PathExportSeg> segs;
		bool closed = false;
	};
	std::vector<Contour> contours;
	Contour curContour;
	glm::vec2 start{0.f, 0.f};
	glm::vec2 cur{0.f, 0.f};
	bool haveCur = false;

	auto finishContour = [&]() {
		if (!curContour.segs.empty()) {
			if (!curContour.closed && curContour.segs.size() >= 2 &&
				glm::distance(curContour.segs.front().p0, curContour.segs.back().p1) <= 1e-5f) {
				curContour.closed = true;
			}
			contours.push_back(std::move(curContour));
		}
		curContour = {};
	};

	for (const auto& cmd : path.commands) {
		switch (cmd.type) {
		case Cmd::MoveTo:
			finishContour();
			start = cmd.p;
			cur = cmd.p;
			haveCur = true;
			break;
		case Cmd::LineTo:
			if (!haveCur) {
				start = cmd.p;
				cur = cmd.p;
				haveCur = true;
				break;
			}
			if (glm::distance(cur, cmd.p) > 1e-6f) {
				PathExportSeg s;
				s.kind = PathExportSeg::Kind::Line;
				s.p0 = cur;
				s.p1 = cmd.p;
				curContour.segs.push_back(s);
			}
			cur = cmd.p;
			break;
		case Cmd::CubicTo:
			if (!haveCur) {
				start = cmd.p;
				cur = cmd.p;
				haveCur = true;
				break;
			}
			{
				PathExportSeg s;
				s.kind = PathExportSeg::Kind::Cubic;
				s.p0 = cur;
				s.c1 = cmd.c1;
				s.c2 = cmd.c2;
				s.p1 = cmd.p;
				curContour.segs.push_back(s);
				cur = cmd.p;
			}
			break;
		case Cmd::QuadTo:
			if (!haveCur) {
				start = cmd.p;
				cur = cmd.p;
				haveCur = true;
				break;
			}
			{
				// Degree elevation from quadratic to cubic is mathematically exact.
				PathExportSeg s;
				s.kind = PathExportSeg::Kind::Cubic;
				s.p0 = cur;
				s.c1 = cur + (2.f / 3.f) * (cmd.c1 - cur);
				s.c2 = cmd.p + (2.f / 3.f) * (cmd.c1 - cmd.p);
				s.p1 = cmd.p;
				curContour.segs.push_back(s);
				cur = cmd.p;
			}
			break;
		case Cmd::ArcTo:
			if (!haveCur) {
				start = cmd.p;
				cur = cmd.p;
				haveCur = true;
				break;
			}
			{
				const path::ArcCenter c = path::toCenter(path::fromCommand(cur, cmd));
				if (!c.ok) {
					if (glm::distance(cur, cmd.p) > 1e-6f) {
						PathExportSeg s;
						s.kind = PathExportSeg::Kind::Line;
						s.p0 = cur;
						s.p1 = cmd.p;
						curContour.segs.push_back(s);
					}
				} else {
					PathExportSeg s;
					const bool circular = std::abs(c.rx - c.ry) <= 1e-4f * std::max(c.rx, c.ry);
					s.kind = circular ? PathExportSeg::Kind::CircularArc
									  : PathExportSeg::Kind::EllipticArc;
					s.p0 = cur;
					s.p1 = cmd.p;
					s.arc = c;
					curContour.segs.push_back(s);
				}
				cur = cmd.p;
			}
			break;
		case Cmd::Close:
			if (haveCur) {
				if (glm::distance(cur, start) > 1e-5f) {
					PathExportSeg s;
					s.kind = PathExportSeg::Kind::Line;
					s.p0 = cur;
					s.p1 = start;
					curContour.segs.push_back(s);
				}
				curContour.closed = true;
				cur = start;
			}
			break;
		}
	}
	finishContour();

	auto bucketOf = [](PathExportSeg::Kind k) -> int {
		if (k == PathExportSeg::Kind::Line || k == PathExportSeg::Kind::CircularArc) {
			return 0;
		}
		if (k == PathExportSeg::Kind::Cubic) {
			return 1;
		}
		return 2;
	};

	for (auto& contour : contours) {
		auto& segs = contour.segs;
		// Full ellipse made of two elliptic half-arcs.
		if (contour.closed && !flags.isR12 && segs.size() == 2 &&
			segs[0].kind == PathExportSeg::Kind::EllipticArc &&
			segs[1].kind == PathExportSeg::Kind::EllipticArc) {
			const auto& a = segs[0].arc;
			const auto& b = segs[1].arc;
			const float rRef = std::max({a.rx, a.ry, b.rx, b.ry});
			const float sweepDeg = std::abs(a.dTheta + b.dTheta) * kRadToDeg;
			if (rRef > 1e-4f && glm::distance(a.center, b.center) <= 1e-3f * rRef &&
				std::abs(a.rx - b.rx) <= 1e-3f * rRef && std::abs(a.ry - b.ry) <= 1e-3f * rRef &&
				std::abs(a.phi - b.phi) <= 1e-3f && sweepDeg >= 359.f && sweepDeg <= 361.f) {
				writeArcOrEllipse(dxf, dw, attrib, a.center.x, a.center.y, a.rx, a.ry,
								  a.phi * kRadToDeg, 0.f, 360.f);
				continue;
			}
		}

		bool allPoly = true;
		bool allCubic = true;
		for (const auto& s : segs) {
			const int b = bucketOf(s.kind);
			if (b != 0) {
				allPoly = false;
			}
			if (b != 1) {
				allCubic = false;
			}
		}
		if (allPoly) {
			writeBulgeRun(dxf, dw, attrib, segs, contour.closed);
			continue;
		}
		if (allCubic) {
			writeCubicRun(dxf, dw, attrib, segs, contour.closed, flags);
			continue;
		}

		// Mixed contour: rotate closed loops to a bucket boundary so runs do not split across the
		// seam.
		if (contour.closed && segs.size() > 1 &&
			bucketOf(segs.front().kind) == bucketOf(segs.back().kind)) {
			const int seamBucket = bucketOf(segs.front().kind);
			for (std::size_t i = 1; i < segs.size(); ++i) {
				if (bucketOf(segs[i].kind) != seamBucket) {
					std::rotate(segs.begin(), segs.begin() + static_cast<std::ptrdiff_t>(i),
								segs.end());
					break;
				}
			}
		}

		std::size_t i = 0;
		while (i < segs.size()) {
			const int b = bucketOf(segs[i].kind);
			if (b == 2) {
				writeEllipticSeg(dxf, dw, attrib, segs[i], flags);
				++i;
				continue;
			}
			std::size_t j = i + 1;
			while (j < segs.size() && bucketOf(segs[j].kind) == b) {
				++j;
			}
			std::vector<PathExportSeg> run(segs.begin() + static_cast<std::ptrdiff_t>(i),
										   segs.begin() + static_cast<std::ptrdiff_t>(j));
			if (b == 0) {
				writeBulgeRun(dxf, dw, attrib, run, false);
			} else {
				writeCubicRun(dxf, dw, attrib, run, false, flags);
			}
			i = j;
		}
	}
}

void writeEntity(DL_Dxf& dxf, DL_WriterA& dw, const Entity& entity, const DL_Attributes& attrib,
				 std::vector<PendingImageWrite>& images, const WriteFlags& flags) {
	if (entity.filled && entity.kind != Entity::Kind::Text && entity.kind != Entity::Kind::Image) {
		if (writeFilledHatch(dxf, dw, entity, attrib)) {
			return;
		}
	}
	switch (entity.kind) {
	case Entity::Kind::Point: {
		glm::vec2 p{0.f, 0.f};
		if (pointOfEntity(entity, p)) {
			dxf.writePoint(dw, DL_PointData(p.x, p.y, 0.0), attrib);
		}
		return;
	}
	case Entity::Kind::Arc:
		if (flags.flattenCurves) {
			break;
		}
		writeArcOrEllipse(dxf, dw, attrib, entity.arc.cx, entity.arc.cy, entity.arc.rx,
						  entity.arc.ry, entity.rotationDegrees, entity.arc.startAngleDegrees,
						  entity.arc.endAngleDegrees);
		return;
	case Entity::Kind::Ellipse: {
		if (flags.flattenCurves) {
			break;
		}
		const auto& el = entity.ellipse;
		if (el.rx <= 0.f || el.ry <= 0.f) {
			return;
		}
		if (std::abs(el.rx - el.ry) <= 1e-4f * std::max(el.rx, el.ry)) {
			dxf.writeCircle(dw, DL_CircleData(el.cx, el.cy, 0.0, el.rx), attrib);
			return;
		}
		writeArcOrEllipse(dxf, dw, attrib, el.cx, el.cy, el.rx, el.ry, entity.rotationDegrees, 0.f,
						  360.f);
		return;
	}
	case Entity::Kind::Spline:
		if (flags.flattenSplines) {
			break;
		}
		if (writeSplineEntity(dxf, dw, entity.spline, attrib)) {
			return;
		}
		break;
	case Entity::Kind::Text: {
		const auto& t = entity.text;
		dxf.writeText(dw,
					  DL_TextData(t.baseline.x, t.baseline.y, 0.0, t.baseline.x, t.baseline.y, 0.0,
								  t.size, 1.0, 0, 0, 0, t.text, "Standard", t.rotationDegrees),
					  attrib);
		return;
	}
	case Entity::Kind::Image: {
		const auto& img = entity.image;
		const double sx = std::max(1e-6, static_cast<double>(img.size.x));
		const double sy = std::max(1e-6, static_cast<double>(img.size.y));
		PendingImageWrite pending;
		pending.data =
			DL_ImageData(img.href, img.pos.x, img.pos.y, 0.0, sx, 0.0, 0.0, 0.0, sy, 0.0, 1, 1, 50,
						 50, static_cast<int>(std::lround((1.f - img.opacity) * 100.f)));
		pending.handle = dxf.writeImage(dw, pending.data, attrib);
		images.push_back(std::move(pending));
		return;
	}
	case Entity::Kind::XLine:
		dxf.writeXLine(dw,
					   DL_XLineData(entity.xlineOrigin.x, entity.xlineOrigin.y, 0.0,
									entity.xlineDir.x, entity.xlineDir.y, 0.0),
					   attrib);
		return;
	case Entity::Kind::Ray:
		dxf.writeRay(dw,
					 DL_RayData(entity.xlineOrigin.x, entity.xlineOrigin.y, 0.0, entity.xlineDir.x,
								entity.xlineDir.y, 0.0),
					 attrib);
		return;
	case Entity::Kind::Path: {
		if (flags.flattenCurves) {
			break;
		}
		writePathEntity(dxf, dw, entity.path, attrib, flags);
		return;
	}
	}
	writeContours(dxf, dw, entity, attrib);
}

} // namespace

bool writeDxfFile(const Document& prepared, const std::string& path, const SaveSettings& settings) {
	if (prepared.empty()) {
		return false;
	}

	const DL_Codes::version version =
		settings.version == DxfAcadVersion::R12 ? DL_VERSION_R12 : DL_VERSION_2000;
	DL_Dxf dxf;
	DL_WriterA* dw = dxf.out(path.c_str(), version);
	if (dw == nullptr) {
		return false;
	}

	const bool isR12 = settings.version == DxfAcadVersion::R12;
	const WriteFlags writeFlags{settings.exportCurvesAsPolylines,
								!settings.exportSplinesAsSplines || isR12, isR12};

	dxf.writeHeader(*dw);
	dw->sectionEnd();

	dw->sectionTables();
	dxf.writeVPort(*dw);

	struct CustomLinetype {
		std::string name;
		std::vector<double> elements;
		double totalLen = 0.0;
	};
	std::vector<CustomLinetype> customLtypes;
	std::map<std::string, std::string> patternKeyToName;
	auto assignLinetype = [&](const Entity& entity) -> std::string {
		if (entity.dashPatternMm.empty()) {
			return "BYLAYER";
		}
		double totalLen = 0.0;
		std::vector<double> elems = svgDashToDxfElements(entity.dashPatternMm, totalLen);
		if (elems.empty()) {
			return "BYLAYER";
		}
		std::ostringstream key;
		key.setf(std::ios::fixed);
		key.precision(3);
		for (double v : elems) {
			key << v << ',';
		}
		const std::string ks = key.str();
		const auto it = patternKeyToName.find(ks);
		if (it != patternKeyToName.end()) {
			return it->second;
		}
		std::string name = upperAscii(entity.linetype);
		auto nameInUse = [&](const std::string& candidate) {
			if (candidate.empty() || candidate == "BYLAYER" || candidate == "BYBLOCK" ||
				candidate == "CONTINUOUS") {
				return true;
			}
			for (const auto& existing : customLtypes) {
				if (existing.name == candidate) {
					return true;
				}
			}
			return false;
		};
		if (nameInUse(name)) {
			name = "RIG_DASH_" + std::to_string(customLtypes.size() + 1);
		}
		CustomLinetype lt;
		lt.name = name;
		lt.elements = std::move(elems);
		lt.totalLen = totalLen;
		customLtypes.push_back(std::move(lt));
		patternKeyToName[ks] = name;
		return name;
	};
	for (const auto& layer : prepared.layers) {
		for (const auto& entity : layer.entities) {
			(void)assignLinetype(entity);
		}
	}

	dw->table("LTYPE", 3 + static_cast<int>(customLtypes.size()));
	dxf.writeLinetype(*dw, DL_LinetypeData("BYBLOCK", "", 0, 0, 0.0));
	dxf.writeLinetype(*dw, DL_LinetypeData("BYLAYER", "", 0, 0, 0.0));
	dxf.writeLinetype(*dw, DL_LinetypeData("CONTINUOUS", "Solid line", 0, 0, 0.0));
	for (auto& lt : customLtypes) {
		dxf.writeLinetype(*dw, DL_LinetypeData(lt.name, "Dashed", 0,
											   static_cast<int>(lt.elements.size()), lt.totalLen,
											   lt.elements.data()));
	}
	dw->tableEnd();

	int layerCount = 1;
	for (const auto& layer : prepared.layers) {
		if (layer.name != "0") {
			++layerCount;
		}
	}
	dw->table("LAYER", layerCount);
	bool wroteZero = false;
	for (const auto& layer : prepared.layers) {
		if (layer.name != "0") {
			continue;
		}
		dxf.writeLayer(*dw, DL_LayerData("0", layer.visible ? 0 : 1, !layer.visible),
					   DL_Attributes("", DL_Codes::black, -1, "CONTINUOUS", 1.0));
		wroteZero = true;
		break;
	}
	if (!wroteZero) {
		dxf.writeLayer(*dw, DL_LayerData("0", 0),
					   DL_Attributes("", DL_Codes::black, -1, "CONTINUOUS", 1.0));
	}
	for (const auto& layer : prepared.layers) {
		if (layer.name == "0") {
			continue;
		}
		// Layer table entries need a concrete ACI; BYLAYER only means something
		// on an entity.
		dxf.writeLayer(*dw, DL_LayerData(layer.name, layer.visible ? 0 : 1, !layer.visible),
					   DL_Attributes("", DL_Codes::white, -1, "CONTINUOUS", 1.0));
	}
	dw->tableEnd();

	dw->table("STYLE", 1);
	dxf.writeStyle(*dw, DL_StyleData("Standard", 0, 2.5, 1.0, 0.0, 0, 2.5, "", ""));
	dw->tableEnd();

	dxf.writeView(*dw);
	dxf.writeUcs(*dw);

	dw->table("APPID", 1);
	dxf.writeAppid(*dw, "ACAD");
	dw->tableEnd();

	dxf.writeDimStyle(*dw, 2.5, 1.25, 0.625, 0.625, 2.5);
	dxf.writeBlockRecord(*dw);
	dw->tableEnd();
	dw->sectionEnd();

	dw->sectionBlocks();
	dxf.writeBlock(*dw, DL_BlockData("*Model_Space", 0, 0.0, 0.0, 0.0));
	dxf.writeEndBlock(*dw, "*Model_Space");
	dxf.writeBlock(*dw, DL_BlockData("*Paper_Space", 0, 0.0, 0.0, 0.0));
	dxf.writeEndBlock(*dw, "*Paper_Space");
	dw->sectionEnd();

	dw->sectionEntities();
	std::vector<PendingImageWrite> images;
	for (const auto& layer : prepared.layers) {
		for (const auto& entity : layer.entities) {
			int width = -1;
			if (entity.strokeWidthMm > 0.f) {
				width = std::max(1, static_cast<int>(std::lround(entity.strokeWidthMm * 100.f)));
			}
			const std::string ltName = assignLinetype(entity);
			const DL_Attributes attrib(layer.name.empty() ? "0" : layer.name, DL_Codes::bylayer,
									   width, ltName, 1.0);
			writeEntity(dxf, *dw, entity, attrib, images, writeFlags);
		}
	}
	dw->sectionEnd();

	dxf.writeObjects(*dw);
	for (const auto& image : images) {
		dxf.writeImageDef(*dw, static_cast<int>(image.handle), image.data);
	}
	dxf.writeObjectsEnd(*dw);
	dw->dxfEOF();
	dw->close();
	delete dw;
	return true;
}

} // namespace detail
} // namespace dxf
} // namespace rigkit
