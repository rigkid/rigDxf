#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include "DxfLoader.h"
#include "DxfThumbnail.h"
#include "PathEllipticArc.h"

namespace {

bool writeFacetedCircleDxf(const char* path) {
	std::ofstream out(path, std::ios::binary);
	if (!out) {
		return false;
	}
	constexpr int kSides = 24;
	constexpr float kCx = 10.f;
	constexpr float kCy = 10.f;
	constexpr float kR = 5.f;
	out << "0\nSECTION\n2\nENTITIES\n"
		   "0\nLINE\n8\nOutline\n10\n0.0\n20\n0.0\n11\n10.0\n21\n0.0\n"
		   "0\nCIRCLE\n8\nOutline\n10\n5.0\n20\n5.0\n40\n2.0\n"
		   "0\nARC\n8\nOutline\n10\n5.0\n20\n5.0\n40\n3.0\n50\n0.0\n51\n90.0\n"
		   "0\nLWPOLYLINE\n8\nCurves\n90\n2\n70\n0\n10\n0.0\n20\n0.0\n42\n0.5\n10\n4.0\n20\n0."
		   "0\n"
		   "0\nLWPOLYLINE\n8\nWide\n90\n2\n70\n0\n43\n2.5\n10\n0.0\n20\n1.0\n10\n8.0\n20\n1.0\n"
		   "0\nLWPOLYLINE\n8\nWide\n90\n2\n70\n0\n10\n0.0\n20\n2.0\n40\n1.25\n10\n8.0\n20\n2."
		   "0\n40\n1.25\n"
		   "0\nLWPOLYLINE\n8\nFaceted\n90\n"
		<< kSides << "\n70\n1\n";
	for (int i = 0; i < kSides; ++i) {
		const float a = static_cast<float>(i) * 6.28318530718f / static_cast<float>(kSides);
		const float x = kCx + kR * std::cos(a);
		const float y = kCy + kR * std::sin(a);
		out << "10\n" << x << "\n20\n" << y << "\n";
	}
	out << "0\nENDSEC\n0\nEOF\n";
	return static_cast<bool>(out);
}

int countKind(const rigkit::dxf::Document& doc, rigkit::dxf::Entity::Kind kind) {
	int n = 0;
	for (const auto& layer : doc.layers) {
		for (const auto& e : layer.entities) {
			if (e.kind == kind) {
				++n;
			}
		}
	}
	return n;
}

int countClosedPathVerts(const rigkit::dxf::Document& doc, int wantVerts) {
	int n = 0;
	for (const auto& layer : doc.layers) {
		for (const auto& e : layer.entities) {
			if (e.kind != rigkit::dxf::Entity::Kind::Path) {
				continue;
			}
			int verts = 0;
			bool closed = false;
			for (const auto& cmd : e.path.commands) {
				using Cmd = rigkit::ecs::CPath::Cmd;
				if (cmd.type == Cmd::MoveTo || cmd.type == Cmd::LineTo) {
					++verts;
				} else if (cmd.type == Cmd::Close) {
					closed = true;
				}
			}
			if (closed && verts == wantVerts) {
				++n;
			}
		}
	}
	return n;
}

} // namespace

int main() {
	const char* path = "dxf_smoke_tmp.dxf";
	const char* outPath = "dxf_smoke_promoted.dxf";
	const char* flatPath = "dxf_smoke_flat.dxf";
	if (!writeFacetedCircleDxf(path)) {
		std::printf("dxf_smoke FAIL write fixture\n");
		return 1;
	}

	rigkit::dxf::Document doc;
	const bool ok = rigkit::dxf::loadFile(path, doc);
	std::remove(path);
	if (!ok || doc.empty()) {
		std::printf("dxf_smoke FAIL parse\n");
		return 1;
	}

	size_t entities = 0;
	size_t arcs = 0;
	size_t ellipses = 0;
	size_t paths = 0;
	int wideConst = 0;
	int wideVertex = 0;
	for (const auto& layer : doc.layers) {
		for (const auto& e : layer.entities) {
			++entities;
			using Kind = rigkit::dxf::Entity::Kind;
			if (e.kind == Kind::Arc) {
				++arcs;
			} else if (e.kind == Kind::Ellipse) {
				++ellipses;
			} else if (e.kind == Kind::Path) {
				++paths;
			}
			if (e.strokeWidthMm > 2.4f && e.strokeWidthMm < 2.6f) {
				++wideConst;
			}
			if (e.strokeWidthMm > 1.2f && e.strokeWidthMm < 1.3f) {
				++wideVertex;
			}
		}
	}

	rigkit::plot::ParsedPathDoc parsed;
	rigkit::dxf::flattenToParsed(doc, parsed);
	size_t flatPaths = 0;
	for (const auto& layer : parsed.layers) {
		flatPaths += layer.paths.paths.size();
	}

	std::printf("dxf_smoke layers=%zu entities=%zu arcs=%zu ellipses=%zu paths=%zu flat=%zu\n",
				doc.layers.size(), entities, arcs, ellipses, paths, flatPaths);
	if (entities < 3 || arcs < 1 || ellipses < 1 || flatPaths < 1 || wideConst < 1 ||
		wideVertex < 1) {
		std::printf("dxf_smoke FAIL counts wide43=%d wide40=%d\n", wideConst, wideVertex);
		return 1;
	}

	if (countClosedPathVerts(doc, 24) < 1) {
		std::printf("dxf_smoke FAIL missing faceted 24-gon before promote\n");
		return 1;
	}

	rigkit::dxf::CurvePromotionSettings promote;
	promote.promoteFacetedCircles = true;
	promote.promoteFacetedArcs = true;
	const auto joined = rigkit::dxf::joinAndPromoteCurves(doc, promote, 0.02f, true);
	if (joined.circlesPromoted < 1) {
		std::printf("dxf_smoke FAIL joinAndPromote circles=%d\n", joined.circlesPromoted);
		return 1;
	}

	// Filleted corner: straight + quarter-circle facets + straight in one polyline.
	{
		rigkit::dxf::Document filletDoc;
		rigkit::dxf::Layer layer;
		layer.name = "0";
		rigkit::dxf::Entity e;
		e.kind = rigkit::dxf::Entity::Kind::Path;
		e.path.commands.push_back({rigkit::ecs::CPath::Cmd::MoveTo, {0.f, 0.f}, {}, {}});
		e.path.commands.push_back({rigkit::ecs::CPath::Cmd::LineTo, {10.f, 0.f}, {}, {}});
		constexpr float kR = 2.f;
		constexpr int kSteps = 8;
		for (int i = 1; i <= kSteps; ++i) {
			const float t = static_cast<float>(i) / static_cast<float>(kSteps);
			const float a = -1.57079632679f + t * 1.57079632679f; // -90 deg to 0 deg
			e.path.commands.push_back({rigkit::ecs::CPath::Cmd::LineTo,
									   {10.f + kR * std::cos(a), kR + kR * std::sin(a)},
									   {},
									   {}});
		}
		e.path.commands.push_back({rigkit::ecs::CPath::Cmd::LineTo, {12.f, 20.f}, {}, {}});
		layer.entities.push_back(std::move(e));
		filletDoc.layers.push_back(std::move(layer));
		rigkit::dxf::CurvePromotionSettings filletPromote;
		filletPromote.promoteFacetedArcs = true;
		filletPromote.facetedArcMinVertices = 4;
		const auto fillet = rigkit::dxf::promoteCurves(filletDoc, filletPromote);
		int filletArcTo = 0;
		for (const auto& L : filletDoc.layers) {
			for (const auto& ent : L.entities) {
				if (ent.kind == rigkit::dxf::Entity::Kind::Arc) {
					++filletArcTo;
				} else if (ent.kind == rigkit::dxf::Entity::Kind::Path) {
					for (const auto& cmd : ent.path.commands) {
						if (cmd.type == rigkit::ecs::CPath::Cmd::ArcTo) {
							++filletArcTo;
						}
					}
				}
			}
		}
		std::printf("dxf_smoke fillet arcsPromoted=%d arcCmds=%d\n", fillet.arcsPromoted,
					filletArcTo);
		if (fillet.arcsPromoted < 1 || filletArcTo < 1) {
			std::printf("dxf_smoke FAIL faceted fillet corner not promoted\n");
			return 1;
		}
	}

	// Small sharp-cornered polygon (like the bottom bar of a 4 mm digit "2") must
	// never turn sharp corners into a giant arc.
	{
		rigkit::dxf::Document glyphDoc;
		rigkit::dxf::Layer layer;
		layer.name = "0";
		rigkit::dxf::Entity e;
		e.kind = rigkit::dxf::Entity::Kind::Path;
		e.path.commands.push_back({rigkit::ecs::CPath::Cmd::MoveTo, {0.f, 0.f}, {}, {}});
		e.path.commands.push_back({rigkit::ecs::CPath::Cmd::LineTo, {3.f, 0.f}, {}, {}});
		e.path.commands.push_back({rigkit::ecs::CPath::Cmd::LineTo, {3.f, 0.6f}, {}, {}});
		e.path.commands.push_back({rigkit::ecs::CPath::Cmd::LineTo, {0.9f, 0.6f}, {}, {}});
		e.path.commands.push_back({rigkit::ecs::CPath::Cmd::LineTo, {2.5f, 2.5f}, {}, {}});
		e.path.commands.push_back({rigkit::ecs::CPath::Cmd::LineTo, {1.8f, 2.8f}, {}, {}});
		e.path.commands.push_back({rigkit::ecs::CPath::Cmd::Close, {}, {}, {}});
		layer.entities.push_back(std::move(e));
		glyphDoc.layers.push_back(std::move(layer));
		rigkit::dxf::CurvePromotionSettings p;
		p.promoteFacetedCircles = true;
		p.promoteFacetedArcs = true;
		const auto res = rigkit::dxf::promoteCurves(glyphDoc, p);
		int curves = 0;
		for (const auto& L : glyphDoc.layers) {
			for (const auto& ent : L.entities) {
				if (ent.kind == rigkit::dxf::Entity::Kind::Arc) {
					++curves;
				} else if (ent.kind == rigkit::dxf::Entity::Kind::Path) {
					for (const auto& cmd : ent.path.commands) {
						if (cmd.type == rigkit::ecs::CPath::Cmd::ArcTo ||
							cmd.type == rigkit::ecs::CPath::Cmd::CubicTo) {
							++curves;
						}
					}
				}
			}
		}
		std::printf("dxf_smoke sharp-glyph promoted=%d curves=%d\n", res.arcsPromoted, curves);
		if (curves != 0) {
			std::printf("dxf_smoke FAIL sharp glyph corners falsely became curves\n");
			return 1;
		}
	}

	// Far-from-origin elliptical/non-circular faceted corner + collinear noise dots
	// must promote to smooth curves and collapse dense vertices.
	{
		rigkit::dxf::Document curveDoc;
		rigkit::dxf::Layer layer;
		layer.name = "0";
		rigkit::dxf::Entity e;
		e.kind = rigkit::dxf::Entity::Kind::Path;
		const glm::vec2 off{5000.f, 3000.f};
		e.path.commands.push_back(
			{rigkit::ecs::CPath::Cmd::MoveTo, off + glm::vec2{0.f, 0.f}, {}, {}});
		// Collinear cluster on a long straight edge.
		for (int i = 1; i <= 5; ++i) {
			e.path.commands.push_back({rigkit::ecs::CPath::Cmd::LineTo,
									   off + glm::vec2{20.f + static_cast<float>(i) * 0.2f, 0.f},
									   {},
									   {}});
		}
		e.path.commands.push_back(
			{rigkit::ecs::CPath::Cmd::LineTo, off + glm::vec2{50.f, 0.f}, {}, {}});
		// Non-circular (elliptical) 30-step corner.
		constexpr int kSteps = 30;
		for (int i = 1; i <= kSteps; ++i) {
			const float t = static_cast<float>(i) / static_cast<float>(kSteps);
			const float a = -1.57079632679f + t * 1.57079632679f;
			e.path.commands.push_back(
				{rigkit::ecs::CPath::Cmd::LineTo,
				 off + glm::vec2{50.f + 12.f * std::cos(a), 6.f + 6.f * std::sin(a)},
				 {},
				 {}});
		}
		e.path.commands.push_back(
			{rigkit::ecs::CPath::Cmd::LineTo, off + glm::vec2{62.f, 40.f}, {}, {}});
		const size_t beforeCmds = e.path.commands.size();
		layer.entities.push_back(std::move(e));
		curveDoc.layers.push_back(std::move(layer));
		rigkit::dxf::CurvePromotionSettings p;
		p.promoteFacetedArcs = true;
		const auto res = rigkit::dxf::promoteCurves(curveDoc, p);
		const auto& outCmds = curveDoc.layers[0].entities[0].path.commands;
		int cubics = 0;
		for (const auto& c : outCmds) {
			if (c.type == rigkit::ecs::CPath::Cmd::CubicTo) {
				++cubics;
			}
		}
		std::printf("dxf_smoke elliptical-corner cmds %zu->%zu cubics=%d promoted=%d\n", beforeCmds,
					outCmds.size(), cubics, res.arcsPromoted);
		if (cubics < 1 || outCmds.size() > 8) {
			std::printf("dxf_smoke FAIL elliptical corner did not simplify to cubics\n");
			return 1;
		}
	}

	// Far-from-origin circular fillet (centered Kasa precision check).
	{
		rigkit::dxf::Document farDoc;
		rigkit::dxf::Layer layer;
		layer.name = "0";
		rigkit::dxf::Entity e;
		e.kind = rigkit::dxf::Entity::Kind::Path;
		const glm::vec2 off{8000.f, -6000.f};
		e.path.commands.push_back(
			{rigkit::ecs::CPath::Cmd::MoveTo, off + glm::vec2{0.f, 0.f}, {}, {}});
		e.path.commands.push_back(
			{rigkit::ecs::CPath::Cmd::LineTo, off + glm::vec2{20.f, 0.f}, {}, {}});
		for (int i = 1; i <= 16; ++i) {
			const float t = static_cast<float>(i) / 16.f;
			const float a = -1.57079632679f + t * 1.57079632679f;
			e.path.commands.push_back(
				{rigkit::ecs::CPath::Cmd::LineTo,
				 off + glm::vec2{20.f + 3.f * std::cos(a), 3.f + 3.f * std::sin(a)},
				 {},
				 {}});
		}
		e.path.commands.push_back(
			{rigkit::ecs::CPath::Cmd::LineTo, off + glm::vec2{23.f, 25.f}, {}, {}});
		layer.entities.push_back(std::move(e));
		farDoc.layers.push_back(std::move(layer));
		rigkit::dxf::CurvePromotionSettings p;
		p.promoteFacetedArcs = true;
		rigkit::dxf::promoteCurves(farDoc, p);
		int arcCmds = 0;
		for (const auto& c : farDoc.layers[0].entities[0].path.commands) {
			if (c.type == rigkit::ecs::CPath::Cmd::ArcTo) {
				++arcCmds;
			}
		}
		std::printf("dxf_smoke far-fillet arcCmds=%d\n", arcCmds);
		if (arcCmds != 1) {
			std::printf("dxf_smoke FAIL far-from-origin circular fillet lost precision\n");
			return 1;
		}
	}

	// SPLINE entity flattens to CubicTo curves (not a dense LineTo polyline).
	{
		rigkit::dxf::Document splineDoc;
		rigkit::dxf::Layer layer;
		layer.name = "0";
		rigkit::dxf::Entity e;
		e.kind = rigkit::dxf::Entity::Kind::Spline;
		e.spline.degree = 3;
		e.spline.knots = {0.f, 0.f, 0.f, 0.f, 1.f, 1.f, 1.f, 1.f};
		e.spline.controlPoints = {{0.f, 0.f}, {10.f, 20.f}, {30.f, -10.f}, {40.f, 10.f}};
		layer.entities.push_back(std::move(e));
		splineDoc.layers.push_back(std::move(layer));
		rigkit::plot::ParsedPathDoc splineParsed;
		rigkit::dxf::flattenToParsed(splineDoc, splineParsed, 0.1f);
		int splineCubics = 0;
		size_t splineCmds = 0;
		for (const auto& L : splineParsed.layers) {
			for (const auto& P : L.paths.paths) {
				splineCmds += P.commands.size();
				for (const auto& C : P.commands) {
					if (C.type == rigkit::ecs::CPath::Cmd::CubicTo) {
						++splineCubics;
					}
				}
			}
		}
		std::printf("dxf_smoke spline cmds=%zu cubics=%d\n", splineCmds, splineCubics);
		if (splineCubics < 1 || splineCmds > 6) {
			std::printf("dxf_smoke FAIL SPLINE did not flatten to minimal CubicTo curves\n");
			return 1;
		}
	}

	rigkit::plot::ParsedPathDoc withArcs;
	rigkit::dxf::flattenToParsed(doc, withArcs, 0.25f);
	int arcToCmds = 0;
	for (const auto& layer : withArcs.layers) {
		for (const auto& path : layer.paths.paths) {
			for (const auto& cmd : path.commands) {
				if (cmd.type == rigkit::ecs::CPath::Cmd::ArcTo) {
					++arcToCmds;
				}
			}
		}
	}
	std::printf("dxf_smoke flatten ArcTo cmds=%d\n", arcToCmds);
	if (arcToCmds < 1) {
		std::printf("dxf_smoke FAIL expected ArcTo from promoted/native arcs\n");
		return 1;
	}

	rigkit::dxf::SaveSettings typedSave;
	typedSave.promoteFacetedCircles = true;
	typedSave.promoteFacetedArcs = true;
	if (!rigkit::dxf::save(doc, outPath, typedSave)) {
		std::printf("dxf_smoke FAIL save promoted\n");
		return 1;
	}

	rigkit::dxf::Document roundTrip;
	const bool loaded = rigkit::dxf::loadFile(outPath, roundTrip);
	std::remove(outPath);
	if (!loaded || roundTrip.empty()) {
		std::printf("dxf_smoke FAIL reload promoted\n");
		return 1;
	}
	const int ellipsesAfter = countKind(roundTrip, rigkit::dxf::Entity::Kind::Ellipse);
	const int gonAfter = countClosedPathVerts(roundTrip, 24);
	std::printf("dxf_smoke promote roundtrip ellipses=%d gon24=%d\n", ellipsesAfter, gonAfter);
	if (ellipsesAfter < 1 || gonAfter != 0) {
		std::printf("dxf_smoke FAIL CNC typed round trip\n");
		return 1;
	}

	rigkit::dxf::SaveSettings flatSave;
	flatSave.exportCurvesAsPolylines = true;
	if (!rigkit::dxf::save(roundTrip, flatPath, flatSave)) {
		std::printf("dxf_smoke FAIL save flattened curves\n");
		return 1;
	}
	rigkit::dxf::Document flatTrip;
	const bool flatOk = rigkit::dxf::loadFile(flatPath, flatTrip);
	std::remove(flatPath);
	if (!flatOk || flatTrip.empty()) {
		std::printf("dxf_smoke FAIL reload flattened\n");
		return 1;
	}
	const int ellipsesFlat = countKind(flatTrip, rigkit::dxf::Entity::Kind::Ellipse);
	const int pathsFlat = countKind(flatTrip, rigkit::dxf::Entity::Kind::Path);
	std::printf("dxf_smoke flattenCurves ellipses=%d paths=%d\n", ellipsesFlat, pathsFlat);
	if (ellipsesFlat != 0 || pathsFlat < 1) {
		std::printf("dxf_smoke FAIL curves-as-polylines round trip\n");
		return 1;
	}

	// CPath curve export round-trip: ArcTo -> bulge LWPOLYLINE (reloads as Arc),
	// CubicTo -> native SPLINE, two semicircular ArcTo -> native CIRCLE.
	{
		using Cmd = rigkit::ecs::CPath::Cmd;
		rigkit::plot::ParsedPathDoc parsed;
		rigkit::plot::PathSourceLayer layer;
		layer.name = "Curves";

		// 1. Filleted corner: LineTo + ArcTo + LineTo + Close
		rigkit::ecs::CPath filleted;
		filleted.commands.push_back({Cmd::MoveTo, {0.f, 0.f}, {}, {}});
		filleted.commands.push_back({Cmd::LineTo, {40.f, 0.f}, {}, {}});
		filleted.commands.push_back(
			rigkit::path::makeArcTo({50.f, 10.f}, 10.f, 10.f, 0.f, false, true));
		filleted.commands.push_back({Cmd::LineTo, {50.f, 30.f}, {}, {}});
		filleted.commands.push_back({Cmd::LineTo, {0.f, 30.f}, {}, {}});
		filleted.commands.push_back({Cmd::Close, {}, {}, {}});
		layer.paths.paths.push_back(std::move(filleted));

		// 2. Smooth cubic chain: two CubicTo segments
		rigkit::ecs::CPath cubic;
		cubic.commands.push_back({Cmd::MoveTo, {100.f, 0.f}, {}, {}});
		cubic.commands.push_back({Cmd::CubicTo, {140.f, 0.f}, {110.f, 20.f}, {130.f, 20.f}});
		cubic.commands.push_back({Cmd::CubicTo, {180.f, 0.f}, {150.f, -20.f}, {170.f, -20.f}});
		layer.paths.paths.push_back(std::move(cubic));

		// 3. Full circle via two semicircular ArcTo commands
		rigkit::ecs::CPath circlePath;
		circlePath.commands.push_back({Cmd::MoveTo, {220.f, 10.f}, {}, {}});
		circlePath.commands.push_back(
			rigkit::path::makeArcTo({200.f, 10.f}, 10.f, 10.f, 0.f, false, true));
		circlePath.commands.push_back(
			rigkit::path::makeArcTo({220.f, 10.f}, 10.f, 10.f, 0.f, false, true));
		circlePath.commands.push_back({Cmd::Close, {}, {}, {}});
		layer.paths.paths.push_back(std::move(circlePath));

		parsed.layers.push_back(std::move(layer));

		const rigkit::dxf::Document exportDoc = rigkit::dxf::documentFromParsed(parsed);
		const char* curvePath = "dxf_smoke_curves.dxf";
		rigkit::dxf::SaveSettings curveSave;
		if (!rigkit::dxf::save(exportDoc, curvePath, curveSave)) {
			std::printf("dxf_smoke FAIL save CPath curves\n");
			return 1;
		}
		rigkit::dxf::Document reloaded;
		const bool okReload = rigkit::dxf::loadFile(curvePath, reloaded);
		std::remove(curvePath);
		if (!okReload || reloaded.empty()) {
			std::printf("dxf_smoke FAIL reload CPath curves\n");
			return 1;
		}
		const int arcsOut = countKind(reloaded, rigkit::dxf::Entity::Kind::Arc);
		const int splinesOut = countKind(reloaded, rigkit::dxf::Entity::Kind::Spline);
		const int circlesOut = countKind(reloaded, rigkit::dxf::Entity::Kind::Ellipse);
		std::printf("dxf_smoke export-curves arcs=%d splines=%d circles=%d\n", arcsOut, splinesOut,
					circlesOut);
		if (arcsOut < 1 || splinesOut < 1 || circlesOut < 1) {
			std::printf(
				"dxf_smoke FAIL CPath curves were flattened instead of exported natively\n");
			return 1;
		}
	}

	{
		const char* thumbPath = "dxf_smoke_thumb.dxf";
		if (!writeFacetedCircleDxf(thumbPath)) {
			std::printf("dxf_smoke FAIL write thumb fixture\n");
			return 1;
		}
		int tw = 0;
		int th = 0;
		std::vector<std::uint8_t> pixels;
		const bool okThumb = rigkit::dxf::rasterizeFileThumbnail(thumbPath, 80, tw, th, pixels);
		std::remove(thumbPath);
		if (!okThumb || tw < 1 || th < 1) {
			std::printf("dxf_smoke FAIL thumb raster\n");
			return 1;
		}
		size_t ink = 0;
		for (size_t i = 3; i < pixels.size(); i += 4) {
			if (pixels[i] > 16) {
				++ink;
			}
		}
		if (ink < 20) {
			std::printf("dxf_smoke FAIL thumb ink=%zu\n", ink);
			return 1;
		}
		std::printf("dxf_smoke thumb ok %dx%d ink=%zu\n", tw, th, ink);
	}

	// Linetype / dash import (LTYPE table, BYLAYER, per-entity override, LTSCALE)
	// and round-trip save -> reload.
	{
		const char* ltInPath = "dxf_smoke_linetype.dxf";
		const char* ltOutPath = "dxf_smoke_linetype_out.dxf";
		{
			std::ofstream f(ltInPath);
			f << "0\nSECTION\n2\nHEADER\n9\n$LTSCALE\n40\n2.0\n0\nENDSEC\n"
				 "0\nSECTION\n2\nTABLES\n"
				 "0\nTABLE\n2\nLTYPE\n70\n3\n"
				 "0\nLTYPE\n2\nCONTINUOUS\n70\n0\n3\nSolid\n72\n65\n73\n0\n40\n0.0\n"
				 "0\nLTYPE\n2\nDASHED\n70\n0\n3\nDashed\n72\n65\n73\n2\n40\n9.0\n"
				 "49\n6.0\n74\n0\n49\n-3.0\n74\n0\n"
				 "0\nLTYPE\n2\nDASHDOT\n70\n0\n3\nDash dot\n72\n65\n73\n4\n40\n12.0\n"
				 "49\n6.0\n74\n0\n49\n-3.0\n74\n0\n49\n0.0\n74\n0\n49\n-3.0\n74\n0\n"
				 "0\nENDTAB\n"
				 "0\nTABLE\n2\nLAYER\n70\n2\n"
				 "0\nLAYER\n2\nDashedLayer\n70\n0\n62\n1\n6\nDASHED\n"
				 "0\nLAYER\n2\nSolidLayer\n70\n0\n62\n7\n6\nCONTINUOUS\n"
				 "0\nENDTAB\n0\nENDSEC\n"
				 "0\nSECTION\n2\nENTITIES\n"
				 // Entity 1: BYLAYER on DashedLayer -> DASHED * $LTSCALE(2) = [12, 6]
				 "0\nLINE\n8\nDashedLayer\n10\n0.0\n20\n0.0\n11\n100.0\n21\n0.0\n"
				 // Entity 2: explicit DASHDOT with entity LTSCALE 0.5 -> $LTSCALE(2)*0.5 = 1.0 ->
				 // [6, 3, dot, 3]
				 "0\nLINE\n8\nSolidLayer\n6\nDASHDOT\n48\n0.5\n10\n0.0\n20\n20.0\n11\n100."
				 "0\n21\n20.0\n"
				 // Entity 3: solid CONTINUOUS on SolidLayer
				 "0\nLINE\n8\nSolidLayer\n10\n0.0\n20\n40.0\n11\n100.0\n21\n40.0\n"
				 "0\nENDSEC\n0\nEOF\n";
		}

		rigkit::dxf::Document ltDoc;
		const bool okLoad = rigkit::dxf::loadFile(ltInPath, ltDoc);
		std::remove(ltInPath);
		if (!okLoad || ltDoc.empty()) {
			std::printf("dxf_smoke FAIL load linetype fixture\n");
			return 1;
		}
		rigkit::plot::ParsedPathDoc ltParsed;
		rigkit::dxf::flattenToParsed(ltDoc, ltParsed);
		int dashedFound = 0;
		int solidFound = 0;
		bool gotByLayer12_6 = false;
		bool gotDashDot4 = false;
		for (const auto& lyr : ltParsed.layers) {
			for (size_t i = 0; i < lyr.paths.paths.size(); ++i) {
				if (lyr.paths.isDashed(i)) {
					++dashedFound;
					const auto& d = lyr.paths.pathDash[i];
					if (d.size() == 2 && std::fabs(d[0] - 12.f) < 0.1f &&
						std::fabs(d[1] - 6.f) < 0.1f) {
						gotByLayer12_6 = true;
					}
					if (d.size() == 4 && std::fabs(d[0] - 6.f) < 0.1f &&
						std::fabs(d[1] - 3.f) < 0.1f) {
						gotDashDot4 = true;
					}
				} else {
					++solidFound;
				}
			}
		}
		if (dashedFound != 2 || solidFound != 1 || !gotByLayer12_6 || !gotDashDot4) {
			std::printf("dxf_smoke FAIL linetype parse dashed=%d solid=%d byl=%d dd=%d\n",
						dashedFound, solidFound, gotByLayer12_6 ? 1 : 0, gotDashDot4 ? 1 : 0);
			return 1;
		}

		const rigkit::dxf::Document exported = rigkit::dxf::documentFromParsed(ltParsed);
		rigkit::dxf::SaveSettings ltSave;
		if (!rigkit::dxf::save(exported, ltOutPath, ltSave)) {
			std::printf("dxf_smoke FAIL save linetype roundtrip\n");
			return 1;
		}
		rigkit::plot::ParsedPathDoc reloaded;
		const bool okRt = rigkit::dxf::loadFile(ltOutPath, reloaded);
		std::remove(ltOutPath);
		int rtDashed = 0;
		for (const auto& lyr : reloaded.layers) {
			for (size_t i = 0; i < lyr.paths.paths.size(); ++i) {
				if (lyr.paths.isDashed(i)) {
					++rtDashed;
				}
			}
		}
		if (!okRt || rtDashed != 2) {
			std::printf("dxf_smoke FAIL linetype roundtrip dashed=%d\n", rtDashed);
			return 1;
		}
		std::printf("dxf_smoke linetype ok dashed=%d roundtrip=%d\n", dashedFound, rtDashed);
	}

	return 0;
}
