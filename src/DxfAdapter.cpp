#include <glm/glm.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <map>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "DxfInternal.h"
#include "dl_attributes.h"
#include "dl_codes.h"
#include "dl_creationadapter.h"
#include "dl_dxf.h"
#include "dl_entities.h"

namespace rigkit {
namespace dxf {
namespace detail {
namespace {

using Cmd = ecs::CPath::Cmd;

/// Nested INSERT ceiling - cyclic block references would otherwise never end.
constexpr int kMaxInsertDepth = 16;

glm::vec4 resolveLayerColor(const DL_Attributes& attrs, int paletteIndex) {
	if (attrs.getColor24() >= 0) {
		return color24ToRgba(attrs.getColor24());
	}
	const int aci = attrs.getColor();
	if (aci == 256 || aci == 0) {
		return paletteColor(paletteIndex);
	}
	return aciIndexToRgba(aci);
}

glm::vec4 resolveEntityColor(const DL_Attributes& attrs, const glm::vec4& layerColor) {
	if (attrs.getColor24() >= 0) {
		return color24ToRgba(attrs.getColor24());
	}
	const int aci = attrs.getColor();
	if (aci == 256) {
		return layerColor;
	}
	if (aci == 0) {
		return {0.f, 0.f, 0.f, 1.f};
	}
	return aciIndexToRgba(aci);
}

/// HATCH boundary edge as geometry. Pattern fill is not imported.
bool appendHatchEdge(const DL_HatchEdgeData& edge, std::vector<Entity>& out) {
	switch (edge.type) {
	case 0: {
		if (edge.vertices.size() < 2) {
			return false;
		}
		std::vector<BulgeVertex> verts;
		verts.reserve(edge.vertices.size());
		for (const auto& v : edge.vertices) {
			if (v.size() < 2) {
				continue;
			}
			verts.push_back({glm::vec2(static_cast<float>(v[0]), static_cast<float>(v[1])),
							 v.size() >= 3 ? v[2] : 0.0});
		}
		if (verts.size() < 2) {
			return false;
		}
		appendBulgePolyline(verts, verts.size() >= 3, out);
		return true;
	}
	case 1: {
		const glm::vec2 a(static_cast<float>(edge.x1), static_cast<float>(edge.y1));
		const glm::vec2 b(static_cast<float>(edge.x2), static_cast<float>(edge.y2));
		if (glm::distance(a, b) < 1e-9f) {
			return false;
		}
		out.push_back(makeLineEntity(a, b));
		return true;
	}
	case 2: {
		const glm::vec2 center(static_cast<float>(edge.cx), static_cast<float>(edge.cy));
		const float radius = static_cast<float>(edge.radius);
		if (radius <= 0.f) {
			return false;
		}
		float start = static_cast<float>(edge.angle1) * kRadToDeg;
		float end = static_cast<float>(edge.angle2) * kRadToDeg;
		if (edge.ccw) {
			while (end < start) {
				end += 360.f;
			}
		} else {
			while (end > start) {
				end -= 360.f;
			}
		}
		if (sweepIsFullTurn(start, end)) {
			out.push_back(makeCircleEntity(center, radius));
		} else {
			out.push_back(makeArcEntity(center, radius, start, end));
		}
		return true;
	}
	case 3: {
		const glm::vec2 center(static_cast<float>(edge.cx), static_cast<float>(edge.cy));
		const glm::vec2 major(static_cast<float>(edge.mx), static_cast<float>(edge.my));
		if (glm::length(major) <= 0.f) {
			return false;
		}
		out.push_back(makeEllipseEntity(center, major, static_cast<float>(edge.ratio), edge.angle1,
										edge.angle2));
		return true;
	}
	case 4: {
		if (edge.controlPoints.empty() && edge.fitPoints.empty()) {
			return false;
		}
		Entity e;
		e.kind = Entity::Kind::Spline;
		e.spline.degree = static_cast<int>(edge.degree);
		e.spline.closed = edge.periodic;
		for (double k : edge.knots) {
			e.spline.knots.push_back(static_cast<float>(k));
		}
		for (const auto& cp : edge.controlPoints) {
			if (cp.size() >= 2) {
				e.spline.controlPoints.emplace_back(static_cast<float>(cp[0]),
													static_cast<float>(cp[1]));
			}
		}
		for (const auto& fp : edge.fitPoints) {
			if (fp.size() >= 2) {
				e.spline.fitPoints.emplace_back(static_cast<float>(fp[0]),
												static_cast<float>(fp[1]));
			}
		}
		if (e.spline.controlPoints.empty() && e.spline.fitPoints.empty()) {
			return false;
		}
		out.push_back(std::move(e));
		return true;
	}
	default:
		return false;
	}
}

bool isDimBlockName(const std::string& name) {
	return name.size() >= 2 && name[0] == '*' && (name[1] == 'D' || name[1] == 'd');
}

struct Block {
	glm::vec2 base{0.f, 0.f};
	std::vector<Entity> entities;
};

/** @brief Constant / vertex geometric width on the polyline being read (mm). */
float polylineGeomWidthMm(DL_Dxf* reader) {
	if (!reader) {
		return 0.f;
	}
	// LWPOLYLINE 43 = constant width. Else 40/41 start/end (last vertex wins).
	double w = reader->getRealValue(43, 0.0);
	if (w <= 0.0) {
		w = reader->getRealValue(40, 0.0);
	}
	if (w <= 0.0) {
		w = reader->getRealValue(41, 0.0);
	}
	return static_cast<float>(w);
}

/** @brief dxflib callbacks to typed POD entities, layer by layer. */
class RigDxfAdapter : public DL_CreationAdapter {
  public:
	void bindReader(DL_Dxf* reader) { m_reader = reader; }

	void setVariableDouble(const std::string& key, double value, int) override {
		if (upperAscii(key) == "$LTSCALE" && value > 0.0) {
			m_globalLtscale = static_cast<float>(value);
		}
	}

	void addLinetypeDash(double length) override { m_pendingLinetypeDashes.push_back(length); }

	void addLinetype(const DL_LinetypeData& data) override {
		const std::string key = upperAscii(data.name);
		if (!key.empty() && !m_pendingLinetypeDashes.empty()) {
			m_linetypes[key] = std::move(m_pendingLinetypeDashes);
		}
		m_pendingLinetypeDashes.clear();
	}

	void addLayer(const DL_LayerData& data) override {
		m_layerColors[data.name] =
			resolveLayerColor(getAttributes(), static_cast<int>(m_layers.size()));
		const std::string lt = upperAscii(getAttributes().getLinetype());
		if (!lt.empty() && lt != "BYLAYER" && lt != "BYBLOCK") {
			m_layerLinetypes[data.name] = lt;
		}
		Layer& layer = ensureLayer(data.name);
		layer.visible = !data.off && (data.flags & 1) == 0;
	}

	void addPoint(const DL_PointData& d) override {
		Entity e;
		e.kind = Entity::Kind::Point;
		e.path.commands.push_back(
			{Cmd::MoveTo, {static_cast<float>(d.x), static_cast<float>(d.y)}, {}, {}});
		pushEntity(std::move(e));
	}

	void addLine(const DL_LineData& d) override {
		pushEntity(makeLineEntity({static_cast<float>(d.x1), static_cast<float>(d.y1)},
								  {static_cast<float>(d.x2), static_cast<float>(d.y2)}));
	}

	void addArc(const DL_ArcData& d) override {
		const float start = static_cast<float>(d.angle1);
		float end = static_cast<float>(d.angle2);
		// DXF arcs always run counter-clockwise from angle1 to angle2.
		while (end < start) {
			end += 360.f;
		}
		pushEntity(makeArcEntity({static_cast<float>(d.cx), static_cast<float>(d.cy)},
								 static_cast<float>(d.radius), start, end));
	}

	void addCircle(const DL_CircleData& d) override {
		pushEntity(makeCircleEntity({static_cast<float>(d.cx), static_cast<float>(d.cy)},
									static_cast<float>(d.radius)));
	}

	void addEllipse(const DL_EllipseData& d) override {
		const glm::vec2 major(static_cast<float>(d.mx), static_cast<float>(d.my));
		if (glm::length(major) <= 0.f) {
			noteSkipped("ELLIPSE_DEGENERATE");
			return;
		}
		pushEntity(makeEllipseEntity({static_cast<float>(d.cx), static_cast<float>(d.cy)}, major,
									 static_cast<float>(d.ratio), d.angle1, d.angle2));
	}

	void addPolyline(const DL_PolylineData& d) override {
		if (!m_pendingVertices.empty()) {
			flushPolyline();
		}
		m_polylineClosed = (d.flags & 1) != 0;
		m_polylineWidthMm = polylineGeomWidthMm(m_reader);
		m_pendingVertices.clear();
	}

	void addVertex(const DL_VertexData& d) override {
		m_pendingVertices.push_back(
			{glm::vec2(static_cast<float>(d.x), static_cast<float>(d.y)), d.bulge});
	}

	void addSpline(const DL_SplineData& d) override {
		flushSpline();
		m_spline = ecs::CSpline{};
		m_spline.degree = static_cast<int>(d.degree);
		m_spline.closed = (d.flags & 1) != 0;
		m_splinePending = true;
	}

	void addKnot(const DL_KnotData& d) override {
		m_spline.knots.push_back(static_cast<float>(d.k));
	}

	void addControlPoint(const DL_ControlPointData& d) override {
		m_spline.controlPoints.emplace_back(static_cast<float>(d.x), static_cast<float>(d.y));
		m_spline.weights.push_back(static_cast<float>(d.w));
	}

	void addFitPoint(const DL_FitPointData& d) override {
		m_spline.fitPoints.emplace_back(static_cast<float>(d.x), static_cast<float>(d.y));
	}

	void addTrace(const DL_TraceData& d) override {
		std::vector<glm::vec2> pts;
		pts.reserve(5);
		for (int i = 0; i < 4; ++i) {
			const glm::vec2 p(static_cast<float>(d.x[i]), static_cast<float>(d.y[i]));
			if (pts.empty() || glm::distance(p, pts.back()) > 1e-5f) {
				pts.push_back(p);
			}
		}
		if (pts.size() >= 3 && glm::distance(pts.front(), pts.back()) > 1e-5f) {
			pts.push_back(pts.front());
		}
		if (pts.size() < 2) {
			return;
		}
		Entity e = makePolylineEntity(pts);
		e.filled = true;
		pushEntity(std::move(e));
	}

	void addSolid(const DL_SolidData& d) override { addTrace(d); }

	void add3dFace(const DL_3dFaceData& d) override { addTrace(d); }

	void addHatch(const DL_HatchData& d) override {
		m_hatchActive = true;
		m_hatchSolid = d.solid;
		m_hatchEntities.clear();
	}

	void addHatchLoop(const DL_HatchLoopData&) override {}

	void addHatchEdge(const DL_HatchEdgeData& d) override {
		if (!appendHatchEdge(d, m_hatchEntities)) {
			noteSkipped("HATCH_EDGE");
		}
	}

	void addBlock(const DL_BlockData& data) override {
		m_dimBlock = false;
		if (data.name.empty()) {
			m_collectingBlock = false;
			m_activeBlock.clear();
			return;
		}
		const bool dim = isDimBlockName(data.name);
		if (data.name[0] == '*' && !dim) {
			m_collectingBlock = false;
			m_activeBlock.clear();
			return;
		}
		m_activeBlock = data.name;
		m_blocks[m_activeBlock].base =
			glm::vec2(static_cast<float>(data.bpx), static_cast<float>(data.bpy));
		m_collectingBlock = true;
		m_dimBlock = dim;
	}

	void endBlock() override {
		m_collectingBlock = false;
		m_activeBlock.clear();
	}

	void addInsert(const DL_InsertData& d) override { expandInsert(d, 0); }

	void endEntity() override {
		if (m_hatchActive) {
			m_hatchActive = false;
			if (m_hatchSolid) {
				ecs::CPath combined;
				for (const auto& e : m_hatchEntities) {
					const ecs::CPath piece = pathOfEntity(e, 0.25f);
					combined.commands.insert(combined.commands.end(), piece.commands.begin(),
											 piece.commands.end());
				}
				if (combined.commands.size() >= 2) {
					Entity e;
					e.kind = Entity::Kind::Path;
					e.path = std::move(combined);
					e.filled = true;
					pushEntity(std::move(e));
				}
			} else {
				for (auto& e : m_hatchEntities) {
					pushEntity(std::move(e));
				}
			}
			m_hatchEntities.clear();
			m_hatchSolid = false;
			return;
		}
		if (m_leaderActive) {
			m_leaderActive = false;
			if (m_leaderPts.size() >= 2) {
				pushEntity(makePolylineEntity(m_leaderPts));
			}
			m_leaderPts.clear();
			return;
		}
		if (m_mtextPending) {
			flushMText();
			return;
		}
		if (!m_pendingVertices.empty()) {
			flushPolyline();
			return;
		}
		flushSpline();
	}

	void endSequence() override {
		if (!m_pendingVertices.empty()) {
			flushPolyline();
		}
		flushSpline();
	}

	void addXLine(const DL_XLineData& d) override {
		pushEntity(makeXLineEntity(Entity::Kind::XLine,
								   {static_cast<float>(d.bx), static_cast<float>(d.by)},
								   {static_cast<float>(d.dx), static_cast<float>(d.dy)}));
	}
	void addRay(const DL_RayData& d) override {
		pushEntity(makeXLineEntity(Entity::Kind::Ray,
								   {static_cast<float>(d.bx), static_cast<float>(d.by)},
								   {static_cast<float>(d.dx), static_cast<float>(d.dy)}));
	}
	void addText(const DL_TextData& d) override { pushText(d); }
	void addMText(const DL_MTextData& d) override {
		flushMText();
		m_mtext = d;
		m_mtextPending = true;
	}
	void addMTextChunk(const std::string& chunk) override {
		if (m_mtextPending) {
			m_mtext.text += chunk;
		}
	}
	void addArcAlignedText(const DL_ArcAlignedTextData& d) override {
		const float mid = 0.5f * static_cast<float>(d.startAngle + d.endAngle);
		const float radius = static_cast<float>(d.radius + d.offset);
		pushEntity(makeTextEntity(d.text,
								  {static_cast<float>(d.cx) + radius * std::cos(mid),
								   static_cast<float>(d.cy) + radius * std::sin(mid)},
								  static_cast<float>(d.height), mid * kRadToDeg));
	}
	void addAttribute(const DL_AttributeData& d) override { pushText(d); }
	void addDimAlign(const DL_DimensionData& d, const DL_DimAlignedData&) override {
		rememberDimText(d);
	}
	void addDimLinear(const DL_DimensionData& d, const DL_DimLinearData&) override {
		rememberDimText(d);
	}
	void addDimRadial(const DL_DimensionData& d, const DL_DimRadialData&) override {
		rememberDimText(d);
	}
	void addDimDiametric(const DL_DimensionData& d, const DL_DimDiametricData&) override {
		rememberDimText(d);
	}
	void addDimAngular(const DL_DimensionData& d, const DL_DimAngular2LData&) override {
		rememberDimText(d);
	}
	void addDimAngular3P(const DL_DimensionData& d, const DL_DimAngular3PData&) override {
		rememberDimText(d);
	}
	void addDimOrdinate(const DL_DimensionData& d, const DL_DimOrdinateData&) override {
		rememberDimText(d);
	}
	void addLeader(const DL_LeaderData&) override {
		m_leaderActive = true;
		m_leaderPts.clear();
	}
	void addLeaderVertex(const DL_LeaderVertexData& d) override {
		m_leaderPts.emplace_back(static_cast<float>(d.x), static_cast<float>(d.y));
	}
	void addImage(const DL_ImageData& d) override {
		Entity e;
		e.kind = Entity::Kind::Image;
		e.image.pos = {static_cast<float>(d.ipx), static_cast<float>(d.ipy)};
		const float px = static_cast<float>(std::max(1, d.width));
		const float py = static_cast<float>(std::max(1, d.height));
		e.image.size = {static_cast<float>(std::hypot(d.ux, d.uy)) * px,
						static_cast<float>(std::hypot(d.vx, d.vy)) * py};
		const auto it = m_imageFiles.find(d.ref);
		e.image.href = (it != m_imageFiles.end()) ? it->second : d.ref;
		e.image.opacity = 1.f - static_cast<float>(d.fade) / 100.f;
		pushEntity(std::move(e));
	}
	void linkImage(const DL_ImageDefData& d) override {
		if (d.ref.empty()) {
			return;
		}
		m_imageFiles[d.ref] = d.file;
		auto patch = [&](Entity& e) {
			if (e.kind == Entity::Kind::Image && e.image.href == d.ref) {
				e.image.href = d.file;
			}
		};
		for (auto& layer : m_layers) {
			for (auto& e : layer.entities) {
				patch(e);
			}
		}
		for (auto& [name, block] : m_blocks) {
			(void)name;
			for (auto& e : block.entities) {
				patch(e);
			}
		}
	}

	/** @brief Finish deferred work and hand over the layers. */
	std::vector<Layer> takeLayers() {
		if (!m_pendingVertices.empty()) {
			flushPolyline();
		}
		flushSpline();
		flushMText();
		flushPendingInserts();
		m_collectingBlock = false;
		m_dimBlock = false;
		m_activeBlock.clear();
		flushDimensionBlocks();
		resolveImageHrefs();
		return std::move(m_layers);
	}

	/** @brief One line naming what the file carried but this loader dropped. */
	std::string summary() const {
		std::ostringstream ss;
		bool any = false;
		if (m_deferredInsertResolved > 0) {
			ss << "deferred INSERT resolved=" << m_deferredInsertResolved << " ";
			any = true;
		}
		if (m_deferredInsertFailed > 0) {
			ss << "INSERT unresolved=" << m_deferredInsertFailed << " ";
			any = true;
		}
		for (const auto& [key, count] : m_skipped) {
			if (count <= 0) {
				continue;
			}
			ss << key << "=" << count << " ";
			any = true;
		}
		return any ? ss.str() : std::string();
	}

  private:
	std::vector<Layer> m_layers;
	std::map<std::string, std::size_t> m_layerIndex;
	std::map<std::string, glm::vec4> m_layerColors;
	std::map<std::string, std::string> m_layerLinetypes;
	std::map<std::string, std::vector<double>> m_linetypes;
	std::vector<double> m_pendingLinetypeDashes;
	float m_globalLtscale = 1.f;
	std::map<std::string, Block> m_blocks;

	bool m_collectingBlock = false;
	bool m_dimBlock = false;
	std::string m_activeBlock;
	DL_MTextData m_mtext{0, 0, 0, 1, 0, 0, 2.5, 0, 7, 1, 1, 1.0, "", "Standard", 0};
	bool m_mtextPending = false;
	std::vector<Entity> m_dimFallbackTexts;
	bool m_flushedDimGeometry = false;

	DL_Dxf* m_reader = nullptr;
	std::vector<BulgeVertex> m_pendingVertices;
	bool m_polylineClosed = false;
	float m_polylineWidthMm = 0.f;

	ecs::CSpline m_spline;
	bool m_splinePending = false;

	bool m_hatchActive = false;
	bool m_hatchSolid = false;
	std::vector<Entity> m_hatchEntities;

	bool m_leaderActive = false;
	std::vector<glm::vec2> m_leaderPts;
	std::map<std::string, std::string> m_imageFiles;

	std::vector<DL_InsertData> m_pendingInserts;
	std::map<std::string, int> m_skipped;
	int m_deferredInsertResolved = 0;
	int m_deferredInsertFailed = 0;

	void noteSkipped(const char* key) { ++m_skipped[key]; }

	Layer& ensureLayer(const std::string& name) {
		const auto it = m_layerIndex.find(name);
		if (it != m_layerIndex.end()) {
			return m_layers[it->second];
		}
		m_layerIndex[name] = m_layers.size();
		Layer layer;
		layer.name = name;
		const auto colorIt = m_layerColors.find(name);
		layer.color = (colorIt != m_layerColors.end())
						  ? colorIt->second
						  : paletteColor(static_cast<int>(m_layers.size()));
		m_layers.push_back(std::move(layer));
		return m_layers.back();
	}

	glm::vec4 layerColorFor(const std::string& name) const {
		const auto it = m_layerColors.find(name);
		if (it != m_layerColors.end()) {
			return it->second;
		}
		const auto idxIt = m_layerIndex.find(name);
		return paletteColor(idxIt != m_layerIndex.end() ? static_cast<int>(idxIt->second) : 0);
	}

	void pushEntity(Entity&& e) {
		std::string layerName = getAttributes().getLayer();
		if (layerName.empty()) {
			layerName = "0";
		}
		e.layer = layerName;
		e.color = resolveEntityColor(getAttributes(), layerColorFor(layerName));
		if (e.strokeWidthMm <= 0.f) {
			const int width = getAttributes().getWidth();
			if (width > 0) {
				e.strokeWidthMm = static_cast<float>(width) * 0.01f;
			}
		}
		if (e.dashPatternMm.empty() && !e.filled) {
			std::string lt = upperAscii(getAttributes().getLinetype());
			if (lt.empty() || lt == "BYLAYER") {
				const auto lit = m_layerLinetypes.find(layerName);
				if (lit != m_layerLinetypes.end()) {
					lt = lit->second;
				} else {
					lt.clear();
				}
			}
			if (!lt.empty() && lt != "CONTINUOUS" && lt != "BYBLOCK" && lt != "BYLAYER") {
				e.linetype = lt;
				const auto dt = m_linetypes.find(lt);
				const std::vector<double> elems =
					(dt != m_linetypes.end()) ? dt->second : builtinLinetypeDashes(lt);
				if (!elems.empty()) {
					const double entScale = getAttributes().getLinetypeScale();
					const float scale =
						m_globalLtscale * (entScale > 1e-6 ? static_cast<float>(entScale) : 1.f);
					e.dashPatternMm = dxfElementsToSvgDashMm(elems, scale);
				}
			}
		}
		if (m_dimBlock) {
			e.fromDimension = true;
		}
		if (e.kind == Entity::Kind::Text) {
			e.text.color = ecs::CColor::fromRgba(e.color);
		}
		pushToTarget(std::move(e));
	}

	void resolveImageHrefs() {
		auto patch = [&](Entity& e) {
			if (e.kind != Entity::Kind::Image) {
				return;
			}
			const auto it = m_imageFiles.find(e.image.href);
			if (it != m_imageFiles.end()) {
				e.image.href = it->second;
			}
		};
		for (auto& layer : m_layers) {
			for (auto& e : layer.entities) {
				patch(e);
			}
		}
		for (auto& [name, block] : m_blocks) {
			(void)name;
			for (auto& e : block.entities) {
				patch(e);
			}
		}
	}

	void pushText(const DL_TextData& d) {
		const bool useAlign = d.hJustification != 0 || d.vJustification != 0;
		const glm::vec2 origin =
			useAlign ? glm::vec2(static_cast<float>(d.apx), static_cast<float>(d.apy))
					 : glm::vec2(static_cast<float>(d.ipx), static_cast<float>(d.ipy));
		pushEntity(makeTextEntity(d.text, origin, static_cast<float>(d.height),
								  static_cast<float>(d.angle)));
	}

	void flushMText() {
		if (!m_mtextPending) {
			return;
		}
		m_mtextPending = false;
		float angle = static_cast<float>(m_mtext.angle);
		if (std::abs(m_mtext.dirx) + std::abs(m_mtext.diry) > 1e-8) {
			angle = std::atan2(static_cast<float>(m_mtext.diry), static_cast<float>(m_mtext.dirx)) *
					kRadToDeg;
		}
		pushEntity(makeTextEntity(
			m_mtext.text, {static_cast<float>(m_mtext.ipx), static_cast<float>(m_mtext.ipy)},
			static_cast<float>(m_mtext.height), angle));
		m_mtext = DL_MTextData(0, 0, 0, 1, 0, 0, 2.5, 0, 7, 1, 1, 1.0, "", "Standard", 0);
	}

	void rememberDimText(const DL_DimensionData& d) {
		if (d.text.empty() || d.text == "<>" || d.text == " ") {
			return;
		}
		const float height = d.dimScale > 0.0 ? static_cast<float>(d.dimScale * 2.5) : 2.5f;
		Entity e = makeTextEntity(d.text, {static_cast<float>(d.mpx), static_cast<float>(d.mpy)},
								  height, static_cast<float>(d.angle));
		e.fromDimension = true;
		m_dimFallbackTexts.push_back(std::move(e));
	}

	void flushDimensionBlocks() {
		for (const auto& [name, block] : m_blocks) {
			if (!isDimBlockName(name)) {
				continue;
			}
			for (const auto& src : block.entities) {
				Entity e = src;
				e.fromDimension = true;
				if (e.kind == Entity::Kind::Text) {
					e.text.color = ecs::CColor::fromRgba(e.color);
				}
				pushToTarget(std::move(e));
				m_flushedDimGeometry = true;
			}
		}
		if (!m_flushedDimGeometry) {
			for (auto& e : m_dimFallbackTexts) {
				pushToTarget(std::move(e));
			}
		}
		m_dimFallbackTexts.clear();
	}

	void pushToTarget(Entity&& e) {
		if (m_collectingBlock && !m_activeBlock.empty()) {
			m_blocks[m_activeBlock].entities.push_back(std::move(e));
			return;
		}
		ensureLayer(e.layer).entities.push_back(std::move(e));
	}

	void flushPolyline() {
		std::vector<Entity> pieces;
		appendBulgePolyline(m_pendingVertices, m_polylineClosed, pieces);
		for (auto& e : pieces) {
			if (m_polylineWidthMm > 0.f) {
				e.strokeWidthMm = m_polylineWidthMm;
			}
			pushEntity(std::move(e));
		}
		m_pendingVertices.clear();
		m_polylineClosed = false;
		m_polylineWidthMm = 0.f;
	}

	void flushSpline() {
		if (!m_splinePending) {
			return;
		}
		m_splinePending = false;
		if (m_spline.controlPoints.empty() && m_spline.fitPoints.empty()) {
			m_spline = ecs::CSpline{};
			return;
		}
		// Empty weights mean "all ones" - do not carry a redundant array.
		const bool rational = std::any_of(m_spline.weights.begin(), m_spline.weights.end(),
										  [](float w) { return std::abs(w - 1.f) > 1e-6f; });
		if (!rational) {
			m_spline.weights.clear();
		}

		Entity e;
		e.kind = Entity::Kind::Spline;
		e.spline = std::move(m_spline);
		m_spline = ecs::CSpline{};
		pushEntity(std::move(e));
	}

	void expandInsert(const DL_InsertData& d, int depth) {
		if (d.name.empty() || depth > kMaxInsertDepth) {
			return;
		}
		const auto it = m_blocks.find(d.name);
		if (it == m_blocks.end()) {
			// Blocks may be defined after the INSERT that uses them.
			m_pendingInserts.push_back(d);
			return;
		}

		const Block& block = it->second;
		const int cols = std::max(1, d.cols);
		const int rows = std::max(1, d.rows);
		for (int row = 0; row < rows; ++row) {
			for (int col = 0; col < cols; ++col) {
				InsertXform t;
				t.base = block.base;
				t.offset = {static_cast<float>(d.ipx + static_cast<double>(col) * d.colSp),
							static_cast<float>(d.ipy + static_cast<double>(row) * d.rowSp)};
				t.sx = static_cast<float>(d.sx);
				t.sy = static_cast<float>(d.sy);
				t.angleDegrees = static_cast<float>(d.angle);

				for (const auto& src : block.entities) {
					Entity expanded = xformEntity(src, t);
					if (expanded.layer.empty()) {
						expanded.layer = "0";
					}
					pushToTarget(std::move(expanded));
				}
			}
		}
	}

	void flushPendingInserts() {
		int passes = 0;
		bool progress = true;
		while (progress && passes < 32 && !m_pendingInserts.empty()) {
			progress = false;
			++passes;
			std::vector<DL_InsertData> queue;
			queue.swap(m_pendingInserts);
			for (auto& pending : queue) {
				if (m_blocks.count(pending.name) != 0) {
					expandInsert(pending, 0);
					++m_deferredInsertResolved;
					progress = true;
				} else {
					m_pendingInserts.push_back(std::move(pending));
				}
			}
		}
		m_deferredInsertFailed += static_cast<int>(m_pendingInserts.size());
		m_pendingInserts.clear();
	}
};

void buildDocument(RigDxfAdapter& adapter, Document& out) {
	out.layers = adapter.takeLayers();
	if (const std::string skipped = adapter.summary(); !skipped.empty()) {
		out.errors.push_back("Skipped/unresolved: " + skipped);
	}
	out.layers.erase(std::remove_if(out.layers.begin(), out.layers.end(),
									[](const Layer& l) { return l.entities.empty(); }),
					 out.layers.end());
	recomputeBounds(out);
}

} // namespace

glm::vec4 aciIndexToRgba(int aci) {
	const int index = aci < 0 ? -aci : aci;
	if (index <= 0 || index >= 256) {
		return {0.f, 0.f, 0.f, 1.f};
	}
	const double* rgb = dxfColors[index];
	return {static_cast<float>(rgb[0]), static_cast<float>(rgb[1]), static_cast<float>(rgb[2]),
			1.f};
}

bool readDxfFile(const std::string& path, Document& out) {
	out = {};
	RigDxfAdapter adapter;
	DL_Dxf reader;
	adapter.bindReader(&reader);
	if (!reader.in(path, &adapter)) {
		out.errors.push_back("rigDxf: could not read '" + path + "'");
		return false;
	}
	buildDocument(adapter, out);
	return !out.empty();
}

bool readDxfBuffer(const std::vector<char>& bytes, Document& out) {
	out = {};
	std::istringstream stream(std::string(bytes.begin(), bytes.end()));
	RigDxfAdapter adapter;
	DL_Dxf reader;
	adapter.bindReader(&reader);
	if (!reader.in(stream, &adapter)) {
		out.errors.push_back("rigDxf: could not parse DXF buffer");
		return false;
	}
	buildDocument(adapter, out);
	return !out.empty();
}

} // namespace detail
} // namespace dxf
} // namespace rigkit
