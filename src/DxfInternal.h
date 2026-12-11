#pragma once

#include <glm/glm.hpp>

#include <string>
#include <vector>

#include "DxfDocument.h"

namespace rigkit {
namespace dxf {
namespace detail {

inline constexpr float kPi = 3.14159265358979323846f;
inline constexpr float kTwoPi = 2.f * kPi;
inline constexpr float kDegToRad = kPi / 180.f;
inline constexpr float kRadToDeg = 180.f / kPi;
inline constexpr double kTwoPiD = 6.283185307179586476925;

struct Bounds {
	float minX = 0.f;
	float minY = 0.f;
	float maxX = 0.f;
	float maxY = 0.f;
	bool empty = true;

	void add(const glm::vec2& p) {
		if (empty) {
			minX = maxX = p.x;
			minY = maxY = p.y;
			empty = false;
			return;
		}
		if (p.x < minX) {
			minX = p.x;
		}
		if (p.y < minY) {
			minY = p.y;
		}
		if (p.x > maxX) {
			maxX = p.x;
		}
		if (p.y > maxY) {
			maxY = p.y;
		}
	}
};

struct BulgeVertex {
	glm::vec2 pos{0.f, 0.f};
	double bulge = 0.0;
};

struct InsertXform {
	glm::vec2 base{0.f, 0.f};
	glm::vec2 offset{0.f, 0.f};
	float sx = 1.f;
	float sy = 1.f;
	float angleDegrees = 0.f;
};

// DxfEntityGeom.cpp
glm::vec4 color24ToRgba(int color24);
glm::vec4 paletteColor(int index);
std::string upperAscii(std::string s);
std::vector<double> builtinLinetypeDashes(const std::string& upperName);
std::vector<float> dxfElementsToSvgDashMm(const std::vector<double>& raw, float scale);
std::vector<double> svgDashToDxfElements(const std::vector<float>& dash, double& outTotalLen);

bool sweepIsFullTurn(float startDegrees, float endDegrees);
std::vector<std::vector<glm::vec2>> contoursOfEntity(const Entity& entity, float tolMm);
bool pointOfEntity(const Entity& entity, glm::vec2& out);
void recomputeBounds(Document& doc);

Entity makePolylineEntity(const std::vector<glm::vec2>& pts);
Entity makeLineEntity(const glm::vec2& a, const glm::vec2& b);
Entity makeCircleEntity(const glm::vec2& center, float radius);
Entity makeArcEntity(const glm::vec2& center, float radius, float startDegrees, float endDegrees);
Entity makeEllipseEntity(const glm::vec2& center, const glm::vec2& majorAxis, float ratio,
						 double startParam, double endParam);
Entity makeTextEntity(const std::string& utf8, const glm::vec2& baseline, float height,
					  float rotationDegrees);
Entity makeXLineEntity(Entity::Kind kind, const glm::vec2& origin, const glm::vec2& dir);

void normalizeArcAngles(ecs::CArc& arc);
void appendBulgePolyline(const std::vector<BulgeVertex>& verts, bool closed,
						 std::vector<Entity>& out);
Entity xformEntity(const Entity& src, const InsertXform& t);
bool clipAxisLine(const glm::vec2& origin, const glm::vec2& dir, float minX, float minY, float maxX,
				  float maxY, bool ray, glm::vec2& a, glm::vec2& b);
ecs::CPath pathOfEntity(const Entity& entity, float tolMm);
bool polylineAnchors(const ecs::CPath& path, std::vector<glm::vec2>& out, bool& closed);

// DxfAdapter.cpp
glm::vec4 aciIndexToRgba(int aci);
bool readDxfFile(const std::string& path, Document& out);
bool readDxfBuffer(const std::vector<char>& bytes, Document& out);

// DxfDocumentOps.cpp
Document prepareForSave(const Document& doc, const SaveSettings& settings);

// DxfWriter.cpp
bool writeDxfFile(const Document& prepared, const std::string& path, const SaveSettings& settings);

} // namespace detail
} // namespace dxf
} // namespace rigkit
