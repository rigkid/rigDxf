#include "DxfLoader.h"

#include "DxfInternal.h"

namespace rigkit {
namespace dxf {

std::vector<std::vector<glm::vec2>> polylinesOf(const Entity& entity, float tolUnits) {
	return detail::contoursOfEntity(entity, tolUnits);
}

glm::vec4 aciToColor(int aci) {
	return detail::aciIndexToRgba(aci);
}

bool loadFile(const std::string& path, Document& out) {
	return detail::readDxfFile(path, out);
}

bool loadBuffer(const std::vector<char>& bytes, Document& out) {
	return detail::readDxfBuffer(bytes, out);
}

bool loadFile(const std::string& path, plot::ParsedPathDoc& out) {
	out = {};
	Document doc;
	if (!loadFile(path, doc)) {
		return false;
	}
	flattenToParsed(doc, out);
	return !out.empty();
}

CurvePromotionResult joinAndPromoteCurves(Document& doc, const CurvePromotionSettings& settings,
										  float joinTolMm, bool join) {
	if (join) {
		joinConnectedPaths(doc, joinTolMm);
	}
	return promoteCurves(doc, settings);
}

bool save(const Document& doc, const std::string& path, const SaveSettings& settings) {
	const Document prepared = detail::prepareForSave(doc, settings);
	if (prepared.empty()) {
		return false;
	}
	return detail::writeDxfFile(prepared, path, settings);
}

} // namespace dxf
} // namespace rigkit
