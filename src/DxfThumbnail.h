#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace rigkit {
namespace dxf {

/**
 * @brief CPU raster of a DXF for file-browser Icons.
 * @details Loads through loadFile + flattenToParsed, then paints PathFlatten
 * contours into an RGBA tile. Long edge is capped at @p maxEdge. Stroke-first
 * (CAD default); filled entities get a coverage fill. No GL context and no UI
 * pack. Text and images are skipped - path geometry only.
 */
bool rasterizeFileThumbnail(const std::string& pathUtf8, int maxEdge, int& w, int& h,
							std::vector<std::uint8_t>& rgba);

} // namespace dxf
} // namespace rigkit
