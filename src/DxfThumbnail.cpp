#include "DxfThumbnail.h"

#include "DxfLoader.h"
#include "PathBounds.h"
#include "PathFlatten.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace rigkit {
namespace dxf {
namespace {

struct Tile {
	int w = 0;
	int h = 0;
	float ox = 0.f;
	float oy = 0.f;
	float scale = 1.f;
	std::vector<std::uint8_t> rgba;
};

void putPixel(Tile& tile, int x, int y, const glm::vec4& c) {
	if (x < 0 || y < 0 || x >= tile.w || y >= tile.h || c.a <= 0.f) {
		return;
	}
	const size_t i =
		(static_cast<size_t>(y) * static_cast<size_t>(tile.w) + static_cast<size_t>(x)) * 4;
	const float sa = std::clamp(c.a, 0.f, 1.f);
	const float da = tile.rgba[i + 3] / 255.f;
	const float outA = sa + da * (1.f - sa);
	auto mix = [&](float src, std::uint8_t dst) {
		const float d = dst / 255.f;
		const float v = (src * sa + d * da * (1.f - sa)) / std::max(outA, 1e-6f);
		return static_cast<std::uint8_t>(std::lround(std::clamp(v, 0.f, 1.f) * 255.f));
	};
	tile.rgba[i + 0] = mix(c.r, tile.rgba[i + 0]);
	tile.rgba[i + 1] = mix(c.g, tile.rgba[i + 1]);
	tile.rgba[i + 2] = mix(c.b, tile.rgba[i + 2]);
	tile.rgba[i + 3] = static_cast<std::uint8_t>(std::lround(std::clamp(outA, 0.f, 1.f) * 255.f));
}

int windingAt(const std::vector<glm::vec2>& poly, float x, float y) {
	int w = 0;
	const size_t n = poly.size();
	if (n < 2) {
		return 0;
	}
	for (size_t i = 0; i < n; ++i) {
		const glm::vec2& a = poly[i];
		const glm::vec2& b = poly[(i + 1) % n];
		if ((a.y <= y) == (b.y <= y)) {
			continue;
		}
		const float t = (y - a.y) / (b.y - a.y);
		const float xi = a.x + t * (b.x - a.x);
		if (xi > x) {
			w += (b.y > a.y) ? 1 : -1;
		}
	}
	return w;
}

bool hitContours(const std::vector<std::vector<glm::vec2>>& contours, float x, float y) {
	int w = 0;
	for (const auto& c : contours) {
		w += windingAt(c, x, y);
	}
	return w != 0;
}

float distSeg(const glm::vec2& a, const glm::vec2& b, const glm::vec2& p) {
	const glm::vec2 d = b - a;
	const float len2 = glm::dot(d, d);
	if (len2 <= 1e-12f) {
		return glm::length(p - a);
	}
	const float t = std::clamp(glm::dot(p - a, d) / len2, 0.f, 1.f);
	return glm::length(p - (a + t * d));
}

bool hitStroke(const std::vector<std::vector<glm::vec2>>& contours, float x, float y, float half) {
	const glm::vec2 p{x, y};
	for (const auto& c : contours) {
		if (c.size() < 2) {
			continue;
		}
		for (size_t i = 1; i < c.size(); ++i) {
			if (distSeg(c[i - 1], c[i], p) <= half) {
				return true;
			}
		}
	}
	return false;
}

glm::vec4 strokeColor(const plot::PathSourceLayer& layer, const ecs::CPaths& bag, size_t i) {
	if (i < bag.pathStrokeColors.size()) {
		return bag.pathStrokeColors[i];
	}
	if (i < bag.pathColors.size()) {
		return bag.pathColors[i];
	}
	return layer.layerColor;
}

glm::vec4 fillColor(const plot::PathSourceLayer& layer, const ecs::CPaths& bag, size_t i) {
	if (i < bag.pathColors.size()) {
		return bag.pathColors[i];
	}
	return layer.layerColor;
}

void paintPath(Tile& tile, const plot::PathSourceLayer& layer, const ecs::CPaths& bag, size_t i) {
	const auto contours = path::flattenPathContours(bag.paths[i], 0.35f);
	if (contours.empty()) {
		return;
	}
	const path::PathBounds b = path::boundsOfPath(bag.paths[i], 0.35f);
	if (b.empty) {
		return;
	}
	const int minX = std::max(0, static_cast<int>(std::floor(b.minX * tile.scale + tile.ox)) - 2);
	const int minY = std::max(0, static_cast<int>(std::floor(b.minY * tile.scale + tile.oy)) - 2);
	const int maxX =
		std::min(tile.w - 1, static_cast<int>(std::ceil(b.maxX * tile.scale + tile.ox)) + 2);
	const int maxY =
		std::min(tile.h - 1, static_cast<int>(std::ceil(b.maxY * tile.scale + tile.oy)) + 2);
	const bool filled = bag.isFilled(i);
	const bool stroked = bag.isStroked(i);
	const float authored = bag.strokeWidth(i, 0.f);
	// Zero DXF lineweight still needs a visible icon stroke.
	const float halfDoc =
		(authored > 1e-4f) ? (authored * 0.5f) : (0.5f / std::max(tile.scale, 1e-6f));
	for (int y = minY; y <= maxY; ++y) {
		for (int x = minX; x <= maxX; ++x) {
			const float px = (static_cast<float>(x) + 0.5f - tile.ox) / tile.scale;
			const float py = (static_cast<float>(y) + 0.5f - tile.oy) / tile.scale;
			if (filled && hitContours(contours, px, py)) {
				putPixel(tile, x, y, fillColor(layer, bag, i));
			}
			if (stroked && hitStroke(contours, px, py, halfDoc)) {
				putPixel(tile, x, y, strokeColor(layer, bag, i));
			}
		}
	}
}

bool measureDoc(const plot::ParsedPathDoc& doc, float& x0, float& y0, float& w, float& h) {
	bool any = false;
	float minX = 0.f;
	float minY = 0.f;
	float maxX = 0.f;
	float maxY = 0.f;
	auto grow = [&](float x, float y) {
		if (!any) {
			minX = maxX = x;
			minY = maxY = y;
			any = true;
			return;
		}
		minX = std::min(minX, x);
		minY = std::min(minY, y);
		maxX = std::max(maxX, x);
		maxY = std::max(maxY, y);
	};
	for (const auto& layer : doc.layers) {
		for (const auto& p : layer.paths.paths) {
			const path::PathBounds b = path::boundsOfPath(p, 0.5f);
			if (b.empty) {
				continue;
			}
			grow(b.minX, b.minY);
			grow(b.maxX, b.maxY);
		}
	}
	if (doc.contentW > 0.f && doc.contentH > 0.f) {
		x0 = doc.minX;
		y0 = doc.minY;
		w = doc.contentW;
		h = doc.contentH;
		return true;
	}
	if (!any) {
		return false;
	}
	x0 = minX;
	y0 = minY;
	w = std::max(1.f, maxX - minX);
	h = std::max(1.f, maxY - minY);
	return true;
}

} // namespace

bool rasterizeFileThumbnail(const std::string& pathUtf8, int maxEdge, int& w, int& h,
							std::vector<std::uint8_t>& rgba) {
	w = 0;
	h = 0;
	rgba.clear();
	if (pathUtf8.empty() || maxEdge < 1) {
		return false;
	}

	plot::ParsedPathDoc doc;
	if (!loadFile(pathUtf8, doc) || doc.layers.empty()) {
		return false;
	}

	float x0 = 0.f;
	float y0 = 0.f;
	float srcW = 0.f;
	float srcH = 0.f;
	if (!measureDoc(doc, x0, y0, srcW, srcH)) {
		return false;
	}
	const float edge = std::max(srcW, srcH);
	const float scale =
		(edge > static_cast<float>(maxEdge)) ? (static_cast<float>(maxEdge) / edge) : 1.f;
	Tile tile;
	tile.w = std::max(1, static_cast<int>(srcW * scale + 0.5f));
	tile.h = std::max(1, static_cast<int>(srcH * scale + 0.5f));
	tile.scale = scale;
	tile.ox = -x0 * scale;
	tile.oy = -y0 * scale;
	tile.rgba.assign(static_cast<size_t>(tile.w) * static_cast<size_t>(tile.h) * 4, 0);

	for (const auto& layer : doc.layers) {
		if (!layer.visible) {
			continue;
		}
		const auto& bag = layer.paths;
		for (size_t i = 0; i < bag.paths.size(); ++i) {
			if (bag.paths[i].empty() || bag.isTravel(i)) {
				continue;
			}
			paintPath(tile, layer, bag, i);
		}
	}

	w = tile.w;
	h = tile.h;
	rgba = std::move(tile.rgba);
	return true;
}

} // namespace dxf
} // namespace rigkit
