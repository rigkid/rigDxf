#include <glm/glm.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <utility>
#include <vector>

#include "DxfInternal.h"
#include "DxfLoader.h"
#include "PathFlatten.h"

namespace rigkit {
namespace dxf {
namespace {

using Cmd = ecs::CPath::Cmd;

/// Uniform scale about the origin (1:1 lock leaves geometry unchanged).
void scaleUniform(Document& doc, float scale) {
	if (std::fabs(scale - 1.f) < 1e-8f) {
		return;
	}
	if (std::fabs(scale) < 1e-12f) {
		return;
	}
	for (auto& layer : doc.layers) {
		for (auto& entity : layer.entities) {
			switch (entity.kind) {
			case Entity::Kind::Path:
			case Entity::Kind::Point:
				for (auto& cmd : entity.path.commands) {
					if (cmd.type == Cmd::CubicTo) {
						cmd.c1 *= scale;
						cmd.c2 *= scale;
					} else if (cmd.type == Cmd::QuadTo) {
						cmd.c1 *= scale;
					}
					if (cmd.type != Cmd::Close) {
						cmd.p *= scale;
					}
				}
				entity.strokeWidthMm *= std::abs(scale);
				break;
			case Entity::Kind::Arc:
				entity.arc.cx *= scale;
				entity.arc.cy *= scale;
				entity.arc.rx *= scale;
				entity.arc.ry *= scale;
				entity.strokeWidthMm *= std::abs(scale);
				break;
			case Entity::Kind::Ellipse:
				entity.ellipse.cx *= scale;
				entity.ellipse.cy *= scale;
				entity.ellipse.rx *= scale;
				entity.ellipse.ry *= scale;
				entity.strokeWidthMm *= std::abs(scale);
				break;
			case Entity::Kind::Spline:
				for (auto& p : entity.spline.controlPoints) {
					p *= scale;
				}
				for (auto& p : entity.spline.fitPoints) {
					p *= scale;
				}
				entity.strokeWidthMm *= std::abs(scale);
				break;
			case Entity::Kind::Text:
				entity.text.baseline *= scale;
				entity.text.size *= std::abs(scale);
				break;
			case Entity::Kind::Image:
				entity.image.pos *= scale;
				entity.image.size *= std::abs(scale);
				break;
			case Entity::Kind::XLine:
			case Entity::Kind::Ray:
				entity.xlineOrigin *= scale;
				break;
			}
			for (float& d : entity.dashPatternMm) {
				d *= std::abs(scale);
			}
		}
	}
	detail::recomputeBounds(doc);
}

} // namespace

namespace detail {

Document prepareForSave(const Document& doc, const SaveSettings& settings) {
	Document out = doc;
	if (settings.mirrorY) {
		flipY(out);
	}
	if (settings.complementArcs) {
		complementArcs(out);
	}
	if (settings.promoteFacetedCircles || settings.promoteFacetedArcs) {
		CurvePromotionSettings promote;
		promote.promoteFacetedCircles = settings.promoteFacetedCircles;
		promote.promoteFacetedArcs = settings.promoteFacetedArcs;
		promoteCurves(out, promote);
	}
	if (settings.mergeEndpoints) {
		joinConnectedPaths(out, settings.mergeTolMm);
	}
	scaleUniform(out, settings.scale);
	if (!settings.exportHiddenLayers) {
		out.layers.erase(std::remove_if(out.layers.begin(), out.layers.end(),
										[](const Layer& layer) { return !layer.visible; }),
						 out.layers.end());
		recomputeBounds(out);
	}
	return out;
}

} // namespace detail

void flattenToParsed(const Document& doc, plot::ParsedPathDoc& out, float tolMm) {
	out = {};
	detail::Bounds bounds;
	struct PendingClip {
		std::size_t layerIndex = 0;
		Entity entity;
	};
	std::vector<PendingClip> clips;

	auto pushPath = [&](plot::PathSourceLayer& dst, const Entity& entity, ecs::CPath path) {
		if (path.commands.size() < 2) {
			return;
		}
		for (const auto& contour : path::flattenPathContours(path, tolMm)) {
			for (const auto& p : contour) {
				bounds.add(p);
			}
		}
		dst.paths.paths.push_back(std::move(path));
		dst.paths.pathColors.push_back(ecs::CColor::fromRgba(entity.color));
		dst.paths.pathFilled.push_back(entity.filled ? 1 : 0);
		dst.paths.pathStroked.push_back(entity.filled ? 0 : 1);
		// Always store a slot so later fallbacks do not become 1 mm.
		dst.paths.pathStrokeWidths.resize(dst.paths.paths.size(), 0.f);
		if (entity.strokeWidthMm > 0.f) {
			dst.paths.pathStrokeWidths.back() = entity.strokeWidthMm;
		}
		if (!entity.dashPatternMm.empty()) {
			dst.paths.pathDash.resize(dst.paths.paths.size());
			dst.paths.pathDash.back() = entity.dashPatternMm;
		}
	};

	for (const auto& layer : doc.layers) {
		plot::PathSourceLayer dst;
		dst.name = layer.name.empty() ? "0" : layer.name;
		dst.layerColor = layer.color;
		dst.visible = layer.visible;

		for (const auto& entity : layer.entities) {
			if (entity.kind == Entity::Kind::Text) {
				if (!entity.text.text.empty()) {
					ecs::TextItem item = entity.text;
					item.color = ecs::CColor::fromRgba(entity.color);
					dst.texts.items.push_back(std::move(item));
					bounds.add(entity.text.baseline);
				}
				continue;
			}
			if (entity.kind == Entity::Kind::Image) {
				dst.images.push_back(entity.image);
				bounds.add(entity.image.pos);
				bounds.add(entity.image.pos + entity.image.size);
				continue;
			}
			if (entity.kind == Entity::Kind::XLine || entity.kind == Entity::Kind::Ray) {
				PendingClip pending;
				pending.layerIndex = out.layers.size();
				pending.entity = entity;
				clips.push_back(std::move(pending));
				continue;
			}
			pushPath(dst, entity, detail::pathOfEntity(entity, tolMm));
		}

		out.layers.push_back(std::move(dst));
	}

	float minX = bounds.empty ? -100.f : bounds.minX;
	float minY = bounds.empty ? -100.f : bounds.minY;
	float maxX = bounds.empty ? 100.f : bounds.maxX;
	float maxY = bounds.empty ? 100.f : bounds.maxY;
	const float padX = std::max(10.f, (maxX - minX) * 0.1f);
	const float padY = std::max(10.f, (maxY - minY) * 0.1f);
	minX -= padX;
	minY -= padY;
	maxX += padX;
	maxY += padY;

	for (const auto& clip : clips) {
		if (clip.layerIndex >= out.layers.size()) {
			continue;
		}
		glm::vec2 a{0.f, 0.f};
		glm::vec2 b{0.f, 0.f};
		if (!detail::clipAxisLine(clip.entity.xlineOrigin, clip.entity.xlineDir, minX, minY, maxX,
								  maxY, clip.entity.kind == Entity::Kind::Ray, a, b)) {
			continue;
		}
		pushPath(out.layers[clip.layerIndex], clip.entity, detail::makeLineEntity(a, b).path);
	}

	out.layers.erase(std::remove_if(out.layers.begin(), out.layers.end(),
									[](const plot::PathSourceLayer& l) {
										return l.paths.paths.empty() && l.texts.items.empty() &&
											   l.images.empty();
									}),
					 out.layers.end());

	out.minX = bounds.empty ? 0.f : bounds.minX;
	out.minY = bounds.empty ? 0.f : bounds.minY;
	out.contentW = bounds.empty ? 0.f : (bounds.maxX - bounds.minX);
	out.contentH = bounds.empty ? 0.f : (bounds.maxY - bounds.minY);
}

void joinConnectedPaths(Document& doc, float tolMm) {
	const float tol = std::max(tolMm, 1e-6f);
	bool any = false;

	for (auto& layer : doc.layers) {
		struct Open {
			std::vector<glm::vec2> pts;
			glm::vec4 color{0.f, 0.f, 0.f, 1.f};
			std::string name;
			float strokeWidthMm = 0.f;
			bool fromDimension = false;
			std::string linetype;
			std::vector<float> dashPatternMm;
		};
		std::vector<Open> open;
		std::vector<Entity> keep;
		keep.reserve(layer.entities.size());

		for (auto& entity : layer.entities) {
			if (entity.kind != Entity::Kind::Path) {
				keep.push_back(std::move(entity));
				continue;
			}
			std::vector<glm::vec2> pts;
			bool closed = false;
			if (!detail::polylineAnchors(entity.path, pts, closed) || closed) {
				keep.push_back(std::move(entity));
				continue;
			}
			Open o;
			o.pts = std::move(pts);
			o.color = entity.color;
			o.name = entity.layer;
			o.strokeWidthMm = entity.strokeWidthMm;
			o.fromDimension = entity.fromDimension;
			o.linetype = entity.linetype;
			o.dashPatternMm = entity.dashPatternMm;
			open.push_back(std::move(o));
		}

		std::vector<char> used(open.size(), 0);
		std::vector<Open> joined;
		joined.reserve(open.size());
		for (std::size_t i = 0; i < open.size(); ++i) {
			if (used[i]) {
				continue;
			}
			used[i] = 1;
			Open cur = std::move(open[i]);
			bool grew = true;
			while (grew) {
				grew = false;
				for (std::size_t j = 0; j < open.size(); ++j) {
					if (used[j]) {
						continue;
					}
					auto& cand = open[j];
					if (cur.dashPatternMm != cand.dashPatternMm) {
						continue;
					}
					if (glm::distance(cur.pts.back(), cand.pts.front()) <= tol) {
						cur.pts.insert(cur.pts.end(), cand.pts.begin() + 1, cand.pts.end());
					} else if (glm::distance(cur.pts.back(), cand.pts.back()) <= tol) {
						cur.pts.insert(cur.pts.end(), cand.pts.rbegin() + 1, cand.pts.rend());
					} else if (glm::distance(cur.pts.front(), cand.pts.back()) <= tol) {
						cur.pts.insert(cur.pts.begin(), cand.pts.begin(), cand.pts.end() - 1);
					} else if (glm::distance(cur.pts.front(), cand.pts.front()) <= tol) {
						cur.pts.insert(cur.pts.begin(), cand.pts.rbegin(), cand.pts.rend() - 1);
					} else {
						continue;
					}
					used[j] = 1;
					grew = true;
				}
			}
			if (cur.pts.size() > 2 && glm::distance(cur.pts.front(), cur.pts.back()) <= tol) {
				cur.pts.back() = cur.pts.front();
			}
			joined.push_back(std::move(cur));
		}

		if (joined.size() < open.size()) {
			any = true;
		}
		for (auto& piece : joined) {
			Entity e = detail::makePolylineEntity(piece.pts);
			e.color = piece.color;
			e.layer = piece.name;
			e.strokeWidthMm = piece.strokeWidthMm;
			e.fromDimension = piece.fromDimension;
			e.linetype = std::move(piece.linetype);
			e.dashPatternMm = std::move(piece.dashPatternMm);
			keep.push_back(std::move(e));
		}
		layer.entities = std::move(keep);
	}

	if (any) {
		detail::recomputeBounds(doc);
	}
}

void translate(Document& doc, const glm::vec2& delta) {
	if (std::fabs(delta.x) < 1e-8f && std::fabs(delta.y) < 1e-8f) {
		return;
	}
	for (auto& layer : doc.layers) {
		for (auto& entity : layer.entities) {
			switch (entity.kind) {
			case Entity::Kind::Path:
			case Entity::Kind::Point:
				for (auto& cmd : entity.path.commands) {
					if (cmd.type == Cmd::CubicTo) {
						cmd.c1 += delta;
						cmd.c2 += delta;
					} else if (cmd.type == Cmd::QuadTo) {
						cmd.c1 += delta;
					}
					if (cmd.type != Cmd::Close) {
						cmd.p += delta;
					}
				}
				break;
			case Entity::Kind::Arc:
				entity.arc.cx += delta.x;
				entity.arc.cy += delta.y;
				break;
			case Entity::Kind::Ellipse:
				entity.ellipse.cx += delta.x;
				entity.ellipse.cy += delta.y;
				break;
			case Entity::Kind::Spline:
				for (auto& p : entity.spline.controlPoints) {
					p += delta;
				}
				for (auto& p : entity.spline.fitPoints) {
					p += delta;
				}
				break;
			case Entity::Kind::Text:
				entity.text.baseline += delta;
				break;
			case Entity::Kind::Image:
				entity.image.pos += delta;
				break;
			case Entity::Kind::XLine:
			case Entity::Kind::Ray:
				entity.xlineOrigin += delta;
				break;
			}
		}
	}
	detail::recomputeBounds(doc);
}

void originToPage(Document& doc) {
	detail::recomputeBounds(doc);
	translate(doc, {-doc.minX, -doc.minY});
}

void applyImportFilter(Document& doc, const ImportFilter& filter) {
	std::vector<Entity> dimMoved;
	for (auto& layer : doc.layers) {
		std::vector<Entity> keep;
		keep.reserve(layer.entities.size());
		for (auto& e : layer.entities) {
			if (e.kind == Entity::Kind::Text && !e.fromDimension && !filter.text) {
				continue;
			}
			if (e.fromDimension && !filter.dimensions) {
				continue;
			}
			if (e.fromDimension && filter.dimensionsOwnLayer) {
				e.layer = "Dimensions";
				dimMoved.push_back(std::move(e));
				continue;
			}
			keep.push_back(std::move(e));
		}
		layer.entities = std::move(keep);
	}

	if (!dimMoved.empty()) {
		Layer* dest = nullptr;
		for (auto& layer : doc.layers) {
			if (layer.name == "Dimensions") {
				dest = &layer;
				break;
			}
		}
		if (dest == nullptr) {
			Layer layer;
			layer.name = "Dimensions";
			doc.layers.push_back(std::move(layer));
			dest = &doc.layers.back();
		}
		for (auto& e : dimMoved) {
			dest->entities.push_back(std::move(e));
		}
	}

	doc.layers.erase(std::remove_if(doc.layers.begin(), doc.layers.end(),
									[](const Layer& l) { return l.entities.empty(); }),
					 doc.layers.end());
	detail::recomputeBounds(doc);
}

void flipY(Document& doc) {
	const float top = doc.minY + doc.contentH;
	for (auto& layer : doc.layers) {
		for (auto& entity : layer.entities) {
			switch (entity.kind) {
			case Entity::Kind::Path:
			case Entity::Kind::Point:
				for (auto& cmd : entity.path.commands) {
					if (cmd.type == Cmd::CubicTo) {
						cmd.c1.y = top - cmd.c1.y;
						cmd.c2.y = top - cmd.c2.y;
					} else if (cmd.type == Cmd::QuadTo) {
						cmd.c1.y = top - cmd.c1.y;
					} else if (cmd.type == Cmd::ArcTo) {
						cmd.xRotDeg = -cmd.xRotDeg;
						cmd.sweep = !cmd.sweep;
					}
					if (cmd.type != Cmd::Close) {
						cmd.p.y = top - cmd.p.y;
					}
				}
				break;
			case Entity::Kind::Arc:
				// Reflection maps the parameter and the axis angle to their
				// negatives, which also reverses the sweep direction.
				entity.arc.cy = top - entity.arc.cy;
				entity.arc.startAngleDegrees = -entity.arc.startAngleDegrees;
				entity.arc.endAngleDegrees = -entity.arc.endAngleDegrees;
				entity.rotationDegrees = -entity.rotationDegrees;
				detail::normalizeArcAngles(entity.arc);
				break;
			case Entity::Kind::Ellipse:
				entity.ellipse.cy = top - entity.ellipse.cy;
				entity.rotationDegrees = -entity.rotationDegrees;
				break;
			case Entity::Kind::Spline:
				for (auto& p : entity.spline.controlPoints) {
					p.y = top - p.y;
				}
				for (auto& p : entity.spline.fitPoints) {
					p.y = top - p.y;
				}
				break;
			case Entity::Kind::Text:
				entity.text.baseline.y = top - entity.text.baseline.y;
				entity.text.rotationDegrees = -entity.text.rotationDegrees;
				break;
			case Entity::Kind::Image:
				entity.image.pos.y = top - (entity.image.pos.y + entity.image.size.y);
				break;
			case Entity::Kind::XLine:
			case Entity::Kind::Ray:
				entity.xlineOrigin.y = top - entity.xlineOrigin.y;
				entity.xlineDir.y = -entity.xlineDir.y;
				break;
			}
		}
	}
	detail::recomputeBounds(doc);
}

void complementArcs(Document& doc) {
	for (auto& layer : doc.layers) {
		for (auto& entity : layer.entities) {
			if (entity.kind != Entity::Kind::Arc) {
				continue;
			}
			auto& arc = entity.arc;
			const float sweep = arc.endAngleDegrees - arc.startAngleDegrees;
			if (std::abs(sweep) >= 359.9f || std::abs(sweep) < 1e-4f) {
				continue;
			}
			// Same circle and same direction, the other way round the rim.
			const float turn = sweep > 0.f ? 360.f : -360.f;
			const float start = arc.endAngleDegrees;
			arc.endAngleDegrees = arc.startAngleDegrees + turn;
			arc.startAngleDegrees = start;
			detail::normalizeArcAngles(arc);
		}
	}
	detail::recomputeBounds(doc);
}

Document documentFromParsed(const plot::ParsedPathDoc& parsed) {
	Document doc;
	for (const auto& src : parsed.layers) {
		Layer layer;
		layer.name = src.name.empty() ? "0" : src.name;
		layer.color = src.layerColor;
		layer.visible = src.visible;
		for (std::size_t i = 0; i < src.paths.paths.size(); ++i) {
			Entity e;
			e.kind = Entity::Kind::Path;
			e.path = src.paths.paths[i];
			e.layer = layer.name;
			e.color = src.paths.fillRgba(i, layer.color);
			e.filled = src.paths.isFilled(i);
			e.strokeWidthMm = src.paths.strokeWidth(i, 0.f);
			if (src.paths.isDashed(i)) {
				e.dashPatternMm = src.paths.pathDash[i];
			}
			layer.entities.push_back(std::move(e));
		}
		for (const auto& text : src.texts.items) {
			Entity e;
			e.kind = Entity::Kind::Text;
			e.text = text;
			e.layer = layer.name;
			e.color = text.color.rgba;
			layer.entities.push_back(std::move(e));
		}
		for (const auto& image : src.images) {
			Entity e;
			e.kind = Entity::Kind::Image;
			e.image = image;
			e.layer = layer.name;
			layer.entities.push_back(std::move(e));
		}
		if (!layer.entities.empty()) {
			doc.layers.push_back(std::move(layer));
		}
	}
	detail::recomputeBounds(doc);
	return doc;
}

} // namespace dxf
} // namespace rigkit
