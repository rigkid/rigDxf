#include <cstdio>
#include <string>

#include "DxfLoader.h"

int main(int argc, char** argv) {
	if (argc < 2) {
		std::printf("usage: dxf_inspect <file.dxf>...\n");
		return 1;
	}
	int failed = 0;
	for (int a = 1; a < argc; ++a) {
		const char* path = argv[a];
		rigkit::dxf::Document doc;
		const bool ok = rigkit::dxf::loadFile(path, doc);
		std::printf("==== %s ====\n", path);
		if (!ok || doc.empty()) {
			std::printf("FAIL load empty=%d\n", doc.empty() ? 1 : 0);
			for (const auto& err : doc.errors) {
				std::printf("  err: %s\n", err.c_str());
			}
			++failed;
			continue;
		}
		int pathN = 0, arcN = 0, ellN = 0, splN = 0, ptN = 0, textN = 0, imgN = 0, xlineN = 0;
		int entities = 0;
		int bulgeArcs = 0;
		for (const auto& layer : doc.layers) {
			std::printf("layer '%s' visible=%d entities=%zu color=(%.2f,%.2f,%.2f)\n",
						layer.name.c_str(), layer.visible ? 1 : 0, layer.entities.size(),
						layer.color.r, layer.color.g, layer.color.b);
			for (const auto& e : layer.entities) {
				++entities;
				using Kind = rigkit::dxf::Entity::Kind;
				switch (e.kind) {
				case Kind::Path:
					++pathN;
					break;
				case Kind::Arc:
					++arcN;
					break;
				case Kind::Ellipse:
					++ellN;
					break;
				case Kind::Spline:
					++splN;
					break;
				case Kind::Point:
					++ptN;
					break;
				case Kind::Text:
					++textN;
					break;
				case Kind::Image:
					++imgN;
					break;
				case Kind::XLine:
				case Kind::Ray:
					++xlineN;
					break;
				}
			}
		}
		std::printf("bounds min=(%.3f,%.3f) size=%.3f x %.3f\n", doc.minX, doc.minY, doc.contentW,
					doc.contentH);
		std::printf("totals entities=%d path=%d arc=%d ellipse=%d spline=%d point=%d text=%d "
					"image=%d xline=%d\n",
					entities, pathN, arcN, ellN, splN, ptN, textN, imgN, xlineN);
		for (const auto& err : doc.errors) {
			std::printf("  warn: %s\n", err.c_str());
		}
		(void)bulgeArcs;
	}
	return failed ? 1 : 0;
}
