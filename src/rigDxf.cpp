#include "rigDxf.h"
#include "PlotDxfFormats.h"

#include "DxfThumbnail.h"
#include "core/RigKitEngine.h"
#include "core/pack/PackRegistry.h"

#include <spdlog/spdlog.h>

#if defined(RIGKIT_HAS_RIGIMGUI)
#include "rigImGui.h"
#endif

namespace rigkit {

rigDxf::rigDxf() : IPack("rigDxf") {}

bool rigDxf::init() {
	spdlog::info("[rigDxf] init");
	return true;
}

void rigDxf::setup() {
	auto* engine = getEngine();
	if (engine) {
		if (auto* ecs = engine->getECSManager()) {
			dxf::registerPlotFormats(*ecs);
		}
	}

	spdlog::info("[rigDxf] setup (LINE / LWPOLYLINE loader ready)");
	registerFileThumbnails();
}

void rigDxf::onUiAttached() {
	registerFileThumbnails();
}

void rigDxf::registerFileThumbnails() {
#if defined(RIGKIT_HAS_RIGIMGUI)
	auto* engine = getEngine();
	if (!engine) {
		return;
	}
	Mui* mui = rigImGui::mui(engine);
	if (!mui) {
		return;
	}
	mui->registerFileThumbnailDecoder(".dxf", [](const std::string& path, int maxEdge,
												 Mui::FileThumbnailPixels& out) {
		return dxf::rasterizeFileThumbnail(path, maxEdge, out.w, out.h, out.rgba);
	});
#endif
}

} // namespace rigkit

namespace {
struct rigDxfRegistrar {
	rigDxfRegistrar() {
		rigkit::PackRegistry::instance().addFactory("rigDxf", []() {
			return std::shared_ptr<rigkit::IPack>(std::make_shared<rigkit::rigDxf>());
		});
	}
};
static rigDxfRegistrar rigDxf_auto_reg;
} // namespace
