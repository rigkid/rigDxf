#include "rigDxf.h"
#include "PlotDxfFormats.h"

#include <spdlog/spdlog.h>
#include "core/RigKitEngine.h"
#include "core/pack/PackRegistry.h"

namespace rigkit {

rigDxf::rigDxf() : IPack("rigDxf") {
	

}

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
