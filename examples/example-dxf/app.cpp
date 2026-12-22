#include "app.h"

#include "core/RigKitEngine.h"
#include "core/pack/MPack.h"
#include "core/util/AppPaths.h"
#include "packs/rigColorspace/src/rigColorspace.h"
#include "packs/rigComponent/src/CSpatialFrame.h"
#include "packs/rigComponent/src/rigComponent.h"
#include "packs/rigCompositor/src/rigCompositor.h"
#include "packs/rigDxf/src/rigDxf.h"
#include "packs/rigImGui/src/Mui.h"
#include "packs/rigImGui/src/rigImGui.h"
#include "packs/rigImage/src/rigImage.h"
#include "packs/rigPlotComponent/src/CImportOptions.h"
#include "packs/rigPlotComponent/src/CVectorDoc.h"
#include "packs/rigPlotComponent/src/rigPlotComponent.h"
#include "packs/rigPlotter/src/VectorDoc.h"
#include "packs/rigPlotter/src/rigPlotter.h"
#include "packs/rigProject/src/rigProject.h"
#include "packs/rigSvg/src/rigSvg.h"
#include "packs/rigSystems/src/rigSystems.h"
#include "packs/rigVectorEditor/src/CPathEditSelection.h"
#include "packs/rigVectorEditor/src/rigVectorEditor.h"
#include "packs/rigVectorUi/src/VectorDocumentCommands.h"
#include "packs/rigVectorUi/src/rigVectorUi.h"

#include <filesystem>
#include <spdlog/spdlog.h>
#include <string>

namespace {

std::string sourceFileName(const rigkit::VectorDoc& doc) {
	const std::string& path = doc.meta().sourcePath;
	if (path.empty()) {
		return {};
	}
	try {
		return std::filesystem::path(path).filename().string();
	} catch (...) {
		return path;
	}
}

} // namespace

void DxfHeroApp::openDxf(const std::string& path) {
	if (!m_plotter) {
		return;
	}
	bool ok = false;
	if (m_vectorUi) {
		if (auto* cmd = m_vectorUi->documentCommands()) {
			ok = cmd->openPath(path);
		}
	}
	if (!ok) {
		ok = m_plotter->doc().importFile(path);
	}
	if (!ok) {
		spdlog::error("dxf - failed to import {}", path);
		return;
	}
	auto& doc = m_plotter->doc();
	doc.pathEdit().tool = rigkit::ecs::PathEditTool::DirectSelect;
	doc.bumpViewEpoch();
	if (m_mui) {
		m_mui->noteRecentFile(path);
	} else if (m_engine) {
		if (auto* shell = rigkit::guiShell(*m_engine)) {
			shell->commands().noteRecentFile(path);
		}
	}
	spdlog::info("dxf - imported {} layers={}", sourceFileName(doc), doc.layerEntities().size());
}

void DxfHeroApp::setup() {
	spdlog::info("dxf - VectorDoc artboard (DXF import/edit)");
	m_engine->setClearColor(0.07f, 0.07f, 0.086f, 1.f);

	auto* packs = m_engine->getPackManager();
	if (!packs) {
		return;
	}

	packs->registerPack<rigkit::rigComponent>();
	packs->registerPack<rigkit::rigSystems>();
	packs->registerPack<rigkit::rigProject>();
	packs->registerPack<rigkit::rigPlotComponent>();
	packs->registerPack<rigkit::rigColorspace>();
	packs->registerPack<rigkit::rigCompositor>();
	packs->registerPack<rigkit::rigSvg>();
	packs->registerPack<rigkit::rigDxf>();
	packs->registerPack<rigkit::rigVectorEditor>();
	packs->registerPack<rigkit::rigImage>();
	packs->registerPack<rigkit::rigPlotter>();
	packs->registerPack<rigkit::rigImGui>();
	packs->registerPack<rigkit::rigVectorUi>();
	packs->initAll();
	packs->setupAll();

	m_mui = rigkit::rigImGui::mui(m_engine);
	m_plotter = packs->getPack<rigkit::rigPlotter>();
	m_vectorUi = packs->getPack<rigkit::rigVectorUi>();
	if (!m_plotter) {
		spdlog::error("dxf - missing rigPlotter");
		return;
	}

	if (m_mui) {
		if (!m_mui->loadWorkspace("Vector", false)) {
			spdlog::warn("dxf - Vector workspace missing; using session layout");
		}
	}

	auto& doc = m_plotter->doc();
	if (doc.docEntity() != entt::null) {
		doc.ecs().registry().emplace_or_replace<rigkit::ecs::CSpatialFrame>(
			doc.docEntity(), rigkit::ecs::CSpatialFrame::native2D("mm"));
	}
	auto& opts = doc.importOptions();
	opts.dxfOriginToPage = true;
	opts.dxfJoinConnected = true;
	opts.dxfPromoteFacetedCircles = true;
	opts.dxfPromoteFacetedArcs = true;
	opts.dxfImportText = true;
	opts.dxfImportDimensions = true;
	opts.dxfDimensionsOwnLayer = true;

	const std::string path = rigkit::appPaths::joinPath(rigkit::appPaths::getDataDir(), "demo.dxf");
	openDxf(path);
}
