#include "app.h"

#include "core/IMui.h"
#include "core/RigKitEngine.h"
#include "core/pack/MPack.h"
#include "core/util/AppPaths.h"
#include "packs/rigArtboards/src/rigArtboards.h"
#include "packs/rigColorspace/src/rigColorspace.h"
#include "packs/rigComponent/src/rigComponent.h"
#include "packs/rigCompositor/src/rigCompositor.h"
#include "packs/rigDxf/src/DxfLoader.h"
#include "packs/rigDxf/src/rigDxf.h"
#include "packs/rigImGui/src/ImGuiPanel.h"
#include "packs/rigImGui/src/Mui.h"
#include "packs/rigImGui/src/MWindow.h"
#include "packs/rigImGui/src/rigImGui.h"
#include "packs/rigImage/src/rigImage.h"
#include "packs/rigPlotComponent/src/CImportOptions.h"
#include "packs/rigPlotComponent/src/CPathEditSelection.h"
#include "packs/rigPlotComponent/src/ParsedPathDoc.h"
#include "packs/rigPlotComponent/src/rigPlotComponent.h"
#include "packs/rigPlotter/src/VectorDoc.h"
#include "packs/rigPlotter/src/rigPlotter.h"
#include "packs/rigProject/src/rigProject.h"
#include "packs/rigSvg/src/rigSvg.h"
#include "packs/rigSystems/src/rigSystems.h"
#include "packs/rigVectorEditor/src/rigVectorEditor.h"
#include "packs/rigVectorUi/src/VectorArtboardOverlay.h"
#include "packs/rigVectorUi/src/VectorDocumentCommands.h"
#include "packs/rigVectorUi/src/rigVectorUi.h"
#include "imgui.h"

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

class DxfControlWindow : public rigkit::ImGuiPanel {
  public:
	explicit DxfControlWindow(DxfHeroApp* app)
		: ImGuiPanel("DXF", ImGuiWindowFlags_NoCollapse), m_app(app) {}

	void setPlotter(const std::shared_ptr<rigkit::rigPlotter>& plotter) { m_plotter = plotter; }

  protected:
	void renderContents() override {
		if (!m_app || !m_plotter) {
			return;
		}
		auto& doc = m_plotter->doc();
		const std::string name = sourceFileName(doc);
		ImGui::TextWrapped("%s", name.empty() ? "(no file)" : name.c_str());
		ImGui::TextDisabled("%.1f x %.1f   %d layers", doc.page().width, doc.page().height,
							(int)doc.layerEntities().size());

		auto& opts = doc.importOptions();
		ImGui::Separator();
		ImGui::TextUnformatted("Import prep");
		ImGui::Checkbox("Join connected", &opts.dxfJoinConnected);
		ImGui::Checkbox("Promote circles", &opts.dxfPromoteFacetedCircles);
		ImGui::Checkbox("Promote arcs", &opts.dxfPromoteFacetedArcs);
		ImGui::Checkbox("Mirror Y on import", &opts.dxfFlipY);
		if (ImGui::Button("Join + Promote", ImVec2(-1, 0))) {
			m_app->joinAndPromote();
		}
		if (ImGui::IsItemHovered()) {
			ImGui::SetTooltip(
				"Reload the document source DXF, stitch LINE chains, then recover faceted\n"
				"circles/arcs in one pass. Replaces the artboard paths.");
		}
		const int circles = m_app->lastCirclesPromoted();
		const int arcs = m_app->lastArcsPromoted();
		if (circles > 0 || arcs > 0) {
			ImGui::TextDisabled("%d circles, %d arcs promoted", circles, arcs);
		}

		ImGui::Separator();
		ImGui::TextUnformatted("Edit");
		ImGui::TextDisabled("V = object select   A = direct select (points)");
		ImGui::TextDisabled("Scroll = zoom   MMB = pan");
		if (ImGui::Button("Direct Select (A)", ImVec2(-1, 0))) {
			doc.pathEdit().tool = rigkit::ecs::PathEditTool::DirectSelect;
		}
		if (ImGui::Button("Object Select (V)", ImVec2(-1, 0))) {
			doc.pathEdit().tool = rigkit::ecs::PathEditTool::ObjectSelect;
		}

		ImGui::Separator();
		if (ImGui::Button("Fit View", ImVec2(-1, 0))) {
			doc.bumpViewEpoch();
		}
	}

	DxfHeroApp* m_app = nullptr;
	std::shared_ptr<rigkit::rigPlotter> m_plotter;
};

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
	if (m_vectorUi) {
		if (auto* board = m_vectorUi->artboard()) {
			board->setVisible(true);
			board->requestDockInCentral();
			board->requestFit();
		}
	}
	if (auto* ui = m_engine ? m_engine->getUiManager() : nullptr) {
		ui->noteRecentFile(path);
	}
	spdlog::info("dxf - imported {} layers={}", sourceFileName(doc), doc.layerEntities().size());
}

void DxfHeroApp::joinAndPromote() {
	if (!m_plotter) {
		return;
	}
	auto& plot = m_plotter->doc();
	const std::string& sourcePath = plot.meta().sourcePath;
	if (sourcePath.empty()) {
		spdlog::warn("dxf - Join + Promote needs a document with a source DXF path");
		return;
	}
	const auto& opts = plot.importOptions();

	rigkit::dxf::Document typed;
	if (!rigkit::dxf::loadFile(sourcePath, typed) || typed.empty()) {
		spdlog::error("dxf - reload failed {}", sourcePath);
		return;
	}
	rigkit::dxf::ImportFilter filter;
	filter.text = opts.dxfImportText;
	filter.dimensions = opts.dxfImportDimensions;
	filter.dimensionsOwnLayer = opts.dxfDimensionsOwnLayer;
	rigkit::dxf::applyImportFilter(typed, filter);

	if (opts.dxfFlipY) {
		rigkit::dxf::flipY(typed);
	}
	rigkit::dxf::CurvePromotionSettings settings;
	settings.promoteFacetedCircles = opts.dxfPromoteFacetedCircles;
	settings.promoteFacetedArcs = opts.dxfPromoteFacetedArcs;
	const auto result = rigkit::dxf::joinAndPromoteCurves(typed, settings, 0.02f,
														  opts.dxfJoinConnected);
	m_lastCirclesPromoted = result.circlesPromoted;
	m_lastArcsPromoted = result.arcsPromoted;
	if (opts.dxfOriginToPage) {
		rigkit::dxf::originToPage(typed);
	}

	rigkit::plot::ParsedPathDoc parsed;
	rigkit::dxf::flattenToParsed(typed, parsed, plot.flattenTolMm());
	if (parsed.layers.empty()) {
		spdlog::error("dxf - Join + Promote produced empty paths");
		return;
	}
	plot.meta().sourcePath = sourcePath;
	plot.commitParsed(parsed, true);
	plot.pathEdit().tool = rigkit::ecs::PathEditTool::DirectSelect;
	plot.bumpViewEpoch();
	if (m_vectorUi) {
		if (auto* board = m_vectorUi->artboard()) {
			board->requestFit();
		}
	}
	spdlog::info("dxf - join+promote circles={} arcs={} examined={} source={}",
				 result.circlesPromoted, result.arcsPromoted, result.entitiesExamined,
				 sourceFileName(plot));
}

void DxfHeroApp::setup() {
	spdlog::info("dxf - VectorDoc artboard (join+promote, path handles)");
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
	packs->registerPack<rigkit::rigArtboards>();
	packs->registerPack<rigkit::rigImage>();
	packs->registerPack<rigkit::rigPlotter>();
	packs->registerPack<rigkit::rigImGui>();
	packs->registerPack<rigkit::rigVectorUi>();
	packs->initAll();
	packs->setupAll();

	m_mui = m_engine ? rigkit::authorMui(*m_engine) : nullptr;
	m_plotter = packs->getPack<rigkit::rigPlotter>();
	m_vectorUi = packs->getPack<rigkit::rigVectorUi>();
	if (!m_plotter) {
		spdlog::error("dxf - missing rigPlotter");
		return;
	}

	// Document###vector.artboard lives on the Vector workspace dock - without
	// this the artboard may never own the center and nothing is drawn.
	if (m_mui) {
		if (!m_mui->loadWorkspace("Vector", false)) {
			spdlog::warn("dxf - Vector workspace missing; using session layout");
		}
	}
	if (m_vectorUi) {
		if (auto* board = m_vectorUi->artboard()) {
			board->setVisible(true);
			board->requestDockInCentral();
			board->requestFit();
		}
	}

	auto& doc = m_plotter->doc();
	auto& opts = doc.importOptions();
	opts.svgFlipY = false;
	opts.dxfFlipY = true;
	opts.dxfOriginToPage = true;
	opts.dxfJoinConnected = true;
	opts.dxfPromoteFacetedCircles = true;
	opts.dxfPromoteFacetedArcs = true;
	opts.dxfImportText = true;
	opts.dxfImportDimensions = true;
	opts.dxfDimensionsOwnLayer = true;

	if (auto* ui = m_engine->getUiManager()) {
		ui->setRecentFileOpenHandler([this](const std::string& path) { openDxf(path); });

		auto* mui = dynamic_cast<rigkit::Mui*>(ui);
		if (auto* wm = mui ? mui->getWindowManager() : nullptr) {
			auto panel = wm->createWindow<DxfControlWindow>(this);
			panel->setPlotter(m_plotter);
			wm->showWindow("DXF");
			wm->showWindow("Document###vector.artboard");
		}
	}

	const std::string path = AppPaths::joinPath(AppPaths::getDataDir(), "demo.dxf");
	openDxf(path);
}
