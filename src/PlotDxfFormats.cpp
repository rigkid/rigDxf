#include "PlotDxfFormats.h"

#include "DxfLoader.h"
#include "PlotFormatRegistry.h"
#include "ecs/MEcs.h"

#include <algorithm>
#include <spdlog/spdlog.h>

namespace rigkit {
namespace dxf {

void registerPlotFormats(MEcs& ecs) {
	plot::PlotFormatCodec codec;
	codec.label = "DXF";
	codec.extensions = {".dxf"};
	codec.importFn = [](const std::string& path, const plot::FormatImportContext& ctx,
						plot::ParsedPathDoc& out) -> plot::FormatImportResult {
		Document doc;
		if (!loadFile(path, doc)) {
			spdlog::error("[rigDxf] DXF import failed '{}'", path);
			return {};
		}
		for (const auto& line : doc.errors) {
			spdlog::warn("[rigDxf] DXF '{}': {}", path, line);
		}
		ImportFilter filter;
		filter.text = ctx.options.dxfImportText;
		filter.dimensions = ctx.options.dxfImportDimensions;
		filter.dimensionsOwnLayer = ctx.options.dxfDimensionsOwnLayer;
		applyImportFilter(doc, filter);
		if (!ctx.spatialFrame.screenYUp()) {
			flipY(doc);
		}
		{
			CurvePromotionSettings settings;
			settings.promoteFacetedCircles = ctx.options.dxfPromoteFacetedCircles;
			settings.promoteFacetedArcs = ctx.options.dxfPromoteFacetedArcs;
			const auto promoted =
				joinAndPromoteCurves(doc, settings, 0.02f, ctx.options.dxfJoinConnected);
			if (promoted.circlesPromoted > 0 || promoted.arcsPromoted > 0) {
				spdlog::info("[rigDxf] DXF join+promote circles={} arcs={}",
							 promoted.circlesPromoted, promoted.arcsPromoted);
			}
		}
		if (ctx.options.dxfOriginToPage) {
			originToPage(doc);
		}
		flattenToParsed(doc, out, ctx.flattenTolMm);
		if (out.layers.empty()) {
			spdlog::error("[rigDxf] DXF import failed '{}'", path);
			return {};
		}
		plot::FormatImportResult result;
		result.ok = true;
		result.clearExisting = ctx.options.clearExisting(ctx.options.dxfPlaceMode);
		return result;
	};
	codec.exportFn = [](const std::string& path, const plot::ParsedPathDoc& parsed,
						const plot::FormatExportContext& ctx) -> bool {
		Document doc = documentFromParsed(parsed);
		const auto& opts = ctx.options;
		SaveSettings saveOpts;
		saveOpts.version =
			opts.dxfExportVersion == 0 ? DxfAcadVersion::R12 : DxfAcadVersion::R2000;
		saveOpts.exportSplinesAsSplines = opts.dxfExportSplinesAsSplines;
		saveOpts.exportCurvesAsPolylines = opts.dxfExportCurvesAsPolylines;
		saveOpts.mergeEndpoints = opts.dxfExportMergeEndpoints;
		saveOpts.mergeTolMm = std::max(1e-4f, opts.dxfExportMergeTolMm);
		saveOpts.exportHiddenLayers = opts.dxfExportHiddenLayers;
		saveOpts.scale = opts.dxfExportScale > 1e-5f ? opts.dxfExportScale : 1.f;
		saveOpts.promoteFacetedCircles = opts.dxfExportPromoteCircles;
		saveOpts.promoteFacetedArcs = opts.dxfExportPromoteArcs;
		saveOpts.mirrorY = !ctx.spatialFrame.screenYUp();
		if (!save(doc, path, saveOpts)) {
			spdlog::error("[rigDxf] DXF export failed '{}'", path);
			return false;
		}
		spdlog::info("[rigDxf] exported DXF '{}' (v={} curves={} splines={})", path,
					 opts.dxfExportVersion == 0 ? "R12" : "R2000",
					 saveOpts.exportCurvesAsPolylines ? "polylines" : "native",
					 saveOpts.exportSplinesAsSplines ? "spline" : "polyline");
		return true;
	};
	plot::formatRegistry(ecs).registerFormat(std::move(codec));
}

} // namespace dxf
} // namespace rigkit
