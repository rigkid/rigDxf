#pragma once

/**
 * @file
 * @brief Register DXF import/export on PlotFormatRegistry for a live MEcs.
 */

namespace rigkit {

class MEcs;

namespace dxf {

/** @brief Register .dxf codecs on plot::formatRegistry(@p ecs). */
void registerPlotFormats(MEcs& ecs);

} // namespace dxf
} // namespace rigkit
