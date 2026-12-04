#pragma once
#include <memory>
#include <string>

#include "core/U_core.h"

namespace rigkit {
class IMui;
class rigPlotter;
class rigVectorUi;
} // namespace rigkit

class DxfHeroApp : public rigkit::IApp {
  public:
	DxfHeroApp() {
		window().width = 1100;
		window().height = 700;
		window().title = "rigDxf - DXF artboard";
	}
	void setup() override;
	void update(float) override {}
	void draw() override {}

	void openDxf(const std::string& path);
	/** @brief Reload VectorDoc sourcePath with join + promote, then commit. */
	void joinAndPromote();

	int lastCirclesPromoted() const { return m_lastCirclesPromoted; }
	int lastArcsPromoted() const { return m_lastArcsPromoted; }

  private:
	rigkit::IMui* m_mui = nullptr;
	std::shared_ptr<rigkit::rigPlotter> m_plotter;
	std::shared_ptr<rigkit::rigVectorUi> m_vectorUi;
	int m_lastCirclesPromoted = 0;
	int m_lastArcsPromoted = 0;
};
