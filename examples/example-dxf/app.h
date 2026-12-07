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
	DxfHeroApp() = default;
	void setup() override;
	void update(float) override {}
	void draw() override {}

	void openDxf(const std::string& path);

  private:
	rigkit::IMui* m_mui = nullptr;
	std::shared_ptr<rigkit::rigPlotter> m_plotter;
	std::shared_ptr<rigkit::rigVectorUi> m_vectorUi;
};
