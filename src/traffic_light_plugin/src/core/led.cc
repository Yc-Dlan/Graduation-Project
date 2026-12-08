
#include "traffic_light_plugin/core/led.hh"

Led::Led(LedConfig&& _config, std::shared_ptr<ServiceManager> _serviceManager) :
  serviceManager(std::move(_serviceManager)), alias(std::move(_config.alias)),
  duration(_config.duration), range(_config.range), emissive(_config.emissive),
  lightMsg(std::move(_config.lightMsg)), visualMsg(std::move(_config.visualMsg)) {
  // Disable "visualizeVisual" in the light header. This prevents Gazebo from rendering the
  // light's wireframe (gizmo) in the scene, keeping the simulation clean.

  auto aux = this->lightMsg.mutable_header()->add_data();
  aux->set_key("visualizeVisual");
  aux->add_value("0");

  // Ensure led starts in a known state.
  this->Dim();
}

void Led::Flash(const ignition::gazebo::UpdateInfo& _info) {
  // Only trigger this once per phase change. It restores the original range and color values
  // that the SceneParser captured from the world.

  if (!this->isOn) {
    this->isOn = true;
    this->startTime = _info.simTime;

    // Restore physical range.
    this->lightMsg.set_range(this->range);

    // Restore visual emissive glow.
    auto* material = this->visualMsg.mutable_material();
    material->mutable_emissive()->set_r(this->emissive.R());
    material->mutable_emissive()->set_g(this->emissive.G());
    material->mutable_emissive()->set_b(this->emissive.B());
    material->mutable_emissive()->set_a(this->emissive.A());

    this->Update();
  }
}

void Led::Dim() {
  // Set the range to 0 and the emissive color to black. This is efficient as it avoids
  // expensive entity creation/destruction during runtime.

  this->isOn = false;
  this->startTime = std::chrono::nanoseconds::zero();

  // Kill the light range.
  this->lightMsg.set_range(0.0);

  // Set emissive to black.
  auto* material = this->visualMsg.mutable_material();
  material->mutable_emissive()->set_r(0.0);
  material->mutable_emissive()->set_g(0.0);
  material->mutable_emissive()->set_b(0.0);
  material->mutable_emissive()->set_a(1.0);

  this->Update();
}

bool Led::HasElapsed(const ignition::gazebo::UpdateInfo& _info) const {
  // Calculate the delta using Gazebo's simTime. This ensures the traffic light sequence slows
  // down or pauses exactly like the physics.

  if (!this->isOn) { return false; }

  return (_info.simTime - this->startTime) >= this->duration;
}

std::string Led::GetAlias() const {
  return this->alias;
}

bool Led::IsOn() const {
  return this->isOn;
}

void Led::Update() {
  // Dispatch both Light and Visual messages. The ServiceManager handles the actual
  // gz-transport calls to the world services.

  if (this->serviceManager) {
    this->serviceManager->UpdateLightState(this->lightMsg);
    this->serviceManager->UpdateVisualState(this->visualMsg);
  }
}