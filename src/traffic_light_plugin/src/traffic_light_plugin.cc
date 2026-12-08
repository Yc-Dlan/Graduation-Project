#include "traffic_light_plugin/traffic_light_plugin.hh"

#include <ignition/common/Console.hh>
#include <ignition/plugin/Register.hh>

#include "traffic_light_plugin/gazebo/scene_parser.hh"

void TrafficLightPlugin::Configure(const ignition::gazebo::Entity& _entity,
  const std::shared_ptr<const sdf::Element>& _sdf, ignition::gazebo::EntityComponentManager& _ecm,
  ignition::gazebo::EventManager&) {
  // Save the sdf for a lazy initialization and init the service manager
  this->sdf = _sdf;
  this->serviceManager = std::make_shared<ServiceManager>(_ecm);

  ignition::common::Console::log << "[TrafficLightPlugin] Configured. Service bridge is ready."
                           << std::endl;
}

void TrafficLightPlugin::PreUpdate(
  const ignition::gazebo::UpdateInfo& _info, ignition::gazebo::EntityComponentManager& _ecm) {
  // Can't parse in 'Configure' because world entities aren't always "alive" in the ECM yet.
  if (!this->initialized) {
    this->initialized = true;

    if (!this->sdf) {
      ignition::common::Console::err << "[TrafficLightPlugin] Error: SDF element is null."
                               << std::endl;
      return;
    }

    // The SceneParser handles the heavy lifting of mapping SDF names to Gazebo entities.
    this->tfs = SceneParser::ExtractTrafficLights(this->sdf, _ecm, this->serviceManager);

    ignition::common::Console::log << "[TrafficLightPlugin] Introspection complete. Managing ["
                             << this->tfs.size() << "] traffic lights." << std::endl;
  }
}

void TrafficLightPlugin::Update(
  const ignition::gazebo::UpdateInfo& _info, ignition::gazebo::EntityComponentManager& /*_ecm*/) {
  if (_info.paused) { return; }

  // Delegate the light-switching logic to each managed instance.
  for (auto& tf : this->tfs) {
    if (tf) { tf->Update(_info); }
  }
}

// Register the plugin so Gazebo can actually load it.
IGNITION_ADD_PLUGIN(TrafficLightPlugin, ignition::gazebo::System, TrafficLightPlugin::ISystemConfigure,
  TrafficLightPlugin::ISystemPreUpdate, TrafficLightPlugin::ISystemUpdate)

IGNITION_ADD_PLUGIN_ALIAS(TrafficLightPlugin, "TrafficLightPlugin")