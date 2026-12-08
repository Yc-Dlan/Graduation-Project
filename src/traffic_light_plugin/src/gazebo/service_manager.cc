#include "traffic_light_plugin/gazebo/service_manager.hh"
#include <ignition/common/Console.hh>
#include <ignition/msgs/stringmsg.pb.h>
#include <ignition/gazebo/components/Name.hh>
#include <ignition/gazebo/components/World.hh>

ServiceManager::ServiceManager(ignition::gazebo::EntityComponentManager& _ecm) {
  // Look for the World entity to build correct service URIs.
  auto worldEntity = _ecm.EntityByComponents(ignition::gazebo::components::World());

  if (worldEntity != ignition::gazebo::kNullEntity) {
    // Extract the world name (e.g., "default", "city_world").
    this->worldName = _ecm.Component<ignition::gazebo::components::Name>(worldEntity)->Data();

    // These services allow us to modify light and visual properties on the fly.
    this->lightService = "/world/" + worldName + "/light_config";
    this->visualService = "/world/" + worldName + "/visual_config";

    ignition::common::Console::log << "[ServiceManager] Initialized for world [" << worldName << "]"
                             << std::endl;
  } else {
    ignition::common::Console::err
      << "[ServiceManager] Failed to find World entity. Service calls will fail." << std::endl;
  }
}

bool ServiceManager::UpdateLightState(const ignition::msgs::Light& _msg) {
  ignition::msgs::Boolean response;
  bool result;

  // Use a synchronous Request to ensure the state is applied before continuing.
  // 'executed' means the transport worked; 'result' & 'response' mean Gazebo accepted the
  // command.
  bool executed =
    this->node.Request(this->lightService, _msg, this->timeoutMs, response, result);

  return executed && result && response.data();
}

bool ServiceManager::UpdateVisualState(const ignition::msgs::Visual& _msg) {
  ignition::msgs::Boolean response;
  bool result;

  // Same logic as UpdateLightState but targeting the visual/material properties.
  // This is what actually toggles the "emissive" glow in the 3D scene.
  bool executed =
    this->node.Request(this->visualService, _msg, this->timeoutMs, response, result);

  return executed && result && response.data();
}
ignition::transport::Node::Publisher ServiceManager::AdvertisePhase(const std::string& name) {
  return this->node.Advertise<ignition::msgs::StringMsg>(
    "/world/" + this->worldName + "/traffic_lights/" + name + "/phase");
}
