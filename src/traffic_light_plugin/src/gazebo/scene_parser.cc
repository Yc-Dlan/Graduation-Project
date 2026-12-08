#include "traffic_light_plugin/gazebo/scene_parser.hh"

#include <ignition/common/Console.hh>
#include <ignition/gazebo/components/Light.hh>
#include <ignition/gazebo/components/Material.hh>
#include <ignition/gazebo/components/Name.hh>
#include <ignition/gazebo/components/ParentEntity.hh>
#include <ignition/gazebo/components/Visual.hh>

std::vector<std::unique_ptr<TrafficLight>> SceneParser::ExtractTrafficLights(
  std::shared_ptr<const sdf::Element> _sdf, ignition::gazebo::EntityComponentManager& _ecm,
  std::shared_ptr<ServiceManager> _serviceManager) {
  std::vector<std::unique_ptr<TrafficLight>> trafficLights;

  // Scan for all <traffic_light> tags defined inside the plugin's SDF block.
  sdf::ElementPtr cur = _sdf->GetFirstElement();
  while (cur) {
    if (cur->GetName() == "traffic_light") {
      try {
        // Each traffic light is treated as an independent unit.
        auto tl = ParseTrafficLight(cur, _ecm, _serviceManager);
        trafficLights.push_back(std::move(tl));
      } catch (const sdf::Exception& e) {
        // FAIL-FAST POLICY: If one traffic light is misconfigured, log the error and skip
        // it instead of crashing the entire simulation.
        ignition::common::Console::err
          << "[SceneParser] Skipping traffic light due to error: " << e.GetErrorStr()
          << std::endl;
      }
    }
    cur = cur->GetNextElement();
  }

  return trafficLights;
}

std::unique_ptr<TrafficLight> SceneParser::ParseTrafficLight(sdf::ElementPtr _sdf,
  ignition::gazebo::EntityComponentManager& _ecm, std::shared_ptr<ServiceManager> _serviceManager) {
  // The 'name' attribute in SDF must match a Model name in the Gazebo World.
  if (!_sdf->HasAttribute("name")) {
    throw sdf::Exception(__FILE__, __LINE__, "Traffic light missing 'name' attribute.");
  }

  std::string name = _sdf->Get<std::string>("name");

  // Look for the Entity ID in the ECM that corresponds to the given model name.
  ignition::gazebo::Entity modelEntity = _ecm.EntityByComponents(ignition::gazebo::components::Name(name));
  if (modelEntity == ignition::gazebo::kNullEntity) {
    throw sdf::Exception(__FILE__, __LINE__,
      "Model entity [" + name + "] not found. Ensure it exists in the world.");
  }

  auto trafficLight = std::make_unique<TrafficLight>(name, _serviceManager->AdvertisePhase(name));

  // Every child tag under <traffic_light> (e.g., <green>, <red>) is treated as an LED phase.
  sdf::ElementPtr ledSdf = _sdf->GetFirstElement();
  while (ledSdf) {
    try {
      auto led = ParseLed(ledSdf, name, modelEntity, _ecm, _serviceManager);
      trafficLight->AddLed(std::move(led));
    } catch (const sdf::Exception& e) {
      ignition::common::Console::err << "[SceneParser] Error in LED of [" << name
                               << "]: " << e.GetErrorStr() << std::endl;
    }
    ledSdf = ledSdf->GetNextElement();
  }

  // A traffic light without LEDs can't function; reject it here to avoid empty loops in
  // Update.
  if (trafficLight->GetLedCount() == 0) {
    throw sdf::Exception(__FILE__, __LINE__,
      "Traffic light [" + name + "] has no valid LEDs and will be ignored.");
  }

  return trafficLight;
}

std::unique_ptr<Led> SceneParser::ParseLed(sdf::ElementPtr _ledSdf,
  const std::string& _parentName, ignition::gazebo::Entity _parent,
  ignition::gazebo::EntityComponentManager& _ecm, std::shared_ptr<ServiceManager> _serviceManager) {
  // Following the pattern: alias -> alias_led (Link) -> light/visual (Components).
  std::string alias = _ledSdf->GetName();
  double durationNs = _ledSdf->Get<double>() * 1e9; // Convert seconds to nanoseconds.

  std::string linkName = alias + "_led";

  // Locate the Link entity under the Parent Model.
  ignition::gazebo::Entity linkEntity = _ecm.EntityByComponents(
    ignition::gazebo::components::Name(linkName), ignition::gazebo::components::ParentEntity(_parent));

  if (linkEntity == ignition::gazebo::kNullEntity) {
    throw sdf::Exception(__FILE__, __LINE__,
      "Link [" + linkName + "] not found under parent [" + _parentName + "].");
  }

  // Every LED must have a Light (for illumination) and a Visual (for the emissive glow).
  ignition::gazebo::Entity lightEntity = _ecm.EntityByComponents(
    ignition::gazebo::components::ParentEntity(linkEntity), ignition::gazebo::components::Name("light"));

  ignition::gazebo::Entity visualEntity = _ecm.EntityByComponents(
    ignition::gazebo::components::ParentEntity(linkEntity), ignition::gazebo::components::Name("visual"));

  if (lightEntity == ignition::gazebo::kNullEntity || visualEntity == ignition::gazebo::kNullEntity) {
    throw sdf::Exception(__FILE__, __LINE__,
      "LED [" + alias + "] must have both a Light and a Visual entity under its link.");
  }

  // Capture the "original" values from SDF to use them as the 'ON' state later.
  auto lightData = _ecm.Component<ignition::gazebo::components::Light>(lightEntity);
  auto materialData = _ecm.Component<ignition::gazebo::components::Material>(visualEntity);

  if (!lightData || !materialData) {
    throw sdf::Exception(
      __FILE__, __LINE__, "Failed to retrieve light or material components.");
  }

  // Populate the LedConfig with all data needed for the Update cycles.
  Led::LedConfig config;
  config.alias = std::move(alias);
  config.duration = std::chrono::nanoseconds(static_cast<int64_t>(durationNs));
  config.range = lightData->Data().AttenuationRange();
  config.emissive = materialData->Data().Emissive();

  // Map Light Protobuf.
  config.lightMsg = ignition::gazebo::convert<ignition::msgs::Light>(lightData->Data());
  config.lightMsg.set_id(lightEntity);

  // Map Visual Protobuf using Gazebo's helper to ensure color consistency.
  auto* matMsg = config.visualMsg.mutable_material();
  const sdf::Material& sdfMat = materialData->Data();

  ignition::msgs::Set(matMsg->mutable_ambient(), sdfMat.Ambient());
  ignition::msgs::Set(matMsg->mutable_diffuse(), sdfMat.Diffuse());
  ignition::msgs::Set(matMsg->mutable_specular(), sdfMat.Specular());
  ignition::msgs::Set(matMsg->mutable_emissive(), sdfMat.Emissive());
  config.visualMsg.set_id(visualEntity);

  // Dependency Injection: Pass the service manager to the new LED.
  return std::make_unique<Led>(std::move(config), _serviceManager);
}