#ifndef SCENE_PARSER_HH
#define SCENE_PARSER_HH

#include "traffic_light_plugin/core/led.hh"
#include "traffic_light_plugin/core/traffic_light.hh"
#include "traffic_light_plugin/gazebo/service_manager.hh"

#include <ignition/gazebo/EntityComponentManager.hh>
#include <memory>
#include <sdf/sdf.hh>
#include <string>
#include <vector>

/**
 * @class SceneParser
 * @brief The Entity Factory.
 *
 * A static utility class designed to transform SDF XML configurations into
 * functional objects. It handles the heavy lifting of World Introspection
 * by mapping string names to actual Gazebo entities.
 */
class SceneParser {
public:
  /**
   * @brief Main entry point for scene construction.
   * Scans the plugin's SDF for <traffic_light> tags and builds the controller
   * hierarchy.
   *
   * @param _sdf Root SDF element of the plugin.
   * @param _ecm Reference to Gazebo's ECM to resolve entity IDs.
   * @param _serviceManager Shared bridge to be injected into every created LED.
   * @return A collection of ready-to-use TrafficLight controllers.
   */
  static std::vector<std::unique_ptr<TrafficLight>> ExtractTrafficLights(
    std::shared_ptr<const sdf::Element> _sdf, ignition::gazebo::EntityComponentManager& _ecm,
    std::shared_ptr<ServiceManager> _serviceManager);

private:
  /**
   * @brief Single Traffic Light Factory.
   * Creates a specific TrafficLight instance. If a mandatory component is
   * missing, it triggers a "fail-fast" skip to keep the rest of the simulation stable.
   *
   * @param _sdf The SDF element for a specific semaphore unit.
   * @param _ecm Reference to the ECM for world cross-referencing.
   * @param _serviceManager Bridge to be passed down to child LEDs.
   */
  static std::unique_ptr<TrafficLight> ParseTrafficLight(sdf::ElementPtr _sdf,
    ignition::gazebo::EntityComponentManager& _ecm, std::shared_ptr<ServiceManager> _serviceManager);

  /**
   * @brief LED Unit Factory.
   * Resolves the actual IDs for light and visual components. This is where
   * Dependency Injection happens, linking the LED to the simulation's transport layer.
   *
   * @param _ledSdf SDF element defining duration and alias.
   * @param _parentName Name of the parent model for path resolution.
   * @param _parent The Gazebo Entity ID of the parent model.
   * @param _ecm Reference to the ECM.
   * @param _serviceManager The shared communication bridge.
   */
  static std::unique_ptr<Led> ParseLed(sdf::ElementPtr _ledSdf, const std::string& _parentName,
    ignition::gazebo::Entity _parent, ignition::gazebo::EntityComponentManager& _ecm,
    std::shared_ptr<ServiceManager> _serviceManager);

  /// @brief Static-only utility; constructor is deleted to prevent instantiation.
  SceneParser() = delete;
};

#endif // SCENE_PARSER_HH