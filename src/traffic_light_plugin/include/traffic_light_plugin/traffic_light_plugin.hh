#ifndef TRAFFIC_LIGHT_PLUGIN_HH_
#define TRAFFIC_LIGHT_PLUGIN_HH_

#include <ignition/gazebo/EntityComponentManager.hh>
#include <ignition/gazebo/System.hh>
#include <memory>
#include <string>
#include <vector>

#include "traffic_light_plugin/core/traffic_light.hh"
#include "traffic_light_plugin/gazebo/scene_parser.hh"
#include "traffic_light_plugin/gazebo/service_manager.hh"

/**
 * @class TrafficLightPlugin
 * @brief Main entry point for the Gazebo Traffic Light System.
 *
 * This plugin orchestrates the lifecycle of multiple traffic light entities within a
 * Gazebo simulation. It serves as the "System Orchestrator," decoupling high-level
 * timing logic from the low-level Gazebo transport and ECS (Entity Component System).
 *
 * Architecture Flow:
 * - Configure: Prepares the communication bridge (ServiceManager).
 * - PreUpdate: Performs lazy initialization and world introspection (SceneParser).
 * - Update: Drives the state machine for all active traffic lights (TrafficLight).
 */
class IGNITION_GAZEBO_VISIBLE TrafficLightPlugin : public ignition::gazebo::System,
                                                   public ignition::gazebo::ISystemConfigure,
                                                   public ignition::gazebo::ISystemPreUpdate,
                                                   public ignition::gazebo::ISystemUpdate {
public:
  /**
   * @brief Default constructor.
   * Required by Gazebo's plugin registration system for dynamic instantiation.
   */
  TrafficLightPlugin() = default;

  /**
   * @brief Virtual destructor.
   * Ensures safe deallocation of the traffic light controllers and the service manager
   * when the plugin is unloaded from the simulation.
   */
  ~TrafficLightPlugin() override = default;

  /**
   * @brief Plugin setup and SDF parsing.
   * Called once when the plugin is loaded. It stores the SDF configuration and
   * initializes the ServiceManager to prepare the transport nodes for light/visual updates.
   *
   * @param _entity The entity the plugin is attached to (usually the World).
   * @param _sdf Pointer to the SDF element containing user-defined traffic light parameters.
   * @param _ecm Reference to the Entity Component Manager.
   * @param _eventMgr Reference to the simulation event manager.
   */
  void Configure(const ignition::gazebo::Entity& _entity,
    const std::shared_ptr<const sdf::Element>& _sdf, ignition::gazebo::EntityComponentManager& _ecm,
    ignition::gazebo::EventManager& _eventMgr) override;

  /**
   * @brief One-time world initialization.
   * Executed during the first simulation cycle. It performs "Lazy Initialization" to
   * ensure all entities are fully spawned in the ECM before attempting to bind
   * Light and Visual components.
   *
   * @param _info Simulation timing and state information.
   * @param _ecm Reference to the Entity Component Manager for entity discovery.
   */
  void PreUpdate(
    const ignition::gazebo::UpdateInfo& _info, ignition::gazebo::EntityComponentManager& _ecm) override;

  /**
   * @brief Main simulation loop.
   * Called on every simulation step. It iterates through all managed traffic lights,
   * checking timers and triggering state transitions (e.g., Green to Yellow) based
   * on the current simulation time.
   *
   * @param _info Provides the current `simTime` used for precise timing.
   * @param _ecm Reference to the ECM for potential real-time component queries.
   */
  void Update(
    const ignition::gazebo::UpdateInfo& _info, ignition::gazebo::EntityComponentManager& _ecm) override;

private:
  /**
   * @brief Stored SDF configuration.
   * Used during PreUpdate to guide the SceneParser in identifying which entities
   * to manage.
   */
  std::shared_ptr<const sdf::Element> sdf;

  /**
   * @brief Initialization state flag.
   * Prevents the SceneParser from running more than once during the lifecycle.
   */
  bool initialized = false;

  /**
   * @brief The communication bridge.
   * Shared among all Leds to centralize synchronous service calls to Gazebo.
   */
  std::shared_ptr<ServiceManager> serviceManager;

  /**
   * @brief Active Traffic Light controllers.
   * A collection of independent state machines, each managing its own sequence of LEDs.
   */
  std::vector<std::unique_ptr<TrafficLight>> tfs;
};

#endif // TRAFFIC_LIGHT_PLUGIN_HH_