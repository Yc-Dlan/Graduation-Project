#ifndef SERVICE_MANAGER_HH_
#define SERVICE_MANAGER_HH_

#include <ignition/msgs/boolean.pb.h>
#include <ignition/msgs/light.pb.h>
#include <ignition/msgs/visual.pb.h>
#include <ignition/gazebo/EntityComponentManager.hh>
#include <ignition/transport/Node.hh>

/**
 * @class ServiceManager
 * @brief The Communication Bridge.
 *
 * This class abstracts the complexity of Gazebo's transport layer (gz-transport).
 * It centralizes all service-based interactions, allowing the plugin to modify
 * simulation entities without dealing with low-level protobuf headers or
 * manual service path construction.
 */
class ServiceManager {
public:
  /**
   * @brief Dependency injection constructor.
   * Performs Dynamic Discovery by locating the World entity to extract the
   * simulation name and build valid service URIs.
   *
   * @param _ecm Reference to the ECM used to resolve the current world's name.
   */
  explicit ServiceManager(ignition::gazebo::EntityComponentManager& _ecm);

  ignition::transport::Node::Publisher AdvertisePhase(const std::string& name);

  /**
   * @brief Virtual destructor for safe cleanup of transport resources.
   */
  virtual ~ServiceManager() = default;

  /**
   * @brief Synchronous Light Update.
   * Dispatches a state change to the /world/{name}/light_config service.
   *
   * @param _msg Protobuf message with the new light parameters (range, intensity).
   * @return True if the simulator successfully applied the change.
   */
  bool UpdateLightState(const ignition::msgs::Light& _msg);

  /**
   * @brief Synchronous Visual Update.
   * Dispatches appearance changes to the /world/{name}/visual_config service.
   * Useful for toggling emissive colors or transparency.
   *
   * @param _msg Protobuf message with the target visual/material properties.
   * @return True if the rendering engine acknowledged the update.
   */
  bool UpdateVisualState(const ignition::msgs::Visual& _msg);

private:
  /**
   * @brief Dedicated gz-transport node for service discovery and requests.
   */
  ignition::transport::Node node;
  std::string worldName;

  /**
   * @brief Resolved URI for the physical light configuration service.
   */
  std::string lightService;

  /**
   * @brief Resolved URI for the visual/material properties service.
   */
  std::string visualService;

  /**
   * @brief Request timeout.
   * Prevents the simulation logic from hanging if a service call takes too long.
   */
  const unsigned int timeoutMs{500};
};

#endif // SERVICE_MANAGER_HH_