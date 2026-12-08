#ifndef LED_HH
#define LED_HH

#include "traffic_light_plugin/gazebo/service_manager.hh"

#include <chrono>
#include <ignition/math/Color.hh>
#include <ignition/msgs/light.pb.h>
#include <ignition/msgs/visual.pb.h>
#include <memory>
#include <string>

/**
 * @class Led
 * @brief The Final Operational Unit.
 *
 * This class manages the internal clock and the physical state of a single LED
 * component (e.g., the "Red" light). It handles the transition between "Dim"
 * and "Flash" states by communicating with Gazebo services.
 */
class Led {
public:
  /**
   * @struct LedConfig
   * @brief Initial parameters captured during World Introspection.
   *
   * This DTO (Data Transfer Object) allows the SceneParser to package all
   * hardware-specific data (IDs, original colors, ranges) and move it into
   * the Led object without the Led needing to know about SDF parsing.
   */
  struct LedConfig {
    std::string alias;
    std::chrono::nanoseconds duration;
    double range;
    ignition::math::Color emissive;
    ignition::msgs::Light lightMsg;
    ignition::msgs::Visual visualMsg;
  };

public:
  /**
   * @brief Constructor.
   * @param _config Configuration moved from the parser.
   * @param _serviceManager Shared bridge to dispatch state updates.
   */
  Led(LedConfig&& _config, std::shared_ptr<ServiceManager> _serviceManager);

  /**
   * @brief Activation Logic (Flash).
   * Sets the 'isOn' flag and captures the current 'simTime' to start the timer.
   * It restores the original light range and emissive color.
   *
   * @param _info Provides the current simulation timestamp.
   */
  void Flash(const ignition::gazebo::UpdateInfo& _info);

  /**
   * @brief Deactivation Logic (Dim).
   * Resets the LED state. It sets the light range to 0 and the emissive
   * color to black, effectively turning off the visual presence.
   */
  void Dim();

  /**
   * @brief Simulation-Synchronized Timing.
   * Compares the current 'simTime' against the recorded 'startTime'.
   *
   * @param _info Current simulation state.
   * @return True if the configured duration has elapsed in simulation time.
   */
  bool HasElapsed(const ignition::gazebo::UpdateInfo& _info) const;

  /**
   * @brief Returns the alias (e.g., "green").
   */
  std::string GetAlias() const;

  /**
   * @brief Returns the current toggle state.
   */
  bool IsOn() const;

private:
  /**
   * @brief Internal hardware sync.
   * Packages the current logical state into Protobuf messages and dispatches
   * them via the ServiceManager.
   */
  void Update();

  /// @brief Shared access to the service bridge.
  std::shared_ptr<ServiceManager> serviceManager;

  // Metadata and Timing
  std::string alias;
  std::chrono::nanoseconds duration;
  std::chrono::nanoseconds startTime{std::chrono::nanoseconds::zero()};
  bool isOn{false};

  /**
   * @brief Cached "ON" properties.
   * Useful to toggle back to the exact intensity and color
   * defined in the original model.
   */
  double range;
  ignition::math::Color emissive;

  // Pre-allocated Protobuf messages to avoid runtime allocations
  ignition::msgs::Light lightMsg;
  ignition::msgs::Visual visualMsg;
};

#endif // LED_HH