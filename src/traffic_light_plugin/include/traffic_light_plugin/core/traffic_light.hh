#ifndef TRAFFIC_LIGHT_HH
#define TRAFFIC_LIGHT_HH

#include "traffic_light_plugin/core/led.hh"
#include <memory>
#include <string>
#include <vector>

/**
 * @class TrafficLight
 * @brief The Sequence Controller.
 *
 * This class acts as a circular state machine that groups and manages a set
 * of LEDs as a single logical unit. It coordinates the transitions between
 * phases (e.g., Green -> Yellow -> Red) based on simulation time.
 */
class TrafficLight {
public:
  /**
   * @brief Minimalist constructor.
   * @param _name Unique identifier for the traffic light entity, mapped
   *              directly from the SDF name attribute.
   * @param _phasePublisher Gazebo Transport publisher for the active LED.
   */
  TrafficLight(const std::string& _name,
    ignition::transport::Node::Publisher _phasePublisher);

  /**
   * @brief Sequence Registration.
   * Adds a pre-constructed LED to the internal sequence. The order of
   * addition in the SDF determines the execution sequence.
   *
   * @param _led Unique pointer to the LED object (ownership transfer).
   */
  void AddLed(std::unique_ptr<Led> _led);

  /**
   * @brief State Machine Update.
   * Monitores the active LED. When its duration expires, it coordinates
   * the dimming of the current phase and the activation of the next one.
   *
   * @param _info Provides the current 'simTime' for transition checks.
   */
  void Update(const ignition::gazebo::UpdateInfo& _info);

  /**
   * @brief Returns the name of the traffic light unit.
   */
  std::string GetName() const;

  /**
   * @brief Returns the number of LEDs managed by this unit.
   * Used for integrity checks during parsing.
   */
  size_t GetLedCount() const;

private:
  /// @brief Unique identifier for logging and debugging.
  std::string name;
  ignition::transport::Node::Publisher phasePublisher;
  std::chrono::steady_clock::duration lastPublication{};
  std::chrono::steady_clock::duration lastUpdate{};

  /// @brief Circular queue of LED phases.
  std::vector<std::unique_ptr<Led>> leds;

  /**
   * @brief State machine tracking.
   * Uses modular arithmetic to ensure a continuous circular flow.
   */
  size_t currentIdx{0};

  /// @brief Ensures the first LED starts 'Flashing' on the first update cycle.
  bool initialized{false};
};

#endif // TRAFFIC_LIGHT_HH