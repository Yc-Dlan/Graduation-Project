#include "traffic_light_plugin/core/traffic_light.hh"
#include <ignition/msgs/stringmsg.pb.h>

TrafficLight::TrafficLight(const std::string& _name,
  ignition::transport::Node::Publisher _phasePublisher) :
  name(_name), phasePublisher(std::move(_phasePublisher)) {}

void TrafficLight::AddLed(std::unique_ptr<Led> _led) {
  // Ownership is transferred here. The order of calls to AddLed
  // defines the physical sequence of the semaphore.
  this->leds.push_back(std::move(_led));
}

void TrafficLight::Update(const ignition::gazebo::UpdateInfo& _info) {
  // Skip processing if the simulation is paused to ensure timing consistency. If no LEDs were
  // parsed, exit to avoid errors.

  if (_info.paused || this->leds.empty()) { return; }

  const bool first = !this->initialized;
  const bool reset = !first && _info.simTime < this->lastUpdate;
  this->lastUpdate = _info.simTime;
  const bool advanced = this->leds[this->currentIdx]->HasElapsed(_info);
  if (first || reset || advanced) {
    if (!first) {
      this->leds[this->currentIdx]->Dim();
    }
    if (reset) {
      this->currentIdx = 0;
    } else if (advanced) {
      this->currentIdx = (this->currentIdx + 1) % this->leds.size();
    }
    this->leds[this->currentIdx]->Flash(_info);
    this->initialized = true;
  }

  if (first || reset || advanced ||
      _info.simTime - this->lastPublication >= std::chrono::milliseconds(500)) {
    ignition::msgs::StringMsg phase;
    phase.set_data(this->leds[this->currentIdx]->GetAlias());
    this->phasePublisher.Publish(phase);
    this->lastPublication = _info.simTime;
  }
}

std::string TrafficLight::GetName() const {
  return this->name;
}

size_t TrafficLight::GetLedCount() const {
  return this->leds.size();
}