# Traffic Light Plugin for Gazebo Sim

## Overview
This plugin provides a robust **sequential timing controller** for orchestrating traffic light systems within **Gazebo Ignition 6 (Fortress)** and **ROS 2 Humble**.

It is designed to be lightweight and highly adaptable, allowing for complex, automated timing sequences with minimal configuration. While built for Fortress, it can function in newer Gazebo versions with minimal to no modifications.

---

## Quick Start

### 1. Installation
Clone the repository into your workspace (either a dedicated simulation workspace or a standard ROS 2 workspace):

```bash
cd ~/your_ws/src
git clone https://github.com/GGSVic/traffic_light_plugin.git
```
---
### 2. Build and Source

Compile the package using colcon:

```bash 
cd ~/your_ws
colcon build --packages-select traffic_light_plugin
source install/setup.bash
```

`Note`: Thanks to the inclusion of environment hooks, the plugin paths are automatically exported. There is no need to manually set up environment variables; simply sourcing the workspace is enough for Gazebo to recognize the plugin.

---
### 3. Run Generic Test

To verify the installation, launch the included test world:

```bash 
ign gazebo src/traffic_light_plugin/examples/worlds/test_world.sdf
```

Expected Result:
A functioning traffic light simulation cycling through the configured states.

---
## How to Use

Detailed technical documentation regarding the SDF structure is embedded within:

`examples/models/simple_traffic_light/model.sdf`

Below is a deeper explanation of the implementation logic.

---


### 1. Defining the Model Structure

A **Traffic Light entity** is essentially a container for LED links. Although typically defined as a Model, the plugin supports **recursive parsing**, allowing nested links within complex hierarchies.

#### Requirements

- `Unique Naming`: Every traffic light model must have a unique `name`. The **Entity Component Manager (ECM)** uses this name to resolve and initialize the light regardless of its depth.

- `LED Pattern`: Each state (color/phase) must be defined as a <link> following the naming convention {color/alias}_led. For example, a standard configuration would use `red_led`, `yellow_led`, and `green_led`. 

- `Internal Components`: Each LED link must include a `<light>` element named exactly `light` and a `<visual>` element named exactly `visual`. 

---

### 2. Plugin Configuration

Declare the plugin inside your `.world` file.

`Note`: The execution order is strictly determined by the XML declaration order.

```xml
<plugin filename="traffic_light_plugin" name="TrafficLightPlugin">
  <traffic_light name="my_unique_tl_name">
    <red>10.0</red>      <!-- Duration in seconds -->
    <green>7.0</green>
    <yellow>3.0</yellow>
  </traffic_light>
</plugin>
```

--- 
### 3. Key Rules for Success

- `Matching Names`: The alias in the plugin must match the link prefix:  `<red>` → `red_led`

- `Validation`: Initialization will fail for a traffic light entity if it is misconfigured or a LED link is missing. 

- `Sequential Logic`: You can define an unlimited number of states; the plugin acts as a sequential timing controller that functions similarly to a linked LED strip. It cycles through the defined phases in a continuous linear loop, executing each state in the exact order they are declared in the XML configuration.

---


