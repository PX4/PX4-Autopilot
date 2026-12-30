# Gazebo Plugins

Gazebo plugins extend the simulator with additional functionality.
They can be attached to different entity types and allow you to add new sensors, modify world physics, or interact with the simulation environment.

Gazebo comes with a number of plugins, which it calls [systems](https://gazebosim.org/api/sim/8/namespacegz_1_1sim_1_1systems.html).
PX4 loads some of them by default, such as physics and the IMU (see [server.config](https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/simulation/gz_bridge/server.config)), and some vehicle models add others.
PX4 also provides its own plugins, which are listed below.

## Plugin Types

A plugin is attached to a world, a model, or a sensor.
Choose the type by what the plugin works on.
The plugins listed for each type are provided by PX4.

::: info
Gazebo also supports plugins for [actors](https://gazebosim.org/docs/harmonic/actors/) (animated models).
PX4 doesn't provide any actor plugins.
:::

### World

Use a world plugin for behaviour that applies to the whole simulation, or to all vehicles in it.

- [GstCameraSystem](https://github.com/PX4/PX4-Autopilot/tree/main/src/modules/simulation/gz_plugins/gstreamer): Streams camera feeds via UDP (RTP/H.264) or RTMP with optional NVIDIA CUDA hardware acceleration.
- [BuoyancySystemPlugin](https://github.com/PX4/PX4-Autopilot/tree/main/src/modules/simulation/gz_plugins/buoyancy): Applies buoyancy to all links that have collision shapes.
  Not enabled by default.

### Model

Use a model plugin for behaviour that belongs to a model, such as moving its joints, applying forces to its links, or calculating a value from its motion.
Any model can use these plugins, but each model that needs one must add it.

- [AirSpeedPlugin](https://github.com/PX4/PX4-Autopilot/tree/main/src/modules/simulation/gz_plugins/airspeed): Simulates an airspeed sensor that includes the effect of wind, which Gazebo's own airspeed sensor ignores.
  Used by the [Advanced Plane](../sim_gazebo_gz/vehicles.md#advanced-plane).
- [GenericMotorModelPlugin](https://github.com/PX4/PX4-Autopilot/tree/main/src/modules/simulation/gz_plugins/generic_motor): Applies thrust from spinning propellers.
- [MotorFailurePlugin](https://github.com/PX4/PX4-Autopilot/tree/main/src/modules/simulation/gz_plugins/motor_failure): Simulates motor failures on multirotor vehicles.
- [MovingPlatformController](https://github.com/PX4/PX4-Autopilot/tree/main/src/modules/simulation/gz_plugins/moving_platform_controller): Controls moving platforms (ships, trucks, etc.) for takeoff and landing scenarios.
  Includes configurable velocity, heading, and random fluctuations.
- [SpacecraftThrusterModelPlugin](https://github.com/PX4/PX4-Autopilot/tree/main/src/modules/simulation/gz_plugins/spacecraft_thruster): Applies thrust from spacecraft thrusters.

### Sensor

Use a sensor plugin to process the output of one Gazebo sensor, such as a camera.

- [OpticalFlowSystem](https://github.com/PX4/PX4-Autopilot/tree/main/src/modules/simulation/gz_plugins/optical_flow): Simulates an [optical flow](../sensor/optical_flow.md) sensor using images from a downward facing camera (see [Sensor Plugins](#sensor-plugins)). <Badge type="tip" text="main (PX4 v2.0)" />

## Enabling a Plugin

### World Plugins

Add world plugins to the [server.config](https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/simulation/gz_bridge/server.config) file:

```xml
<server_config>
  <plugins>
    <!-- Core Gazebo systems -->
    <plugin entity_name="*" entity_type="world" filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>

    <!-- Custom PX4 plugins -->
    <plugin entity_name="*" entity_type="world" filename="libGstCameraSystem.so" name="custom::GstCameraSystem"/>
  </plugins>
</server_config>
```

The plugin is then loaded in every world, except those that define their own plugins, such as `underwater`.
For those worlds, add the plugin to the `<world>` element of the world's SDF file instead.

### Model Plugins

Add model plugins inside the `<model>` element of the model's `model.sdf` (don't add them to the `server.config`).
For where to find this file, see [Adding a Model](../sim_gazebo_gz/index.md#adding-a-model).

For example, the [advanced_plane](https://github.com/PX4/PX4-gazebo-models/blob/main/models/advanced_plane/model.sdf) model adds the airspeed plugin like this:

```xml
<model name="advanced_plane">
  ...
  <plugin filename="libAirSpeedPlugin.so" name="px4::AirSpeed">
    <link_name>base_link</link_name>
  </plugin>
</model>
```

A separate instance of the plugin runs for each model that adds it, using the settings inside that model's `<plugin>` element.
Here, `link_name` is the link that airspeed is measured for.

### Sensor Plugins

Add sensor plugins inside the `<sensor>` element in the `model.sdf` (don't add them to the `server.config`).
A separate instance of the plugin runs for each sensor that it is added to.

For example, the [optical_flow](https://github.com/PX4/PX4-gazebo-models/blob/main/models/optical_flow/model.sdf) model adds the optical flow plugin to its camera like this:

```xml
<link name="flow_link">
  ...
  <sensor name="flow_camera" type="camera">
    <pose>0 0 0 0 1.5707 0</pose>
    <camera>
      <horizontal_fov>0.733038</horizontal_fov>
      <image>
        <width>100</width>
        <height>100</height>
      </image>
      ...
    </camera>
    <always_on>1</always_on>
    <update_rate>50</update_rate>
    <plugin filename="OpticalFlowSystem" name="custom::OpticalFlowSystem"/>
  </sensor>
</link>
```

::: tip
The `optical_flow` model is provided by PX4, so you don't need to add this plugin yourself unless you define your own camera.
:::

#### Add Optical Flow to a Vehicle

PX4 provides sensors such as optical flow as separate models, so that the same sensor can be used on any vehicle.
The `optical_flow` model contains the sensor's body, its downward facing camera, and the plugin.

To add it to a vehicle, include the model in the vehicle's `model.sdf`, and join it to the vehicle with a fixed joint.
For example, [x500_flow](https://github.com/PX4/PX4-gazebo-models/blob/main/models/x500_flow/model.sdf) adds it to the `x500` model like this:

```xml
<include merge='true'>
  <uri>model://optical_flow</uri>
  <pose relative_to="base_link">0.03 0 -0.1 0 0 0</pose>
</include>
<joint name="optical_flow_joint" type="fixed">
  <parent>base_link</parent>
  <child>flow_link</child>
</joint>
```

`merge='true'` makes the sensor's links part of the vehicle model, which PX4 needs in order to find the sensor.

The vehicle also needs a downward facing [distance sensor](../sensor/rangefinders.md), and the ground in the world must have a visible texture.

If you define your own camera instead of including the model:

- Use the same link and sensor names, because PX4 only receives optical flow from `flow_camera` on `flow_link`.
- Include the `<pose>`, which points the camera down.
  Without it the camera faces forward.

::: info
PX4 only supports one optical flow sensor per vehicle in Gazebo, and it must face down.
You can add the plugin to other cameras, such as a forward facing one, but PX4 won't receive their data.
[Multiple optical flow sensors](../sensor/optical_flow.md#multiple-flow-sensors) can't be simulated in Gazebo.
:::

### Standalone Mode

In [standalone mode](../sim_gazebo_gz/index.md#standalone-mode), Gazebo doesn't know where the PX4 plugins are.
Set the path in the terminal before you start `simulation-gazebo`:

```sh
export GZ_SIM_SYSTEM_PLUGIN_PATH=/path/to/PX4-Autopilot/build/px4_sitl_default/src/modules/simulation/gz_plugins
```

World plugins must also be added to `~/.simulation-gazebo/server.config`, which is used instead of the PX4 `server.config`.

## Creating Custom Plugins

To create a plugin:

1. [**Copy the Template plugin**](https://github.com/PX4/PX4-Autopilot/tree/main/src/modules/simulation/gz_plugins/template_plugin).

   Follow its [README](https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/simulation/gz_plugins/template_plugin/README.md) to rename it and add it to the build.

2. **Name the plugin**.

   Put your class in the `custom` namespace, and register it as `custom::YourPluginName` (see the last line of the [example](#example-plugin-structure)).
   This is the `name` to use in the `<plugin>` element when you enable the plugin.
   The `filename` is the project name in the plugin's `CMakeLists.txt`.

3. **Choose when your code runs**.

   Gazebo calls your plugin through interfaces, which each add one method, such as `PreUpdate()`.
   Implement the interfaces for the [methods](#plugin-methods) that you need, and list them in `GZ_ADD_PLUGIN`.
   The template implements `ISystemPreUpdate` and `ISystemPostUpdate`.

4. [**Enable your Plugin**](#enabling-a-plugin).
5. **Connect it to PX4**.

   PX4 only receives the Gazebo topics that it subscribes to.
   If your plugin simulates a new type of sensor, subscribe to its topic in [GZBridge.cpp](https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/simulation/gz_bridge/GZBridge.cpp) and publish the data to uORB.

### Example Plugin Structure

```cpp
class YourCustomSystem :
    public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate,
    public gz::sim::ISystemPostUpdate
{
public:
    void Configure(const gz::sim::Entity &_entity,
                   const std::shared_ptr<const sdf::Element> &_sdf,
                   gz::sim::EntityComponentManager &_ecm,
                   gz::sim::EventManager &_eventMgr) final;
    void PreUpdate(const gz::sim::UpdateInfo &_info,
                   gz::sim::EntityComponentManager &_ecm) final;
    void PostUpdate(const gz::sim::UpdateInfo &_info,
                    const gz::sim::EntityComponentManager &_ecm) final;
};

// Plugin registration
GZ_ADD_PLUGIN(YourCustomSystem, gz::sim::System,
              YourCustomSystem::ISystemConfigure,
              YourCustomSystem::ISystemPreUpdate,
              YourCustomSystem::ISystemPostUpdate)
GZ_ADD_PLUGIN_ALIAS(YourCustomSystem, "custom::YourCustomSystem")
```

### Plugin Methods

Plugins of every type are written in the same way.
Gazebo calls these methods, if the plugin implements their interface (see the [Gazebo documentation](https://gazebosim.org/api/sim/8/createsystemplugins.html) for the full list):

| Method         | Interface           | When it is called                     | Use it to                                                 |
| -------------- | ------------------- | ------------------------------------- | --------------------------------------------------------- |
| `Configure()`  | `ISystemConfigure`  | Once, when the plugin is loaded       | Read settings from the SDF and from the attached `entity` |
| `PreUpdate()`  | `ISystemPreUpdate`  | Every simulation step, before physics | Change the simulation, such as by applying forces         |
| `PostUpdate()` | `ISystemPostUpdate` | Every simulation step, after physics  | Read the results (it can't change the simulation)         |

The `entity` passed to `Configure()` is the world, model, or sensor that the plugin is attached to.
For example, a plugin attached to a camera can read the camera's settings from its `gz::sim::components::Camera` component.

::: warning
For model and sensor plugins, `Configure()` is called before the model is added to the world.
Topic names that include the world name are incomplete at that point, so set up those topics the first time `PreUpdate()` is called.
See `OpticalFlowSystem::PreUpdate()` in [OpticalFlowSystem.cpp](https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/simulation/gz_plugins/optical_flow/OpticalFlowSystem.cpp) for an example.
:::

## Resources

- **PX4 Plugins**: [Repository source code](https://github.com/PX4/PX4-Autopilot/tree/main/src/modules/simulation/gz_plugins)
- **Official Gazebo Documentation**: [System Plugins Guide](https://gazebosim.org/api/sim/8/createsystemplugins.html)
- **Server Configuration**: [Configuration Reference](https://gazebosim.org/api/sim/8/server_config.html)
- **PX4 Gazebo-classic Plugins**: [PX4 Gazebo Classic Plugins](https://github.com/PX4/PX4-SITL_gazebo-classic/tree/main/src)

::: info
Plugins for modern Gazebo are still evolving. The plugin system differs from Gazebo Classic.
:::
