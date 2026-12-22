# Gazebo Plugins

Gazebo plugins extend the simulator with custom functionality not provided by default. They can be attached to different entity types and allow you to add new sensors, modify world physics, or interact with the simulation environment.

## Plugin Types

Plugins can be attached to these entity types:

- **World** - Global simulation behavior
- **Model** - Specific model functionality
- **Sensor** - Custom sensor implementations
- **Actor** - Dynamic entity behavior

## Supported Plugins

PX4 currently supports these plugins:

- [OpticalFlowSystem](https://github.com/PX4/PX4-Autopilot/tree/main/src/modules/simulation/gz_plugins/optical_flow): Provides an optical flow sensor, calculated from the images of a downward facing camera.
  This is a sensor plugin: it is attached to the camera in the vehicle model (see [Sensor Plugins](#sensor-plugins)).
- [GstCameraSystem](https://github.com/PX4/PX4-Autopilot/tree/main/src/modules/simulation/gz_plugins/gstreamer): Streams camera feeds via UDP (RTP/H.264) or RTMP with optional NVIDIA CUDA hardware acceleration.
- [MovingPlatformController](https://github.com/PX4/PX4-Autopilot/tree/main/src/modules/simulation/gz_plugins/moving_platform_controller): Controls moving platforms (ships, trucks, etc.) for takeoff and landing scenarios.
  Includes configurable velocity, heading, and random fluctuations.

## Plugin Registration

World plugins must be registered in the [server.config](https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/simulation/gz_bridge/server.config) file to be available in your world:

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

## Creating Custom Plugins

When developing new plugins:

1. **Follow the plugin architecture** - Implement desired interfaces.

   You can start by copying the [Template plugin](https://github.com/PX4/PX4-Autopilot/tree/main/src/modules/simulation/gz_plugins/template_plugin) which is a simple example that only implements `ISystemPreUpdate` and `ISystemPostUpdate`.
   The interfaces are specified in the official [Gazebo documentation](https://gazebosim.org/api/sim/9/createsystemplugins.html).

2. **Enable your plugin** - Add world plugins to the [server.config](https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/simulation/gz_bridge/server.config), and model and sensor plugins to the vehicle model (see [Enabling a Plugin](#enabling-a-plugin)).
3. **Use the custom namespace** - Follow the pattern `custom::YourPluginName`.

### Example Plugin Structure

```cpp
class YourCustomSystem :
    public gz::sim::System,
    public gz::sim::ISystemPreUpdate,
    public gz::sim::ISystemPostUpdate
{
public:
    void PreUpdate(const gz::sim::UpdateInfo &_info,
                   gz::sim::EntityComponentManager &_ecm) final;
    void PostUpdate(const gz::sim::UpdateInfo &_info,
                    const gz::sim::EntityComponentManager &_ecm) final;
};

// Plugin registration
GZ_ADD_PLUGIN(YourCustomSystem, gz::sim::System,
              YourCustomSystem::ISystemPreUpdate,
              YourCustomSystem::ISystemPostUpdate)
GZ_ADD_PLUGIN_ALIAS(YourCustomSystem, "custom::YourCustomSystem")
```

## Enabling a Plugin

### World Plugins

For world plugins all you need to do is [register the plugin](#plugin-registration) (add it to the `server.config`).
It will then be available to all worlds and vehicles.

### Model Plugins

A model plugin only runs for the vehicles that use it.
Add it inside the `<model>` element of the vehicle's `model.sdf`, and don't add it to the `server.config`.

### Sensor Plugins

A sensor plugin runs once for each sensor it is attached to.
Add it inside the `<sensor>` element, and don't add it to the `server.config`.
For example, this adds optical flow to a camera:

```xml
<sensor name="flow_camera" type="camera">
  <camera>
    <horizontal_fov>0.733038</horizontal_fov>
    <image>
      <width>100</width>
      <height>100</height>
    </image>
  </camera>
  <always_on>1</always_on>
  <update_rate>50</update_rate>
  <plugin filename="OpticalFlowSystem" name="custom::OpticalFlowSystem"/>
</sensor>
```

The plugin implements `ISystemConfigure`, where the `entity` argument is the sensor.
Its settings can be read from the entity component manager, such as `gz::sim::components::Camera` for a camera.

::: warning
The model is not attached to the world yet when `Configure()` is called, so scoped names and topics are incomplete.
Set up topics in the first `PreUpdate()` instead.
:::

See the [OpticalFlowSystem](https://github.com/PX4/PX4-Autopilot/tree/main/src/modules/simulation/gz_plugins/optical_flow) source code and the [optical_flow model](https://github.com/PX4/PX4-gazebo-models/tree/main/models/optical_flow) for a complete example.

## Resources

- **PX4 Plugins**: [Repository source code](https://github.com/PX4/PX4-Autopilot/tree/main/src/modules/simulation/gz_plugins)
- **Official Gazebo Documentation**: [System Plugins Guide](https://gazebosim.org/api/sim/9/createsystemplugins.html)
- **Server Configuration**: [Configuration Reference](https://gazebosim.org/api/sim/9/server_config.html)
- **PX4 Gazebo-classic Plugins**: [PX4 Gazebo Classic Plugins](https://github.com/PX4/PX4-SITL_gazebo-classic/tree/main/src)

::: info
Plugins for modern Gazebo are still evolving. The plugin system differs from Gazebo Classic.
:::
