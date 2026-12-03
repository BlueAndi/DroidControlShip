# SensorFusion

SensorFusion estimates position and orientation using odometry and IMU measurements from the [RadonUlzer](https://github.com/BlueAndi/RadonUlzer) `SensorFusion` application. It processes the measurements with an extended Kalman filter and publishes the resulting position via MQTT.

PlatformIO environments: `SensorFusionTarget` and `SensorFusionSim`.

## Robot identification

The robot name must match the SpaceShipRadar ID used in the MQTT topic `ssr/<id>` (see requirement UI-104). SpaceShipRadar currently publishes with ID `0`, so configure the robot name as `0`.

## Context

![SensorFusion context](https://www.plantuml.com/plantuml/proxy?cache=no&src=https://raw.githubusercontent.com/BlueAndi/DroidControlShip/main/doc/applications/SensorFusion/Context.puml)

[PlantUML source](./Context.puml) | [Filter class diagram](../../architecture/uml/LogicalView/SensorFusion/SensorFusionClassDiagram.puml) | [Kalman model](../../architecture/uml/LogicalView/SensorFusion/SensorFusionKalmanModel.md)
