# KUKA External Control SDK

This repository provides the SDK used for KUKA external control on iiQKA.OS2. It is consumed by the ROS 2 drivers and other tooling.

The official SDK provides RSI and mxAutomation. The [community EKI SDK](https://github.com/kroshu/kuka-external-control-sdk/tree/master/kuka_external_control_sdk_iiqka2_eki_rsi) is maintained separately and builds against the installed official SDK.

For mxAutomation, `OnConnected` is delivered only after the ROS runtime major version
has been verified. A version mismatch is reported through `OnError` and does not
produce a connection event.

Each mxAutomation hardware interface must reserve a distinct process-local axis-group
slot (1-5) for its lifetime, including across client recreation. SDK callers can pass
a shared `mxa::AxisGroupReservation` in `Configuration::mxa_axis_group`; otherwise
the default is slot 1. A client attaches to its reservation during `Setup()`; only
one client can be attached at a time. Set `Configuration::mxa_client_send_port` to select the
local mxAutomation send port; it defaults to 1335. The controller's mxAutomation
subscriber port remains fixed at 1336 in the SDK.
Constructing an `mxAWrapper` or `Client` with an axis-group ID outside 1-5
throws `std::out_of_range`.

GitHub CI | SonarCloud
------------ | --------------
[![Build Status](https://github.com/kuka-ros/kuka_external_control_sdk/actions/workflows/industrial_ci.yml/badge.svg)](https://github.com/kuka-ros/kuka_external_control_sdk/actions/workflows/industrial_ci.yml) | [![Quality gate status](https://sonarcloud.io/api/project_badges/measure?project=kuka-ros_kuka_external_control_sdk&metric=alert_status&token=541838268065ace6b784e876d345f7cbbefa5f9a)](https://sonarcloud.io/summary/new_code?id=kuka-ros_kuka_external_control_sdk)


This guide will help you understand how to use the SDK to control your robot externally. You'll find information on the SDK's structure and setup instructions for iiQKA.OS2.

## Controller Setup

Refer to the following document for setting up the controller:

- [External Control Setup for iiQKA.OS2](kuka_external_control_sdk_common/doc/iiqka_os2_setup.md)

## Overview

To use the SDK effectively, it's important to understand its structure. The core component is the `Robot` class and its `IRobot` interface, which represent the external control service running on the robot controller.

The `IRobot` interface abstracts OS-specific operations from the user to enhance modularity. It enables external control in a standardized and flexible manner.

### IRobot Interface Methods

The methods of the IRobot class provide the general interface:

- `Setup()`: Sets up the network connection with the robot controller.
- `StartControlling(ControlMode control_mode)`: Starts the external control session on the controller.
- `StartMonitoring()`: **Not supported on iiQKA.OS2.**
- `CreateMonitoringSubscription(std::function<void(BaseMotionState&)> callback)`: **Not supported on iiQKA.OS2.**
- `CancelMonitoringSubscription()`: **Not supported on iiQKA.OS2.**
- `HasMonitoringSubscription()`: **Not supported on iiQKA.OS2.**
- `StopControlling()`: Stops the external control session on the controller. The stop signal must be sent in response to a motion state; the function also waits for a new request if none is currently active.
- `StopMonitoring()`: **Not supported on iiQKA.OS2.**
- `SendControlSignal()`: Sends the control signal to the controller.
- `ReceiveMotionState(std::chrono::milliseconds timeout)`: Attempts to receive the current motion state of the robot within the provided timeout.
- `GetControlSignal()`: Returns the most recent control signal, which the user can fill with the desired data.
- `GetLastMotionState()`: Returns the most recent motion state of the control flow.
- `SwitchControlMode(ControlMode control_mode)`: Supported when using the mxA wrapper; not supported by the RSI-only interface.
- `RegisterEventHandler(std::unique_ptr<EventHandler>&& event_handler)`: Supported when using the mxA wrapper; not supported by the RSI-only interface.

### SDK Usage

In this section, we'll describe a general use case for controlling, using a sequence diagram to illustrate the process.

#### Control Example

![control_example](kuka_external_control_sdk_common/doc/diagrams/ControlExample.png)

To begin, call `Setup` on the specific instance of the `IRobot` interface. This will initialize the necessary variables and communication channels. If successful, you can start external control.

After issuing a successful `StartControlling` call, the control cycle begins. In each iteration, the robot controller sends the current motion state of the robot, which the client receives using the `ReceiveMotionState` function. The client must then send the next calculated control signal using the `SendControlSignal` function within the defined cycle time.

Instead of manually creating the control signal objects, retrieve the stored instances using the `GetLastMotionState` and `GetControlSignal` methods.

From the user's perspective, the `MotionState` is a read-only object filled when the packet containing its binary representation is received and decoded. It provides getters for the positions, torques, and velocities of individual joints.

The `ControlSignal` is the opposite: it's a write-only object that the user must fill with the desired goal positions, torques, joint impedance attributes, etc., in each tick. If the `ControlSignal` is not modified but sent out using the `SendControlSignal` call, the internal control signal will contain the previous values.

**Note**: In the received motion states, the torque values have the opposite sign of what the client is expected to send out during torque control. To move a joint in the positive direction, a positive torque is needed, but the motion state will contain a negative measured torque due to internal conventions.

Since real-time communication follows a request-reply pattern, the `StopControlling` method must be sent as a reply to a received request; otherwise, an error is returned. Depending on network quality, this operation may need to be retried due to potential packet losses.

### OS-Specific Implementations

To learn more about the SDK implementation for iiQKA.OS2, refer to:

- [iiQKA.OS2 Implementation](kuka_external_control_sdk_common/doc/iiqka_os2_implementation.md)
