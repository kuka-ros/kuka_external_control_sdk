# External Control Setup for iiQKA.OS2

This document describes setup for the **Robot Sensor Interface** (RSI) and the optional **mxAutomation** (mxA) wrapper on a controller running iiQKA.OS2.
For the community-maintained **Ethernet KRL Interface** (EKI) wrapper, see the [EKI setup guide](https://github.com/kroshu/kuka-external-control-sdk/blob/master/kuka_external_control_sdk_iiqka2_eki_rsi/doc/iiqka_os2_eki_setup.md).

## Prerequisites

Before configuring the system, ensure you have the following:

- Access to a computer with **iiQWorks.Sim** installed.
- The **Robot Sensor Interface** option package installed in the same project.
- The **mxAutomation** option package installed in the project if using the mxA wrapper.

## Networking Steps

During configuration and setup, connect your computer with iiQWorks.Sim installed to the controller using an Ethernet cable. To enable communication between the two systems, set the IP addresses of the relevant interfaces (KLI on the robot controller and the Ethernet interface on the computer) to be on the same subnet.

Update the IP address in the [`rsi_ethernet.xml`](../../kuka_external_control_sdk_iiqka2/krc_setup/iiqka_os2/Config/RobotSensorInterface/default_joint_position/rsi_ethernet.xml) file with the IP address assigned to the external control computer. This informs the controller where to send data packets during each RSI cycle.

### Example network configuration

- Windows computer with iiQWorks.Sim: `172.32.1.30/24`
- Robot controller KLI: `172.32.1.10/24`
- Control PC: `172.32.1.20/24`

## Steps within iiQWorks.Sim

There are several KUKA-specific files located in the [`krc_setup/iiqka_os2`](../../kuka_external_control_sdk_iiqka2/krc_setup/iiqka_os2) directory that need to be imported into the iiQWorks.Sim project

### RSI setup

1. Import the [`Program/RSI/`](../../kuka_external_control_sdk_iiqka2/krc_setup/iiqka_os2/Program/RSI/) folder to the `KRC/R1/Program` folder (in the **Program** tab in iiQWorks.Sim)
2. Import the [`rsi_joint_pos.rsix`](../../kuka_external_control_sdk_iiqka2/krc_setup/iiqka_os2/Config/RobotSensorInterface/default_joint_position/rsi_joint_pos.rsix) file under the **Context** field in the **Home** page **Devices** tab under **Option packages > iiQKA.RobotSensorInterface**
3. Import the [`rsi_ethernet.xml`](../../kuka_external_control_sdk_iiqka2/krc_setup/iiqka_os2/Config/RobotSensorInterface/default_joint_position/rsi_ethernet.xml) file under **Ethernet configurations** field in the **Home** page **Devices** tab under **Option packages > iiQKA.RobotSensorInterface**

For a more complex control scenario, including external axes or I/O, the context and Ethernet configuration files must be modified for the specific use case.

### mxA server setup

1. Perform steps of RSI setup
2. Install the mxA option package and select *Protocol: Established*, *Device: UDP* in the *General Settings* of the option package
3. Click *Use default I/O mapping*
4. Perform the manual file manipulation described by [`mxA_TechFunction.add`](../../kuka_external_control_sdk_iiqka2/krc_setup/iiqka_os2/TP/mxA%20file%20manipulations/mxA_TechFunction.add) to extend the mxA TechFunction with user defined methods that enable starting the RSI program

Once you have completed these steps, deploy the project onto the controller. After deployment, connect the KRC to the machine you wish to control it with.

## Steps on the SmartHMI

To use external control with the mxA wrapper, change the operation mode to `EXT` on the SmartHMI. For plain RSI, all other operation modes are working.
