* What the project is
* Folder map (pi_runtime/firmware/tools/tests)
* How to run on the Pi for now
Note that systemd deploy lives under deploy/systemd

## Project Description
Github repo containing code for the Condorcam Tower.

## Repo Structure
Pico firmware:&ensp;`~\firmware\pico\`

Pi runtime scripts:&ensp;`~\pi_runtime\`

Pi deployment scripts:&ensp;`~\deploy\`

Test scripts (developer tools):&ensp;`~\tests\scripts\`

Updater and log downloader scripts (developer tools):&ensp;`~\tools\updater\`

Python libraries required for operation:&ensp;`~\requirements.txt`

## Setup Instructions
See /deploy/PI-SETUP.md for setup instructions.

## Updating Process (Windows)
1. Press `Windows + R`, then enter `ncpa.cpl`. This will open the network connections panel.
2. Identify the network adapter that is connected to the internet. Right-click this adapter and select `Properties`.
3. In the window that pops up, navigate to the `Sharing` tab. Use the dropdown to select the adapter that is connected to the system, and check the box above. (If no dropdown, might be that there is only one other adapter to use. Can proceed.)

    <img src="images/Network-Sharing.png" width=400>

4. Open a command prompt/powershell window. Enter `ping raspberrypi.local` to ensure the Raspberry Pi is accessible (i.e. returning pings).
5. Enter `ssh pi@raspberrypi.local` to connect to the Pi. Password is `admin`.
    - If this is the first time connecting to the Pi from this computer, it will ask you to confirm the connection. Enter `yes`.
6. Enter `cd condorcam-tower`.
7. Enter `git pull` to grab the latest version.
8. Reboot the system to restart the script, or enter the command `sudo systemctl restart condorcam.service` to restart the script without rebooting.

## Operation Guide
### RC Controller Config

| Channel | Functionality | Notes |
| ------- | ------------- | ----- |
| Steering | Controls sled | Input deadzone of 30% |
| Throttle | Controls tower | Input deadzone of 30% |
| Channel 3 | Indicates if control is active. | When not active, neither tower nor sled can be controlled. |
| Channel 4 | Determines which direction the sled will move given an input. | The middle position kills motion. |
| Channel 5 | Determines the max travel speed of the sled. | Full CCW is 0% speed, full CW is 100% speed. |
| Channel 6 | Determines the max travel speed of the tower. | Full CCW is 0% speed, full CW is 100% speed. |

### Inititialization Process
On boot after the Channel 3 button is activated, the tower will begin it's initialization process:

1. 1 second pause for safety.
2. Verifies zero-button functionality by moving slightly up then down twice.
3. Max position is determined by a steady raise to max height.
4. Slowly moves back down to the bottom.

### Tips for best operation
* When a throttle input is not provided, the tower will enter position-hold mode. It determines a steady hold value based on encoder velocity readings, only updates that speed every 1.5 seconds as necessary. On bootup, it is recommended to move the tower to a middle-ish position, then slowly bump up and down every 2-3 seconds to ensure the tower's hold value is set appropriately for the installed payload.
* Operational characteristics can be easily modified in the `Constants` class in \pi_runtime\Tower_Class.py (lines 14-27). Please use caution if updating these values.