## How to Setup the Pi (New Unit)
1. Connect the microSD to your computer and open the [Raspberry Pi Imager](https://www.raspberrypi.com/software/) software.
2. Select the following options:
    
    | Option   | Selection |
    | ------   | --------- |
    | Device   | Raspberry Pi 4 |
    | OS       | Raspberry Pi OS Lite (64-bit) <br> *Under Raspberry Pi OS (other)* |
    | Storage  | <*Your Device*> |
    | Hostname | raspberrypi |
    | Username | pi |
    | Password | *Anything, but remember it since it'll be used during setup* |
    | Wi-Fi    | **Skip** |
    | Remote Access | Enable SSH, Use password authentication |
    | Raspberry Pi Connect | **No** |

    Select "Write" when done customizing and wait for image to finish writing.
3. Connect microSD to Pi and power on. Connect unit to your PC via Ethernet. <br>
*Follow steps 1-5 in the main README.md for instructions on connecting to the unit via SSH* <br><br>
NOTE: If this is a new unit, there might be ssh key conflicts with "raspberrypi.local". Run the following command in Powershell to remove old keys: <br>
    > ssh-keygen -R raspberrypi.local

4. Configure Pi for temporary network connectivity:
    ```
    sudo ip addr add 192.168.137.2/24 dev eth0
    sudo ip route replace default via 192.168.137.1 dev eth0
    echo "nameserver 8.8.8.8" | sudo tee /etc/resolv.conf > /dev/null
    ```

    <br> Verify internet connectivity:
    ```
    ping -c 4 192.168.137.1
    ping -c 4 8.8.8.8
    ping -c 4 github.com
    ```

    If data is returned, you're good to go. If having issues, reboot Pi after connecting it (and your PC) to your router.

5. Update and Install Repo:
    <br> *NOTE: Password for sudo commands is what was set during Step 2*
    ```
    sudo apt update
    sudo apt install -y git
    cd ~
    git clone https://github.com/peytonearly/condorcam-tower.git
    cd condorcam-tower
    ```

6. Run configuration scripts:
    ```
    chmod +x deploy/*.sh
    ./deploy/configure_network.sh
    ```

    *Verify network settings:*

        ip -4 addr show dev eth0
        ip route get 8.8.8.8
        ping -c 4 github.com

    ```
    ./deploy/bootstrap_pi.sh
    sudo ./deploy/install_service.sh --enable-pigpiod
    ```

7. First run setup:

    Kill power to the Pi and set up inside the full system. Once all connections are made and tower is safe to operate, power on and connect your PC to the Pi.

    SSH into the Pi and verify internet connectivity (`ping github.com`). Then enable the tower script with:

    > sudo systemctl enable --now condorcam.service

    Verify service operation:
    ```
    systemctl status pigpiod.service --no-pager
    systemctl status condorcam.service --no-pager
    ```

The system is now set up to start at power-on.