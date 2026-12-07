# Wired Connection to Kachaka via DHCP Server <a id="wired-connection-via-dhcp"></a>

[English](setup_dhcp.md) | [日本語](setup_dhcp_ja.md)

## Setup Procedure <a id="setup-procedure"></a>

1. **Install `isc-dhcp-server`**<br>
    Run the following command to install `isc-dhcp-server`.
    ```bash
    sudo apt update && sudo apt -y install isc-dhcp-server
    ```

1. **Edit `/etc/dhcp/dhcpd.conf`**<br>
    Open `/etc/dhcp/dhcpd.conf` and append the following configuration to the end of the file.
    ```conf
    subnet 192.168.0.0 netmask 255.255.255.0 {
        range 192.168.0.100 192.168.0.200;
        option routers 192.168.0.1;
        option domain-name-servers 8.8.8.8, 8.8.4.4;
        option broadcast-address 192.168.0.255;
    }
    ```

1. **Connect Kachaka via Ethernet**<br>
    Connect your PC and Kachaka using an Ethernet cable.

1. **Identify the connected NIC**<br>
    Identify the name of the NIC (Network Interface Card) connected to Kachaka.
    ```bash
    ip a
    ```
    For example, if it is connected to `eth0`, assign the NIC name to the `NIC` variable.
    ```bash
    NIC=eth0
    ```
    Verify that the `NIC` variable is set properly.
    ```bash
    echo $NIC
    ```

1. **Create a NetworkManager connection profile**<br>
    Create a new connection profile for the wired connection to Kachaka.
    ```bash
    sudo nmcli connection add con-name kachaka ifname $NIC ipv4.method manual ipv4.addresses 192.168.0.1/24 type ethernet
    ```

1. **Create a dispatcher script**<br>
    Create `/etc/NetworkManager/dispatcher.d/99-kachaka.sh` with root privileges and add the following script.
    ```bash
    #!/bin/bash
    ACTION=$2

    if [ "$CONNECTION_ID" = "kachaka" ] && [ "$2" = "up" ]; then
        systemctl restart isc-dhcp-server.service
        if [ $? -ne 0 ]; then
            nmcli con up 'Wired connection 1'
        fi
    fi
    ```
    Set the appropriate ownership and permissions on the script.
    ```bash
    sudo chown root:root /etc/NetworkManager/dispatcher.d/99-kachaka.sh
    sudo chmod 755 /etc/NetworkManager/dispatcher.d/99-kachaka.sh
    ```

1. **Edit `/etc/default/isc-dhcp-server`**<br>
    Open `/etc/default/isc-dhcp-server` and add the NIC name to `INTERFACESv4=""`. The example below assumes the NIC is `eth0`.
    ```diff
    - INTERFACESv4=""
    + INTERFACESv4="eth0"
    ```

1. **Restart the `isc-dhcp-server` service**<br>
    Restart `isc-dhcp-server` with the following command.
    ```bash
    sudo systemctl restart isc-dhcp-server
    ```

1. **Obtain Kachaka's IP address**<br>
    Check the `isc-dhcp-server` service logs to find the IP address assigned to Kachaka.
    ```bash
    sudo systemctl status isc-dhcp-server
    ```
    If a log entry similar to the following appears, the wired IP assignment succeeded.
    ```text
    ...
    dhcpd[...]: DHCPACK on 192.168.0.100 to XX:XX:XX... (kachaka-...)
    ```
    Following this guide, Kachaka's IP address on initial connection will be `192.168.0.100`.
    Test connectivity to the assigned IP address using `ping`.
    ```bash
    ping 192.168.0.100
    ```
