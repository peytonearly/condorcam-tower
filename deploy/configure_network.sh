#!/usr/bin/env bash
set -euo pipefail

# CondorCam Tower: persistent IPv4 configuration (NetworkManager).
INTERFACE=eth0
PRIMARY_IP=10.0.0.220/24
SECONDARY_IP=192.168.137.2/24
GATEWAY=192.168.137.1
DNS=8.8.8.8
ROUTE_METRIC=600

if [[ $# -gt 0 ]]; then
    echo "Usage: $0 (interactive; saves configuration; optionally activates it)"
    exit 1
fi
command -v nmcli >/dev/null || { echo "ERROR: nmcli not found."; exit 1; }
ip link show "$INTERFACE" >/dev/null || exit 1

# Use UUID so duplicate profile names cannot select the wrong connection.
UUID="$(nmcli -g GENERAL.CON-UUID device show "$INTERFACE")"
if [[ -z "$UUID" || "$UUID" == '--' ]]; then
    echo "ERROR: No activate Ethernet profile. Connect Ethernet and activate its profile first."
    exit 1
fi

# Replace the managed IPv4 address/route lists, not append to them.
# Explicit preferred source ensures Windows ICS sees the ICS subnet address.
echo "Updating Ethernet profile $UUID"
echo "Addresses: $PRIMARY_IP, $SECONDARY_IP; ICS gateway: $GATEWAY"
sudo nmcli connection modify uuid "$UUID" \
    ipv4.method manual \
    ipv4.addresses "$PRIMARY_IP,$SECONDARY_IP" \
    ipv4.gateway '' \
    ipv4.routes "0.0.0.0/0 $GATEWAY $ROUTE_METRIC src=${SECONDARY_IP%/*}" \
    ipv4.dns "$DNS" \
    ipv4.never-default no \
    ipv4.route-metric "$ROUTE_METRIC" \
    connection.autoconnect yes

echo "Configuration saved. Activation may diconnect SSH."
read -r -p 'Apply now? [y/n]: ' response || response=''
if [[ "$response" =~ ^[Yy]$ ]]; then
    sudo nmcli connection up uuid "$UUID" ifname "$INTERFACE"
    ip -4 addr show dev "$INTERFACE"
    ip -4 route show
    ip -4 route get 8.8.8.8 || true
else
    echo "Configuration will apply on profile reactivation or reboot."
fi