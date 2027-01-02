# User guide

Is the program [installed](../README.md#install-on-raspberry-pi-os-or-debian) and running? Here are the essentials for using it.

## Use the map

Open `http://<raspberry-pi-ip-address>:8080/` from a device on the same network.

- **Find an aircraft:** type a flight number or registration in the search bar.
- **See its details and track:** click its row. Double-click to follow the aircraft on the map.
- **Change the units:** use the **Units** button.
- **Go back to the starting view:** use the **Reset Map** button.

An aircraft can be in the list without being on the map: it has not sent enough position messages yet, or it does not send any.

## Change a setting

The antenna position, the map port and antenna power are all set in a [single file](INSTALL.md#station-settings-optional). The gain is automatic: leave it that way unless you have a specific need.

## Connect another application

To share your data or use another program, give it the address and port of the decoder:

| Format requested | Port |
|---|---|
| Beast (the most common) | `30005` |
| SBS / BaseStation | `30003` |
| Raw messages | `30002` |

If the application is installed on the same Raspberry Pi, the address is `127.0.0.1`. Otherwise, use the IP address of the Raspberry Pi.

## Check before sending

V2.1 repairs damaged messages. Before sending them to another application, it checks that they agree with what it already knows about the aircraft. If in doubt, the message stays on your map and is not sent. Messages received intact are always sent.

This check is automatic. To send everything anyway, set `SEND_ALL="yes"` in the [settings](INSTALL.md#station-settings-optional).

## View the map remotely

From a computer that can reach the Raspberry Pi over SSH, run this command with your user name and its address:

```sh
ssh -N -L 8080:127.0.0.1:8080 user@raspberry-pi-address
```

Keep that window open, then go to <http://127.0.0.1:8080/>. Do not open port 8080 to the Internet on your router: the map has no password.

## If something goes wrong

| Problem | What to check |
|---|---|
| The map does not open | Are you on the same network? Is the program running? `sudo systemctl status dump1090-sdrplay` |
| No aircraft | Is the antenna firmly connected, and to the right input of the receiver? |
| Aircraft are shown, but not the map background | Does the device showing the map have Internet access? |
| Anything else | See the [installation troubleshooting](INSTALL.md#quick-troubleshooting). |
