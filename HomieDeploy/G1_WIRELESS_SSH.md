# Wireless SSH to the G1 from a Linux laptop

This sets up SSH to the G1's onboard computer (Jetson Orin) over Wi-Fi, while the laptop
stays on its normal Wi-Fi (e.g. NUS_STU) and the robot gets internet through the laptop.

```
 internet ── NUS_STU ──► laptop wlp99s0 (normal Wi-Fi client)
                         laptop wlhs0  (second interface, hotspot "marmot-g1", 10.42.0.1)
                              │  Wi-Fi, NAT
                              ▼
                         G1 Orin wlan0  10.42.0.2  ──► ssh g1-wifi
                         G1 Orin eth0   192.168.123.164 (robot's internal wired network) ──► ssh g1
```

One Wi-Fi card does both jobs, so the card must support a client and an access point at the
same time. The MediaTek MT7925 in this laptop does. To check another card:

```bash
sudo apt install iw
iw list | grep -A3 "valid interface combinations"
# needs something like: #{ managed } <= 1 (or 2), #{ AP, P2P-GO } <= 1, total <= 2, #channels <= 2
```

## Addresses and names

| What | Value |
|---|---|
| Robot onboard computer, wired | `192.168.123.164` (`ssh g1`) |
| Robot motion control board, wired | `192.168.123.161` |
| Robot onboard computer, Wi-Fi | `10.42.0.2` (`ssh g1-wifi`) |
| Laptop on the hotspot | `10.42.0.1` |
| Hotspot name (SSID) | `marmot-g1` |
| Laptop hotspot profile | `g1-hotspot` (NetworkManager) |
| Robot Wi-Fi profile | `g1-laptop-hotspot` (NetworkManager) |
| Robot login | `unitree`, factory password `123` |

The hotspot password is not stored in this repo. On the laptop, show it with:

```bash
nmcli -s -g 802-11-wireless-security.psk con show g1-hotspot
```

## One-time setup

Do steps 1 to 5 while the laptop is plugged into the robot with Ethernet, so you can't lock
yourself out. Give the laptop's wired adapter an address on `192.168.123.0/24` (this laptop uses
`192.168.123.51`).

### 1. SSH key on the laptop, copied to the robot

```bash
ssh-keygen -t ed25519            # skip if ~/.ssh/id_ed25519 already exists
ssh-copy-id unitree@192.168.123.164
```

### 2. SSH shortcuts

Add to `~/.ssh/config` on the laptop. `HostKeyAlias` makes both entries share one host key,
so SSH doesn't warn when you switch between wired and Wi-Fi.

```
Host g1
  HostName 192.168.123.164
  User unitree
  IdentityFile ~/.ssh/id_ed25519
  HostKeyAlias g1-orin
  StrictHostKeyChecking accept-new

Host g1-wifi
  HostName 10.42.0.2
  User unitree
  IdentityFile ~/.ssh/id_ed25519
  HostKeyAlias g1-orin
  StrictHostKeyChecking accept-new
  ServerAliveInterval 5
  ServerAliveCountMax 3
```

Check: `ssh g1 hostname` should print `ubuntu` without asking for a password.

### 3. Hotspot profile on the laptop

`ipv4.method shared` makes NetworkManager hand out addresses on `10.42.0.0/24` and share the
laptop's internet. 2.4 GHz is used because 5 GHz access points are often blocked by the
regulatory settings. The fixed MAC keeps the hotspot from reusing the main interface's MAC.

```bash
PSK='choose-a-password-at-least-8-chars'
nmcli con add type wifi ifname wlhs0 con-name g1-hotspot autoconnect yes ssid marmot-g1 \
  802-11-wireless.mode ap 802-11-wireless.band bg 802-11-wireless.cloned-mac-address 7a:46:5c:bc:f2:75 \
  wifi-sec.key-mgmt wpa-psk wifi-sec.proto rsn wifi-sec.pairwise ccmp wifi-sec.group ccmp wifi-sec.psk "$PSK" \
  ipv4.method shared ipv4.addresses 10.42.0.1/24 ipv6.method disabled connection.autoconnect-priority 50
```

On another laptop, change `cloned-mac-address` to that laptop's Wi-Fi MAC with the second hex
digit changed to `2`, `6`, `a` or `e` (a "locally administered" address). Use the same address
in step 4.

### 4. Second Wi-Fi interface on the laptop (needs sudo)

NetworkManager can't create the second interface itself. A udev rule creates `wlhs0` every time
the Wi-Fi card appears, including after reboots. The last command creates it right away, and
NetworkManager then starts the hotspot on it automatically.

`addr` is required. Without it, `wlhs0` gets the same MAC as the main Wi-Fi interface and the
kernel refuses to bring it up: the log shows `Could not set interface wlhs0 flags (UP): Name not
unique on network` and NetworkManager lists `wlhs0` as `unavailable`.

```bash
sudo apt install iw
echo 'ACTION=="add", SUBSYSTEM=="ieee80211", DRIVERS=="mt7925e", RUN+="/usr/sbin/iw phy %k interface add wlhs0 type __ap addr 7a:46:5c:bc:f2:75"' \
  | sudo tee /etc/udev/rules.d/70-g1-hotspot.rules
sudo iw phy phy0 interface add wlhs0 type __ap addr 7a:46:5c:bc:f2:75
```

If `wlhs0` already exists without its own address, delete it first with `sudo iw dev wlhs0 del`.

For a different card, replace `mt7925e` with its driver:
`basename $(readlink /sys/class/net/<wifi-interface>/device/driver)`.

Check: `nmcli -t -f NAME,DEVICE con show --active` should list `g1-hotspot:wlhs0` next to
`NUS_STU:wlp99s0`.

### 5. Wi-Fi profile on the robot

The robot gets a fixed address, `10.42.0.2`, outside the hotspot's DHCP range (`.10` and up),
so `ssh g1-wifi` always points at it. `autoconnect-retries 0` means "keep retrying forever",
so the robot rejoins whenever the hotspot comes back.

```bash
ssh g1
sudo nmcli con add type wifi ifname wlan0 con-name g1-laptop-hotspot autoconnect yes ssid marmot-g1 \
  wifi-sec.key-mgmt wpa-psk wifi-sec.psk 'SAME-PASSWORD-AS-STEP-3' \
  ipv4.method manual ipv4.addresses 10.42.0.2/24 ipv4.gateway 10.42.0.1 ipv4.dns '10.42.0.1 8.8.8.8' \
  ipv4.route-metric 600 ipv6.method ignore connection.autoconnect-priority 50 connection.autoconnect-retries 0
sudo nmcli con up g1-laptop-hotspot
```

### 6. Check it

Is the hotspot running? On the laptop:

```bash
nmcli -t -f NAME,DEVICE con show --active    # should include g1-hotspot:wlhs0
```

Has the robot joined? From the laptop over Wi-Fi:

```bash
ping -c 2 10.42.0.2                           # replies = robot is on the hotspot
ip neigh show dev wlhs0                       # lists 10.42.0.2 once the robot has talked to the laptop
```

Or ask the robot over the wired link:

```bash
ssh g1 'nmcli -t -f DEVICE,STATE,CONNECTION dev | grep "^wlan0"'
# joined:      wlan0:connected:g1-laptop-hotspot
# not joined:  wlan0:disconnected:   (or connecting / unavailable)
```

Then check SSH and the robot's internet over Wi-Fi:

```bash
ssh g1-wifi 'ip -br addr show wlan0; ping -c 2 8.8.8.8'
```

`wlan0` should show `10.42.0.2/24`, and the ping should get replies. Now unplug the Ethernet
cable and `ssh g1-wifi` should still work.

## Variant: laptop with an Intel Wi-Fi card (Legion, hotspot `legion-g1-hotspot`)

The steps above were written for a MediaTek MT7925 card. The Lenovo Legion laptop has an Intel
Wi-Fi 7 card (`iwlwifi`), which allows a hotspot next to the normal Wi-Fi only on the **same
channel** (`iw list`: `#{ AP, ... } <= 1, ... #channels <= 1`). It also can't run a hotspot on
5 GHz radar (DFS) channels, such as channel 100 that NUS Wi-Fi often uses. So campus Wi-Fi is
locked to 2.4 GHz and the hotspot shares its channel (6).

| What | Value |
|---|---|
| Laptop main Wi-Fi interface | `wlp130s0f0` |
| Hotspot interface / MAC | `wlhs0` / `fe:9e:53:8b:06:af` |
| udev rule | `/etc/udev/rules.d/70-legion-g1-hotspot.rules` (driver `iwlwifi`) |
| Hotspot SSID and laptop profile | `legion-g1-hotspot` (2.4 GHz, channel 6) |
| Robot Wi-Fi profile | `g1-join-legion-hotspot` (`10.42.0.2`, priority 60) |
| Wired port | USB-C Ethernet adapter `enxdceae75e2eee`, profile `g1-wired` (`192.168.123.51`) |

Commands used (the PSK is random; show it with
`nmcli -s -g 802-11-wireless-security.psk con show legion-g1-hotspot`):

```bash
# laptop, sudo: hotspot interface, now and at every boot
echo 'ACTION=="add", SUBSYSTEM=="ieee80211", DRIVERS=="iwlwifi", RUN+="/usr/sbin/iw phy %k interface add wlhs0 type __ap addr fe:9e:53:8b:06:af"' \
  | sudo tee /etc/udev/rules.d/70-legion-g1-hotspot.rules
sudo iw phy phy0 interface add wlhs0 type __ap addr fe:9e:53:8b:06:af

# laptop: wired port on the USB-C adapter
nmcli con add type ethernet ifname enxdceae75e2eee con-name g1-wired \
  ipv4.method manual ipv4.addresses 192.168.123.51/24 ipv4.never-default yes ipv6.method disabled

# laptop: campus Wi-Fi on 2.4 GHz; bind every saved Wi-Fi profile to the main card
nmcli con mod NUS_Guest 802-11-wireless.band bg connection.interface-name wlp130s0f0

# laptop: hotspot on the campus Wi-Fi's channel
nmcli con add type wifi ifname wlhs0 con-name legion-g1-hotspot autoconnect yes ssid legion-g1-hotspot \
  802-11-wireless.mode ap 802-11-wireless.band bg 802-11-wireless.channel 6 802-11-wireless.cloned-mac-address fe:9e:53:8b:06:af \
  wifi-sec.key-mgmt wpa-psk wifi-sec.proto rsn wifi-sec.pairwise ccmp wifi-sec.group ccmp wifi-sec.psk "$PSK" \
  ipv4.method shared ipv4.addresses 10.42.0.1/24 ipv6.method disabled connection.autoconnect-priority 50

# robot (over the cable, sudo password 123)
sudo nmcli con add type wifi ifname wlan0 con-name g1-join-legion-hotspot autoconnect yes ssid legion-g1-hotspot \
  wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$PSK" \
  ipv4.method manual ipv4.addresses 10.42.0.2/24 ipv4.gateway 10.42.0.1 ipv4.dns '10.42.0.1 8.8.8.8' \
  ipv4.route-metric 600 ipv6.method ignore connection.autoconnect-priority 60 connection.autoconnect-retries 0
```

Limits: campus internet is slower on 2.4 GHz. If the laptop roams to a campus access point on
another 2.4 GHz channel, the hotspot (fixed to channel 6) drops: reconnect campus Wi-Fi, then
`nmcli con up legion-g1-hotspot`, or change `802-11-wireless.channel` to the new channel
(`iw dev wlp130s0f0 info`). To undo: `sudo iw dev wlhs0 del`, remove the udev rule, and
`nmcli con mod NUS_Guest 802-11-wireless.band ''`.

## Everyday use

1. Turn on the robot. Keep the laptop on its normal Wi-Fi; the hotspot starts by itself.
2. Wait about a minute for the robot to boot and join `marmot-g1` (or `legion-g1-hotspot` with the Legion laptop).
3. `ssh g1-wifi`. If it asks `ros:foxy(1) noetic(2) ?`, press Ctrl+C (we don't use ROS).

## Running the policy over Wi-Fi

- **The deploy code's LCM messages stay on the robot.** The Python side uses `ttl=0` and
  `g1_control` uses LCM's default, which is also local only, so the 200 Hz state stream does not
  go out over Wi-Fi.
- **Decide how a dropped SSH session should behave.** `g1_control` treats a dropped session
  (SIGHUP) as an e-stop and puts every motor into damping, so the robot goes limp.
  - Run it directly in the SSH session if you want a Wi-Fi drop to stop the robot.
  - Run it inside `tmux` (`sudo apt install tmux` on the robot) if you want it to keep running
    through a drop. Then the stops are L2+B or Select on the remote, a pelvis tilt past 1.0 rad,
    or the policy script stopping.
- Keep the gantry on for first runs. A lost connection also means losing Ctrl+C.

## Troubleshooting

| Symptom | Check / fix |
|---|---|
| `g1-hotspot` not active | `ip link show wlhs0` must exist; if not, repeat the last command of step 4. Then `nmcli con up g1-hotspot`. |
| `wlhs0` shows `unavailable` in `nmcli dev` | Its MAC matches the main interface (`ip link show wlhs0`). Recreate it with `addr`, see step 4. |
| Laptop loses NUS_STU when the hotspot starts | The card can't run both on its channels. Try `802-11-wireless.band a` on the hotspot, or use a separate router/phone hotspot. |
| Another Wi-Fi profile grabs `wlhs0` | `nmcli con up g1-hotspot`, or bind your normal Wi-Fi profiles to `wlp99s0` with `nmcli con mod <name> connection.interface-name wlp99s0`. |
| Robot not joining | Over the wired link: `ssh g1 'nmcli dev; nmcli dev wifi list'`. Then `ssh g1 'sudo nmcli con up g1-laptop-hotspot'`. |
| Robot joins but has no internet | `ssh g1 'ip route'`: the default route via `10.42.0.1` on `wlan0` (metric 600) must win over `eth0`'s default via `192.168.123.1` (metric 20100). |
| `ssh g1-wifi` times out but the robot is on the hotspot | The laptop's firewall may block the hotspot interface: `sudo ufw allow in on wlhs0`. |

## Undo

Laptop:

```bash
nmcli con delete g1-hotspot
sudo rm /etc/udev/rules.d/70-g1-hotspot.rules
sudo iw dev wlhs0 del
```

Robot:

```bash
ssh g1 'sudo nmcli con delete g1-laptop-hotspot'
```

Remove the `g1` and `g1-wifi` blocks from `~/.ssh/config` if you no longer need them.
