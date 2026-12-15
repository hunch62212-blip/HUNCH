# pi-top [4] setup (rover brain, 24/7)

The brain is a pi-top [4]: Raspberry Pi 4 (4 GB), Raspbian 11 (bullseye), 32-bit
userland on a 64-bit kernel. It runs pi-topOS, not Ubuntu.

## How to reach it
- Cable: plug Ethernet into the Mac, turn on Internet Sharing. The Pi shows up as
  `pi-top.local` (192.168.2.3).
- Tailscale: host `pi-top-rover` (100.84.194.90), works from anywhere.
- Mac shortcut: `ssh rover` (user `pi`, key login, passwordless sudo).
  For scripts use `ssh -o BatchMode=yes rover`.

## What was set up
- Tailscale installed, starts at boot.
- Hardware watchdog: systemd reboots a hung Pi after 15 s
  (`RuntimeWatchdogSec=15` in `/etc/systemd/system.conf`).
- Journal capped at 200 MB (`pi/etc/journald-90-aegis-wear.conf`, installed in `/etc/systemd/journald.conf.d/`); rsyslog logs rotate daily, max 50 MB.
- Web UI (sim backend) at boot on port 8080 (`aegis-webui-sim`), phone alerts every 5 min (`aegis-health.timer`), `rover-status` login banner, SSH: no root login.
- Fan: left on the hub's automatic control. GPIO26 is an input. Never touch it.
- Sleep, suspend and hibernate targets are masked.
- Wi-Fi power save is off.
- Repo `pi/` and `firmware/` are copied to `~/aegis`; 32/32 pytest pass there.
- Only saved Wi-Fi is "nasbd" (not always in range), so the cable may be the only link.

## Not Ubuntu
`pi/setup.sh` assumes Ubuntu and does not apply as-is. See
`docs/prototype/PITOP_ROS2_PLAN.md` for the ROS 2 plan on pi-topOS.

## Safe shutdown
`ssh rover sudo poweroff`, wait until the lights go off (about 15 s), then use the
power button. Never pull the power while it is running; the SD card can corrupt.

## Add school or home Wi-Fi
So it stays online without the Mac:
`ssh rover 'sudo nmcli dev wifi connect "<SSID>" password "<pw>"'`
Check with `ssh rover nmcli -t dev status`. Do this while on the cable, so a typo
cannot lock you out.

## Tailscale key expiry (do once, needs a human)
For true 24/7, open https://login.tailscale.com/admin/machines, find
`pi-top-rover`, menu, "Disable key expiry". Otherwise it drops off the tailnet
after the key lapses (about 180 days).

## Backup of the config
`pi/scripts/backup-pi-config.sh [folder]` (run on the Mac) saves a tarball to
`~/rover-backups/<date>/`. It holds /etc, `~/.bashrc`, crontabs, the package
list and enabled systemd units. It leaves out shadow, `/etc/aegis`, ssh host
keys, saved Wi-Fi passwords. Do not commit backups.

## Helper scripts in the repo
- `pi/scripts/backup-pi-config.sh`: config backup (above)
- `pi/scripts/rover-status.sh`: one-screen status of the Pi
- `pi/scripts/rover-health-alert.sh`: health check that sends alerts
- `pi/scripts/vex-link-check.sh`: checks the VEX Brain serial link
- `pi/deploy.sh`: copy `pi/` and `firmware/` to the Pi
