#!/bin/bash
# Gives both Jetsons the same clock, over the cable between them. Run it once on each Jetson:
#   sudo ./time_sync.sh jetson1      on Jetson 1
#   sudo ./time_sync.sh jetson2      on Jetson 2
# No internet needed: if chrony's package file (chrony_*.deb, from "apt-get download chrony" on a machine that has the
# internet) is in the same folder as this script, it is installed from that.
#
# Why: a Jetson starts in 1970 after a reboot and only gets the right time from the internet, so as soon as one of the
# two is offline their clocks are years apart. Anything stamped on one Jetson and checked on the other then fails. Person
# following did: the people tracker on Jetson 1 stamps each camera picture, the follower on Jetson 2 compares that with
# its own clock and throws every result away ("There is a problem with person tracking. Following stopped.").
#
# What it does: Ubuntu's time service (systemd-timesyncd) is swapped for chrony, which can also hand the time on, and each
# Jetson asks the other over the cable:
#   - one Jetson has the internet: it gets the time from there, and the other one gets it from that Jetson
#   - both have it: both use the internet, and they agree to a few milliseconds
#   - neither has it: Jetson 2 takes Jetson 1's clock, so they still agree. Never the other way round: Jetson 1 only
#     takes real time (from the internet, or from Jetson 2 when Jetson 2 has it), so the navigation's clock only jumps
#     to the real date, never to a guess
set -e  # stop at the first command that fails

HERE=$(dirname "$(realpath "$0")")  # the folder this script is in

# which Jetson this is decides the other one's address on the cable. Jetson 1 also serves its own clock when it has no
# real time: "local" makes it answer as if it had (at stratum 10, "far from a real clock", so real time always wins).
# Jetson 2 doesn't: without real time it doesn't answer, so Jetson 1 never takes its clock
case "$1" in
  jetson1) OTHER=10.42.0.1;   LOCAL='local stratum 10' ;;
  jetson2) OTHER=10.42.0.136; LOCAL='' ;;
  *) echo "Usage: sudo $0 jetson1   (or jetson2)"; exit 1 ;;
esac

# 1. install chrony. apt removes systemd-timesyncd for it, the two can't run together
DEB=$(ls "$HERE"/chrony_*.deb 2>/dev/null | head -1)
if [ -n "$DEB" ]; then
  # from the file next to this script. When apt's list knows that exact version, apt still wants to download it from
  # the internet instead of using the file (seen on Jetson 2). Put in apt's download folder, it counts as downloaded
  cp "$DEB" /var/cache/apt/archives/
  apt-get install -y --no-download "$DEB"
else
  apt-get install -y chrony  # from the internet
fi

# 2. our settings, in chrony's folder for extra settings (its main chrony.conf reads every file in there). The internet
# servers stay as they are in chrony.conf
cat > /etc/chrony/conf.d/navigoat.conf <<EOF
# naviGoat, from bringup/autostart/time_sync.sh: the two Jetsons keep the same clock over the cable.
# The other Jetson is a time source too. minpoll 2 maxpoll 4: ask every 4 to 16 s, so the time is passed on quickly
server $OTHER iburst minpoll 2 maxpoll 4
# and it may ask us
allow 10.42.0.0/24
$LOCAL
EOF

# 3. a Jetson starts in 1970: chrony may only jump the clock in its first 3 updates by default, after that it slowly
# speeds it up or slows it down, which would take forever for 56 years. -1 = it may always jump when more than 1 s off
sed -i 's/^makestep .*/makestep 1 -1/' /etc/chrony/chrony.conf

# 4. and at boot, start from the time chrony last saved (in its drift file) instead of 1970: the Jetsons' clocks have no
# battery. Also needed because chrony reads a time before 1974 from the other Jetson as one in 2106
if ! grep -q -- '-s' /etc/default/chrony; then
  sed -i 's/^DAEMON_OPTS="\(.*\)"/DAEMON_OPTS="\1 -s"/' /etc/default/chrony
fi

# 5. start it now and at every boot
systemctl enable chrony
systemctl restart chrony
sleep 10  # time for the first answers
chronyc sources
echo "Done. Above: where the time comes from, '^*' marks the one in use. Check again later with: chronyc sources"
