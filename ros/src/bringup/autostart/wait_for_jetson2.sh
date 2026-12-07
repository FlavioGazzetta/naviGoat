#!/bin/bash
# Run by navigoat-jetson1.service before the navigation starts. ROS only uses the network addresses there are when a node
# starts, and at boot the cable to Jetson 2 gets its address (from Jetson 2) a little later: started before that, the two
# Jetsons never see each other. It also waits for the right date, as a Jetson starts in 1970 until it reaches the internet.
#
# At most a minute, and 15 seconds without a cable: the navigation then starts anyway. At once if all is there already.
PORT=${1:-enP8p1s0}
right_date() { [ "$(date +%Y)" -gt 2020 ]; }
for second in $(seq 60); do
  ip -4 addr show "$PORT" 2>/dev/null | grep -q 'inet ' && right_date && exit 0
  # Linux asks for the time before the Wi-Fi is up, gets no answer and only asks again half a minute later. Once there is
  # a way to the internet (l4tbr0 is only the USB cable), make it ask now, and every 5 seconds until it has the time
  if ! right_date && [ $((second % 5)) = 0 ] && ip route show default | grep -qv l4tbr0; then
    systemctl restart --no-block systemd-timesyncd
  fi
  [ "$second" -ge 15 ] && [ "$(cat "/sys/class/net/$PORT/carrier" 2>/dev/null)" != 1 ] && break
  sleep 1
done
echo "Starting without Jetson 2's cable or the right date"
exit 0
