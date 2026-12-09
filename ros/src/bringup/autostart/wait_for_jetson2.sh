#!/bin/bash
# Run by navigoat-jetson1.service before the navigation starts. ROS only uses the network addresses there are when a node
# starts, and at boot the cable to Jetson 2 gets its address (from Jetson 2) a little later: started before that, the two
# Jetsons never see each other. It also waits for the right date, as a Jetson starts in 1970 until it gets the time from
# the internet, or from Jetson 2 over the cable once time_sync.sh has set that up.
#
# At most a minute, and 15 seconds without a cable: the navigation then starts anyway. At once if all is there already.
PORT=${1:-enP8p1s0}
right_date() {
  if command -v chronyc >/dev/null; then
    # with chrony (time_sync.sh): it has the right date once it takes the time from a real source, the internet or Jetson 2.
    # It starts from the date it last saved, so the year alone doesn't tell. 00000000 = no source yet, 7F7F0101 = only
    # its own clock
    reference=$(chronyc -n -c tracking 2>/dev/null | cut -d, -f1)
    [ -n "$reference" ] && [ "$reference" != 00000000 ] && [ "$reference" != 7F7F0101 ]
  else
    # Ubuntu's own time service: anything after 2020 came from the internet
    [ "$(date +%Y)" -gt 2020 ]
  fi
}
for second in $(seq 60); do
  ip -4 addr show "$PORT" 2>/dev/null | grep -q 'inet ' && right_date && exit 0
  # Linux asks for the time before the Wi-Fi is up, gets no answer and only asks again half a minute later. Once there is
  # a way to the internet (l4tbr0 is only the USB cable), make it ask now, and every 5 seconds until it has the time
  if ! right_date && [ $((second % 5)) = 0 ] && ip route show default | grep -qv l4tbr0; then
    if command -v chronyc >/dev/null; then
      chronyc refresh >/dev/null 2>&1      # look the internet servers' names up again (they failed without Wi-Fi)
      chronyc burst 4/4 >/dev/null 2>&1    # and ask them right now
    else
      systemctl restart --no-block systemd-timesyncd
    fi
  fi
  [ "$second" -ge 15 ] && [ "$(cat "/sys/class/net/$PORT/carrier" 2>/dev/null)" != 1 ] && break
  sleep 1
done
echo "Starting without Jetson 2's cable or the right date"
exit 0
