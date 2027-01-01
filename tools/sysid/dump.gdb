# Source only after the capture has stopped and the target is halted.
# The script does not start motion, reset, resume or connect to the board.
set pagination off
if (sizeof(d56_capture) == 46416 && d56_capture.magic == 0x33444957 && d56_capture.state == 2 && d56_capture.count == 400 && d56_capture.period_ms == 10 && sysid_request == 0)
  dump binary memory d56_capture.bin &d56_capture ((char *)&d56_capture + sizeof(d56_capture))
  printf "Wrote d56_capture.bin (46416 bytes)\n"
else
  printf "No new file. Require completed WID3: state=2, count=400, sysid_request=0\n"
end
