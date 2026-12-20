# ST3215 系统辨识: OpenOCD + GDB 抓取脚本 (Keil axf 版)
#
# 用法:
#   1) 确保固件以 SERVO_ID_MODE=1 用 Keil 编译出 stm32f407.axf
#   2) 烧录 axf (Keil Download 或 OpenOCD; axf 中 CCM 日志段是 UNINIT,
#      OpenOCD program 加 verify 会误报校验失败, 可去掉 verify):
#        openocd -f interface/cmsis-dap.cfg -f target/stm32f4x.cfg \
#          -c "program stm32f407.axf" -c "reset halt" -c shutdown
#   3) 另开终端启动 OpenOCD GDB server:
#        openocd -f interface/cmsis-dap.cfg -f target/stm32f4x.cfg
#   4) 在项目根目录运行:
#        arm-none-eabi-gdb stm32f407.axf -batch -x tools/servo_id.gdb
#   5) python tools/servo_id_fit.py servo_id_log.bin

set pagination off
set confirm off
set remotetimeout 60

target extended-remote localhost:3333

monitor reset halt

# 启动代码会整段清零 .bss(包含 done), 先运行到 main 再下观察点,
# 避免被清零写操作误触发
hbreak main
continue
delete breakpoints

# done 由辨识任务结束时置1; 循环等待, 忽略 memset 清零时的误触发
watch servo_id_log.header.done
while 1
  continue
  if servo_id_log.header.magic == 0x53494432 && servo_id_log.header.done == 1
    loop_break
  end
end

printf "\n=== servo_ident done ===\n"
printf "done=%u samples=%u segments=%u period_us=%u servo=%u dir=%d offset_cdeg=%d center_cdeg=%d range_cdeg=[%d,%d]\n", servo_id_log.header.done, servo_id_log.header.sample_count, servo_id_log.header.segment_count, servo_id_log.header.sample_period_us, servo_id_log.header.servo_id, servo_id_log.header.direction, servo_id_log.header.offset_cdeg, servo_id_log.header.center_cdeg, servo_id_log.header.min_cdeg, servo_id_log.header.max_cdeg

dump binary memory servo_id_log.bin &servo_id_log ((char *)&servo_id_log + sizeof(servo_id_log))
printf "dumped servo_id_log.bin\n"

detach
quit
