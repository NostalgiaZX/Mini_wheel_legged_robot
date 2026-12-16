# ST3215 系统辨识: OpenOCD + GDB 抓取脚本
#
# 用法:
#   1) 另开终端启动 OpenOCD (按实际探针选择 interface):
#        openocd -f interface/stlink.cfg -f target/stm32f4x.cfg
#      或 openocd -f interface/cmsis-dap.cfg -f target/stm32f4x.cfg
#   2) 确保固件以 SERVO_ID_MODE=1 编译 (ID1控制数据角度范围90-150度)
#        arm-none-eabi-gdb build/Wheel-Legged-Robot-2026.elf -x tools/servo_id.gdb
#   3) 等待 done 置1, 脚本自动在ELF同目录 dump 出 servo_id_log.bin
#   4) python tools/servo_id_fit.py build/servo_id_log.bin

set pagination off
set confirm off
set remotetimeout 60

target extended-remote localhost:3333

monitor reset halt
load
monitor reset halt

python
import gdb
try:
    gdb.parse_and_eval("&servo_id_log")
except gdb.error:
    print("ERROR: servo_id_log 不在符号表里, 请用 SERVO_ID_MODE=1 重新编译")
    gdb.execute("detach")
    gdb.execute("quit")
end

# 启动代码会整段清零 .bss(包含 done), 先运行到 main 再下观察点,
# 避免被清零写操作误触发
hbreak main
continue
delete breakpoints

# done 由辨识任务结束时置1; 命中即说明数据已满
watch servo_id_log.header.done
continue

printf "\n=== servo_ident done ===\n"
printf "done=%u samples=%u segments=%u period_us=%u servo=%u dir=%d offset_cdeg=%d center_cdeg=%d range_cdeg=[%d,%d]\n", servo_id_log.header.done, servo_id_log.header.sample_count, servo_id_log.header.segment_count, servo_id_log.header.sample_period_us, servo_id_log.header.servo_id, servo_id_log.header.direction, servo_id_log.header.offset_cdeg, servo_id_log.header.center_cdeg, servo_id_log.header.min_cdeg, servo_id_log.header.max_cdeg

python
import gdb, os
elf = gdb.current_progspace().filename
out = os.path.join(os.path.dirname(os.path.abspath(elf)), "servo_id_log.bin")
out = out.replace("\\", "/")
cmd = 'dump binary memory "%s" &servo_id_log ((char *)&servo_id_log + sizeof(servo_id_log))' % out
print("dump -> %s" % out)
gdb.execute(cmd)
end
printf "dumped servo_id_log.bin\n"

detach
quit
