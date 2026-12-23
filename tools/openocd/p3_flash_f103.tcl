# tools/openocd/p3_flash_f103.tcl - program and verify a p3_vehicle image on F103 B (OpenOCD 0.11+).
# Loaded after interface/stlink.cfg (probe selected by serial) and target/stm32f1x.cfg.
#   p3_flash_f103 <elf> <run 0|1>
# Aborts before touching flash unless DBGMCU_IDCODE (0xE0042000) DEV_ID = 0x414 (STM32F10x
# high density: STM32F103ZE) and the flash size register (0x1FFFF7E0) = 512 KiB. This rejects the
# G474 (DEV_ID 0x469) and any other F1 density.
proc p3_read32 {addr} {
    if {[catch {set v [read_memory $addr 32 1]}]} {
        mem2array arr 32 $addr 1
        set v $arr(0)
    }
    return [lindex $v 0]
}
proc p3_flash_f103 {elf run} {
    init
    reset halt
    set id [p3_read32 0xE0042000]
    set dev [expr {$id & 0xFFF}]
    echo [format "P3: DBGMCU_IDCODE 0x%08X DEV_ID 0x%03X" $id $dev]
    if {$dev != 0x414} { echo "P3: ABORT - not an STM32F103 high-density device"; shutdown error; return }
    set fs [expr {[p3_read32 0x1FFFF7E0] & 0xFFFF}]
    echo "P3: flash size $fs KiB"
    if {$fs != 512} { echo "P3: ABORT - flash size is not 512 KiB"; shutdown error; return }
    if {[catch {program $elf verify} err]} { echo "P3: PROGRAM/VERIFY FAILED: $err"; shutdown error; return }
    echo "P3: programmed and verified $elf"
    if {$run == 1} { reset run; echo "P3: target reset and running" } else { echo "P3: target left halted" }
    shutdown
}
