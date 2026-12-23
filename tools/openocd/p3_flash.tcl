# tools/openocd/p3_flash.tcl - program and verify p3_fw.elf on the NUCLEO-G474RE (OpenOCD 0.11+).
# Loaded by tools/flash.sh after interface/stlink.cfg (ST-LINK selected by serial number) and
# target/stm32g4x.cfg. NOT executed in the implementation session.
#
#   p3_flash <elf> <run 0|1>
# 1. init, halt; read DBGMCU_IDCODE (0xE0042000): DEV_ID must be 0x469 (STM32G47x/G48x), otherwise
#    abort before touching flash (protects the STM32F103 boards: DEV_ID 0x414 / 0x410).
# 2. read the flash size register (0x1FFF75E0) and require 512 KiB.
# 3. program <elf> verify (OpenOCD compares the flash content with the ELF).
# 4. reset run only if <run> = 1; otherwise the core stays halted and the owner resets manually.

proc p3_read32 {addr} {
    if {[catch {set v [read_memory $addr 32 1]}]} {
        mem2array arr 32 $addr 1
        set v $arr(0)
    }
    return [lindex $v 0]
}

proc p3_flash {elf run} {
    init
    reset halt
    set id [p3_read32 0xE0042000]
    set dev [expr {$id & 0xFFF}]
    echo [format "P3: DBGMCU_IDCODE 0x%08X DEV_ID 0x%03X" $id $dev]
    if {$dev != 0x469} {
        echo "P3: ABORT - not an STM32G474 (wrong board / wrong ST-LINK)"
        shutdown error
        return
    }
    set fs [expr {[p3_read32 0x1FFF75E0] & 0xFFFF}]
    echo "P3: flash size $fs KiB"
    if {$fs != 512} {
        echo "P3: ABORT - flash size is not 512 KiB"
        shutdown error
        return
    }
    if {[catch {program $elf verify} err]} {
        echo "P3: PROGRAM/VERIFY FAILED: $err"
        shutdown error
        return
    }
    echo "P3: programmed and verified $elf"
    if {$run == 1} {
        reset run
        echo "P3: target reset and running"
    } else {
        echo "P3: target left halted (reset it manually)"
    }
    shutdown
}
