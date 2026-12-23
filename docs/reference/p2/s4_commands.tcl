# s4_commands.tcl - STATE-CHANGING Stage 4 commands for OpenOCD. Writes the g_s4_cmd mailbox.
#
# Load s4_read.tcl FIRST (it provides the addresses and the read helpers):
#     script <path>/s4_read.tcl
#     script <path>/s4_commands.tcl
#
# Every command except s4_stop uses the sequenced protocol: read seq_ack, write cmd and arg,
# write seq_req = seq_ack + 1 LAST, then poll until seq_ack == seq_req and print the result.
# s4_stop writes the stop word only (immediate MOE clear in the main loop, then STOP).
#
# Not authorized by this file: flashing, reset, halt/resume, register writes, or any powered test.
# Use only within the test step that the owner has approved (STAGE4_BENCH_TEST_PLAN.md).

if {[info procs s4_words] eq ""} {
    error "load s4_read.tcl first"
}

proc s4_send {cmd arg} {
    if {![s4_check_magic]} { return }
    set ack [lindex [s4_words [expr {$::S4_CMD + 0x10}] 1] 0]
    set seq [expr {($ack + 1) & 0xFFFFFFFF}]
    mww [expr {$::S4_CMD + 0x04}] $cmd
    mww [expr {$::S4_CMD + 0x08}] $arg
    mww $::S4_CMD $seq
    for {set i 0} {$i < 50} {incr i} {
        sleep 10
        set w [s4_words [expr {$::S4_CMD + 0x10}] 5]
        if {[lindex $w 0] == $seq} {
            echo [format "cmd %d arg %d -> %s (%d) detail 0x%x" $cmd $arg \
                [s4_name $::S4_RES_NAMES [lindex $w 1]] [lindex $w 1] [lindex $w 2]]
            return [lindex $w 1]
        }
    }
    echo "NO ACKNOWLEDGEMENT within 0.5 s (firmware not running the main loop?)"
    return -1
}

# Immediate stop (no sequence): MOE cleared from the main loop, then STOP to the control ISR.
proc s4_stop {} {
    if {![s4_check_magic]} { return }
    mww [expr {$::S4_CMD + 0x0C}] 1
    sleep 20
    s4_mbox
}

proc s4_stop_seq {}          { s4_send 1 0 }
proc s4_start {}             { s4_send 2 0 }
proc s4_clear {}             { s4_send 3 0 }
proc s4_set_vref {mv}        { s4_send 4 $mv }
proc s4_set_duty {x1e4}      { s4_send 5 $x1e4 }
proc s4_mode_off {}          { s4_send 6 0 }
proc s4_mode_adc {}          { s4_send 6 1 }
proc s4_mode_ol {}           { s4_send 6 2 }
proc s4_mode_cl {}           { s4_send 6 3 }
proc s4_mode_bench {}        { s4_send 6 4 }
