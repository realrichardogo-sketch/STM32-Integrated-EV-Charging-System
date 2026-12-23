# s4_read.tcl - READ-ONLY Stage 4 status helpers for OpenOCD (telnet 4444), revision r2.
#
# These procedures only READ target memory (mem2array). They never write memory, never halt,
# reset or resume the target and never change the PWM state. Safe while the firmware runs.
#
# Usage (OpenOCD telnet):  script <path>/s4_read.tcl
#                          s4_id ; s4_status ; s4_adc ; s4_debug ; s4_mbox ; s4_dump <block>
# Addresses: Stage 4 interface version 1 (p2_s4_bench_fw / p2_s4_integration_fw), from the ELF
# symbol table (results/s4_final_build/p2_s4_integration_fw.symbols.txt). s4_id first: every
# command refuses to decode an image without the Stage 4 magic.
#
# r2 changes (2026-12-16):
#  - OpenOCD's Jim Tcl keeps a backslash-newline inside a BRACED LIST as an extra list element.
#    r1 used that in the s4_debug name list (3x) and in S4_RES_NAMES (1x): labels and result
#    names were shifted. All name lists are now plain multi-line braced lists (no backslashes),
#    and their lengths are checked against the C structures when this file is loaded.
#  - Coherence: the firmware seqlock is correct, but at 2 MHz SWD a block read takes longer than
#    the update interval (g_s4_status is republished by every main-loop pass; the ADC snapshot
#    every 100 us), so an atomic read is rarely possible without halting (not done here).
#    s4_snapshot tries S4_SNAP_TRIES reads; if none is coherent it reads the block twice more and
#    reports which words changed between those two reads. Output then says NOT ATOMIC.

set S4_STATUS 0x20000020
set S4_CMD    0x200000C8
set S4_ADC    0x200000F0
set S4_DEBUG  0x20000158
set S4_MAGIC  0x53344657
set S4_SNAP_TRIES 20

# Word names in memory order (src/s4/s4_iface.h). One name per word.
set S4_STATUS_FIELDS {
    magic seq_begin iface_version fw_version profile caps ol_duty_max_x1e4 init_err
    reset_flags mode_req mode run_state conv_state vset_req_mv vref_mv duty_req_x1e4
    duty_x1e4 ccr1 vin_mv vout_meas_mv vout_load_mv iout_ma meas_status fault_latched
    fault_present fault_primary clear_blockers comp1 bif moe stop_reason run_ms
    isr_count isr_cycles_max isr_cycles_last halt_reason isr_stall last_cmd last_arg last_result
    last_detail seq_end
}
set S4_ADC_SNAP_FIELDS { seq_begin raw_iamp raw_vout raw_vin sample_count seq_end }
set S4_ADC_CAL_FIELDS { cal_valid vrefint_cal vrefint_avg_x100 vrefp_mv dac_code iamp_zero_x100 offset_ua }
set S4_ADC_MON_FIELDS {
    mon_seq_begin mon_n mon_iamp_min mon_iamp_max mon_iamp_sum mon_vout_min mon_vout_max
    mon_vout_sum mon_vin_min mon_vin_max mon_vin_sum mon_windows mon_seq_end
}
set S4_DEBUG_FIELDS {
    conv_status conv_errors output_losses internal_stops stale_discards deferred_cmds
    preempted_cmds sw_off_isr sw_off_main b1_presses seq_errors ol_timeouts
    bench_timeouts vin_interlock_exits isr_max_off isr_max_enable isr_max_update
    tel_retries invariant_errors wdg_enabled
}
set S4_MBOX_FIELDS { seq_req cmd arg stop seq_ack result detail done_cmd done_arg stop_count }

set S4_MODE_NAMES  { OFF ADC_MONITOR OPEN_LOOP CLOSED_LOOP BENCH_PWM FAULT }
set S4_RUN_NAMES   { IDLE RAMP STEADY }
set S4_CONV_NAMES  { OFF SOFT_START RUN FAULT }
set S4_STOP_NAMES  { NONE CMD FAULT TIMEOUT OUTPUT_LOST VIN_INTERLOCK }
set S4_FAULT_NAMES { NONE INPUT MEAS HW_OC OUT_OV TRACK_OV OUT_OC VIN_OV VIN_UV NO_OUTPUT }
set S4_RES_NAMES {
    NONE ACCEPTED REJ_STATE REJ_PARAM REJ_VIN REJ_FAULT REJ_UNSAFE NOT_EXECUTED
    UNKNOWN STALE REJ_MODE REJ_CAPABILITY PREEMPTED SEQ_ERROR REJ_INTERLOCK
}

# Load-time self-check against the C layouts (sizes from the ELF: 0xA8, 0x68, 0x50, 0x28 bytes).
foreach {lst want} {S4_STATUS_FIELDS 42 S4_ADC_SNAP_FIELDS 6 S4_ADC_CAL_FIELDS 7 S4_ADC_MON_FIELDS 13 S4_DEBUG_FIELDS 20 S4_MBOX_FIELDS 10 S4_MODE_NAMES 6 S4_RUN_NAMES 3 S4_CONV_NAMES 4 S4_STOP_NAMES 6 S4_FAULT_NAMES 10 S4_RES_NAMES 15} {
    set got [llength [set $lst]]
    if {$got != $want} {
        error "s4_read.tcl: $lst has $got entries, expected $want - script NOT loaded correctly"
    }
}

proc s4_words {addr n} {
    mem2array w 32 $addr $n
    set out {}
    for {set i 0} {$i < $n} {incr i} {
        lappend out $w($i)
    }
    return $out
}

proc s4_s32 {v} {
    if {$v >= 0x80000000} { return [expr {$v - 0x100000000}] }
    return $v
}

proc s4_check_magic {} {
    set m [lindex [s4_words $::S4_STATUS 1] 0]
    if {$m != $::S4_MAGIC} {
        echo [format "NOT A STAGE 4 IMAGE (magic 0x%08x at 0x%08x); nothing decoded" $m $::S4_STATUS]
        return 0
    }
    return 1
}

proc s4_name {names v} {
    if {$v < [llength $names]} { return [lindex $names $v] }
    return "?($v)"
}

# Seqlock snapshot of n words at addr (word ib = seq_begin, written last; word ie = seq_end,
# written first). Returns {coherent tries words changed}:
#   coherent 1: one read had seq_begin == seq_end (atomic with respect to the writer).
#   coherent 0: no coherent read in S4_SNAP_TRIES tries; words = the later of two extra
#               back-to-back reads; changed = word indices that differ between those two reads
#               (excluding the seq words). Unchanged words were stable across both reads.
proc s4_snapshot {addr n ib ie} {
    for {set t 1} {$t <= $::S4_SNAP_TRIES} {incr t} {
        set w [s4_words $addr $n]
        if {[lindex $w $ib] == [lindex $w $ie]} {
            return [list 1 $t $w {}]
        }
    }
    set a [s4_words $addr $n]
    set b [s4_words $addr $n]
    set changed {}
    for {set i 0} {$i < $n} {incr i} {
        if {$i != $ib && $i != $ie && [lindex $a $i] != [lindex $b $i]} {
            lappend changed $i
        }
    }
    return [list 0 $::S4_SNAP_TRIES $b $changed]
}

# Prints the coherence verdict of an s4_snapshot result (names = word names of that block,
# ib = index of its seq_begin word).
proc s4_report_snapshot {label snap names ib} {
    set coherent [lindex $snap 0]
    set tries [lindex $snap 1]
    set w [lindex $snap 2]
    set changed [lindex $snap 3]
    if {$coherent} {
        echo [format "%s: COHERENT (seq %d, read %d of %d)" $label [lindex $w $ib] $tries $::S4_SNAP_TRIES]
        return
    }
    echo [format "%s: NOT ATOMIC - no coherent read in %d tries (block updates faster than the SWD read)." $label $tries]
    if {[llength $changed] == 0} {
        echo "  All data words were identical in two consecutive reads (stable values; still not an atomic snapshot)."
    } else {
        set txt ""
        foreach i $changed {
            append txt [format " %s(+0x%02X)" [lindex $names $i] [expr {4 * $i}]]
        }
        echo "  Changed between two consecutive reads, may mix ticks:$txt"
        echo "  All other data words were identical in both reads."
    }
}

proc s4_id {} {
    if {![s4_check_magic]} { return }
    set w [s4_words $::S4_STATUS 9]
    set prof [lindex $w 4]
    set pname "?"
    if {$prof == 1} {
        set pname "BENCH - isolated NUCLEO only"
    } elseif {$prof == 2} {
        set pname "INTEGRATION"
    }
    echo [format "magic 0x%08x  iface %d  fw 0x%08x  profile %d (%s)" [lindex $w 0] [lindex $w 2] [lindex $w 3] $prof $pname]
    echo [format "caps 0x%02x  ol_duty_max %d (x1e-4)  init_err 0x%x  reset_flags 0x%08x" [lindex $w 5] [lindex $w 6] [lindex $w 7] [lindex $w 8]]
    set c [lindex $w 5]
    echo [format "caps: ADC_MONITOR=%d OPEN_LOOP=%d CLOSED_LOOP=%d VSET_8V=%d BENCH_PWM=%d" [expr {$c & 1}] [expr {($c >> 1) & 1}] [expr {($c >> 2) & 1}] [expr {($c >> 3) & 1}] [expr {($c >> 4) & 1}]]
}

proc s4_status {} {
    if {![s4_check_magic]} { return }
    set snap [s4_snapshot $::S4_STATUS 42 1 41]
    set w [lindex $snap 2]
    s4_report_snapshot "g_s4_status" $snap $::S4_STATUS_FIELDS 1
    set mode_req [s4_name $::S4_MODE_NAMES [lindex $w 9]]
    set mode [s4_name $::S4_MODE_NAMES [lindex $w 10]]
    set run [s4_name $::S4_RUN_NAMES [lindex $w 11]]
    set conv [s4_name $::S4_CONV_NAMES [lindex $w 12]]
    set stop [s4_name $::S4_STOP_NAMES [lindex $w 30]]
    echo [format "init_err 0x%x  mode_req %s  mode %s  run %s  conv %s  stop_reason %s  run_ms %d" [lindex $w 7] $mode_req $mode $run $conv $stop [lindex $w 31]]
    echo [format "vset_req %d mV  vref %d mV  duty_req %d  duty %d (x1e-4)  ccr1 %d" [lindex $w 13] [s4_s32 [lindex $w 14]] [lindex $w 15] [lindex $w 16] [lindex $w 17]]
    echo [format "vin %d mV  vout_meas %d mV  vout_load %d mV  iout %d mA  meas_status %d" [s4_s32 [lindex $w 18]] [s4_s32 [lindex $w 19]] [s4_s32 [lindex $w 20]] [s4_s32 [lindex $w 21]] [lindex $w 22]]
    set prim [s4_name $::S4_FAULT_NAMES [lindex $w 25]]
    echo [format "fault latched 0x%03x  present 0x%03x  primary %s  clear_blockers 0x%02x" [lindex $w 23] [lindex $w 24] $prim [lindex $w 26]]
    echo [format "COMP1 %d  BIF %d  MOE %d  isr_count %d  isr_cycles max %d last %d (limit 3400)  halt %d  isr_stall %d" [lindex $w 27] [lindex $w 28] [lindex $w 29] [lindex $w 32] [lindex $w 33] [lindex $w 34] [lindex $w 35] [lindex $w 36]]
    set res [s4_name $::S4_RES_NAMES [lindex $w 39]]
    echo [format "last cmd %d arg %d -> %s detail 0x%x" [lindex $w 37] [lindex $w 38] $res [lindex $w 40]]
}

proc s4_adc {} {
    if {![s4_check_magic]} { return }
    set snap [s4_snapshot $::S4_ADC 6 0 5]
    set w [lindex $snap 2]
    s4_report_snapshot "g_s4_adc raw" $snap $::S4_ADC_SNAP_FIELDS 0
    echo [format "raw (counts at measured VREF+): iamp %d  vout %d  vin %d  samples %d" [lindex $w 1] [lindex $w 2] [lindex $w 3] [lindex $w 4]]
    # Calibration words are written once by main before the ISR starts (static afterwards).
    set c [s4_words [expr {$::S4_ADC + 0x18}] 7]
    echo [format "cal_valid %d  vrefint_cal %d  vrefint_avg %d (x0.01)  vrefp %d mV" [lindex $c 0] [lindex $c 1] [lindex $c 2] [lindex $c 3]]
    echo [format "dac_code %d  iamp_zero %d (x0.01 counts)  offset %d uA" [lindex $c 4] [lindex $c 5] [s4_s32 [lindex $c 6]]]
    set msnap [s4_snapshot [expr {$::S4_ADC + 0x34}] 13 0 12]
    set m [lindex $msnap 2]
    set n [lindex $m 1]
    if {$n == 0} {
        echo "ADC_MONITOR: no window yet (only filled in mode ADC_MONITOR)"
        return
    }
    s4_report_snapshot "ADC_MONITOR window" $msnap $::S4_ADC_MON_FIELDS 0
    echo [format "window n=%d (windows %d): iamp min %d max %d mean %.2f" $n [lindex $m 11] [lindex $m 2] [lindex $m 3] [expr {double([lindex $m 4]) / $n}]]
    echo [format "vout min %d max %d mean %.2f | vin min %d max %d mean %.2f" [lindex $m 5] [lindex $m 6] [expr {double([lindex $m 7]) / $n}] [lindex $m 8] [lindex $m 9] [expr {double([lindex $m 10]) / $n}]]
}

proc s4_debug {} {
    if {![s4_check_magic]} { return }
    set w [s4_words $::S4_DEBUG 20]
    for {set i 0} {$i < 20} {incr i} {
        echo [format "+0x%02X %-20s %d" [expr {4 * $i}] [lindex $::S4_DEBUG_FIELDS $i] [lindex $w $i]]
    }
}

proc s4_mbox {} {
    if {![s4_check_magic]} { return }
    set w [s4_words $::S4_CMD 10]
    set res [s4_name $::S4_RES_NAMES [lindex $w 5]]
    echo [format "seq_req %d cmd %d arg %d stop %d | seq_ack %d result %s detail 0x%x" [lindex $w 0] [lindex $w 1] [lindex $w 2] [lindex $w 3] [lindex $w 4] $res [lindex $w 6]]
    echo [format "done_cmd %d done_arg %d | stop_count %d" [lindex $w 7] [lindex $w 8] [lindex $w 9]]
}

# Labelled raw dump of one block (one plain read, no coherence check): status | adc | debug | mbox.
# Use it to cross-check the decoders against 'mdw'.
proc s4_dump {block} {
    if {![s4_check_magic]} { return }
    if {$block eq "status"} {
        set addr $::S4_STATUS
        set names $::S4_STATUS_FIELDS
    } elseif {$block eq "adc"} {
        set addr $::S4_ADC
        set names [concat $::S4_ADC_SNAP_FIELDS $::S4_ADC_CAL_FIELDS $::S4_ADC_MON_FIELDS]
    } elseif {$block eq "debug"} {
        set addr $::S4_DEBUG
        set names $::S4_DEBUG_FIELDS
    } elseif {$block eq "mbox"} {
        set addr $::S4_CMD
        set names $::S4_MBOX_FIELDS
    } else {
        echo "usage: s4_dump status|adc|debug|mbox"
        return
    }
    set n [llength $names]
    set w [s4_words $addr $n]
    for {set i 0} {$i < $n} {incr i} {
        echo [format "0x%08x +0x%02X %-18s 0x%08x %d" [expr {$addr + 4 * $i}] [expr {4 * $i}] [lindex $names $i] [lindex $w $i] [lindex $w $i]]
    }
}

echo "s4_read.tcl r2 loaded (read-only): s4_id s4_status s4_adc s4_debug s4_mbox s4_dump"
