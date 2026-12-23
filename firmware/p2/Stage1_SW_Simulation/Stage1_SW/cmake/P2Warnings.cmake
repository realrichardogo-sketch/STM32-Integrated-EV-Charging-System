# Strict warning set shared by the host (gcc) and the Cortex-M4F (arm-none-eabi-gcc) builds.
# Every target in this project calls p2_set_warnings(<target>).
#
#  -Wconversion / -Wsign-conversion : no implicit narrowing (float<->int, signedness)
#  -Wdouble-promotion               : the STM32G474 FPU is single precision; any silent float->double
#                                     promotion would become slow soft-float code on the MCU
#  -Wfloat-equal                    : exact float comparisons must be written deliberately
#  -Wmissing-prototypes etc.        : every external function has a header prototype
function(p2_set_warnings target)
  target_compile_options(${target} PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Wconversion
    -Wsign-conversion
    -Wdouble-promotion
    -Wfloat-equal
    -Wfloat-conversion
    -Wshadow
    -Wcast-qual
    -Wcast-align
    -Wstrict-prototypes
    -Wmissing-prototypes
    -Wold-style-definition
    -Wundef
    -Wformat=2
    -Wswitch-enum
    -Wvla
    -Wredundant-decls
    -Wnull-dereference
    -fno-common
    -Werror
  )
endfunction()
