#
# cheetah_size.py - compiler options that make the Cheetah V3 firmware smaller (-2.0 KB).
#
# With -flto the machine code is generated when linking, so the options must be given to
# the linker call too (PlatformIO passes build_flags only to the compiler).
# Each one was measured: other "size" options (-flto-partition=one, -fno-ivopts,
# -fno-gcse, -fno-inline-small-functions, -fno-split-wide-types) make it larger.
#
Import("env")

FLAGS = [
    "-fno-move-loop-invariants",
    "-fno-schedule-insns2",
    "-fno-jump-tables",
    "-fmerge-all-constants",
    "-fipa-pta",
    "-fno-inline-functions-called-once",
]
env.Append(CCFLAGS=FLAGS, LINKFLAGS=FLAGS)
