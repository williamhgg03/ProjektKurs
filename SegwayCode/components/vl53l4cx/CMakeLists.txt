# ST's VL53L4CX bare driver (STSW-IMG029), built as an ESP-IDF component.
#
# The vendor tree in ../STSW-IMG029 is used unmodified, so it can be swapped for a newer
# release. ST's platform layer (vl53lx_platform.c: I2C, delays, timers) is NOT compiled: it is
# empty stubs to be filled in by the integrator, and ours is written in Rust
# (src/control/tof/platform.rs) on top of the esp-idf-hal I2C driver.

set(ST "${CMAKE_CURRENT_LIST_DIR}/../STSW-IMG029/VL53L4CX_BareDriver_1.2.16.2709/BareDriver")

file(GLOB ST_CORE_SRCS "${ST}/core/src/*.c")

idf_component_register(
    SRCS ${ST_CORE_SRCS} "${ST}/platform/src/vl53lx_platform_ipp.c"
    INCLUDE_DIRS "${ST}/core/inc" "${ST}/platform/inc"
)

# Vendor code: don't fail the build on its warnings
target_compile_options(${COMPONENT_LIB} PRIVATE -w -Wno-error)
