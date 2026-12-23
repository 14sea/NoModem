# SPDX-License-Identifier: AGPL-3.0-or-later
# NoModem's LTE cell scanner for the ESP32-C5. main/CMakeLists.txt includes this file for -DNOMODEM_SCAN=ON.
if(NOT IDF_TARGET STREQUAL "esp32c5")
    message(FATAL_ERROR "NOMODEM_SCAN is only for the esp32c5 target")
endif()
set(nomodem "nomodem")
set(lte "${nomodem}/lte")
list(APPEND sources "${nomodem}/pss.c" "${nomodem}/sss.c" "${nomodem}/synth.c" "${nomodem}/nm_port.c"
    "${nomodem}/nm_fft.c")

# The MIB and SIB1: NoModem's LTE decoder (lte/up) with a front end for the C5. No transmit code among these files.
set(lte_sources "${lte}/nl_front.c" "${lte}/nl_mib.c" "${lte}/nl_vec.c")
foreach(file lte20_pdsch sequence crc cbsegm tc_interl_lte turbodecoder turbodecoder_gen ra cell_regs sib1)
    list(APPEND lte_sources "${lte}/up/${file}.c")
endforeach()
list(APPEND sources ${lte_sources})
list(APPEND target_includes "${nomodem}" "${lte}" "${lte}/compat")
list(APPEND probes NOMODEM_SCAN) # defines NOMODEM_SCAN=1

set_source_files_properties(${lte_sources} PROPERTIES
    INCLUDE_DIRECTORIES "${CMAKE_CURRENT_LIST_DIR}/lte/up"
    COMPILE_OPTIONS "-ffast-math;-fno-strict-aliasing;-DCONFIG_LTE_PHY_ANY_CELL=1;-Wno-format;-Wno-sign-compare"
)
set_property(SOURCE ${lte_sources} APPEND PROPERTY
    COMPILE_OPTIONS "-Wno-unused-function;-Wno-unused-variable;-Wno-comment")
# The 6 KB of scratch in cell_regs.c come from the turbo decoder's memory, not from the heap.
set_property(SOURCE "${lte}/up/cell_regs.c" APPEND PROPERTY
    COMPILE_OPTIONS "-Dmalloc=nl_malloc;-Dcalloc=nl_calloc;-Dfree=nl_free;-include;stdlib.h")
# The buffers of pss.c go to the reserved SRAM (nm_port.c), not to the heap.
set_source_files_properties("${nomodem}/pss.c" PROPERTIES
    COMPILE_OPTIONS "-Daligned_alloc=nm_aligned_alloc;-Dfree=nm_free")
