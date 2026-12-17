# lte20: the 20 MHz cell (100 PRB, menuconfig "LTE 20 MHz cell"). Receive side: lte20_front/pdcch/pdsch/rx;
# send side: lte20_ul.
set(tp ${CMAKE_CURRENT_LIST_DIR}/../../third_party)
set(rx_srcs "lte20_front.c" "lte20_pdcch.c" "lte20_pdsch.c" "lte20_rx.c")
set(tx_srcs "lte20_ul.c")
# The cell's tables (l20_tables.h, prach20.bin): those of CONFIG_LTE_CELL_DIR (a lab build's private/lab_cell),
# else the example cell's here.
set(cell)
set(prach "prach20.bin")
if(CONFIG_LTE_CELL_DIR)
  set(cell "${CMAKE_CURRENT_LIST_DIR}/../../${CONFIG_LTE_CELL_DIR}")
  set(prach "${cell}/prach20.bin")
endif()
idf_component_register(SRCS ${rx_srcs} "lte20_pie.S" ${tx_srcs}
                       INCLUDE_DIRS "include"
                       PRIV_INCLUDE_DIRS ${cell} "." "../lte_phy" "../lte_ue" "${tp}/srsran/include"
                       REQUIRES esp_sdr sdr_os lte_phy lte_ue)
target_compile_options(${COMPONENT_LIB} PRIVATE -fno-strict-aliasing)
# The hot paths at -O2 (the image builds at -Os).
set_source_files_properties(${rx_srcs} PROPERTIES COMPILE_OPTIONS "-O2;-fcx-limited-range;-fno-math-errno" COMPILE_DEFINITIONS "_GNU_SOURCE")
# The PRACH waveforms (DAC words, little-endian uint32).
target_add_binary_data(${COMPONENT_LIB} "${prach}" BINARY ALIGN 4)
