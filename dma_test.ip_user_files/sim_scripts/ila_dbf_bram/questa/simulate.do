onbreak {quit -f}
onerror {quit -f}

vsim -t 1ps -lib xil_defaultlib ila_dbf_bram_opt

do {wave.do}

view wave
view structure
view signals

do {ila_dbf_bram.udo}

run -all

quit -force
