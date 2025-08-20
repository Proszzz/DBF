onbreak {quit -f}
onerror {quit -f}

vsim -t 1ps -lib xil_defaultlib ila_2d_fft_bram_opt

do {wave.do}

view wave
view structure
view signals

do {ila_2d_fft_bram.udo}

run -all

quit -force
