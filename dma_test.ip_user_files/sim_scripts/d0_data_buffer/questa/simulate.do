onbreak {quit -f}
onerror {quit -f}

vsim -t 1ps -lib xil_defaultlib d0_data_buffer_opt

do {wave.do}

view wave
view structure
view signals

do {d0_data_buffer.udo}

run -all

quit -force
