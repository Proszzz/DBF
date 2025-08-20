onbreak {quit -f}
onerror {quit -f}

vsim -t 1ps -lib xil_defaultlib ila_doppler_opt

do {wave.do}

view wave
view structure
view signals

do {ila_doppler.udo}

run -all

quit -force
