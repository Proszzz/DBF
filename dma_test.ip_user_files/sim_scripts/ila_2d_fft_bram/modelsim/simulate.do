onbreak {quit -f}
onerror {quit -f}

vsim -voptargs="+acc" -t 1ps -L xilinx_vip -L xil_defaultlib -L xpm -L xilinx_vip -L unisims_ver -L unimacro_ver -L secureip -lib xil_defaultlib xil_defaultlib.ila_2d_fft_bram xil_defaultlib.glbl

do {wave.do}

view wave
view structure
view signals

do {ila_2d_fft_bram.udo}

run -all

quit -force
