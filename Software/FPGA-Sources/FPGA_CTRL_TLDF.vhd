-- Copyright (C) 2020  Intel Corporation. All rights reserved.
-- Your use of Intel Corporation's design tools, logic functions 
-- and other software and tools, and any partner logic 
-- functions, and any output files from any of the foregoing 
-- (including device programming or simulation files), and any 
-- associated documentation or information are expressly subject 
-- to the terms and conditions of the Intel Program License 
-- Subscription Agreement, the Intel Quartus Prime License Agreement,
-- the Intel FPGA IP License Agreement, or other applicable license
-- agreement, including, without limitation, that your use is for
-- the sole purpose of programming logic devices manufactured by
-- Intel and sold by Intel or its authorized distributors.  Please
-- refer to the applicable agreement for further details, at
-- https://fpgasoftware.intel.com/eula.

library ieee;
use ieee.std_logic_1164.all;
library altera;
use altera.altera_syn_attributes.all;

--!
-- \brief Quartus-generated top-level wrapper for the Mark III FPGA controller.
-- \details
-- This entity is the physical pin container for the FPGA-CTRL-01 implementation.
-- It exposes clock, AD5355/ADF5355, AD9957, MAX, SDRAM, IRQ, LED, and reset
-- interfaces to the Quartus Block Editor.  The \c ppl_type architecture is
-- currently reserved for generated component instantiation placeholders and
-- should be populated from the accompanying block design.
--
-- The intended theory of operation is to bridge the host/CPU-side control
-- signals to the RF synthesizer, DDS, memory, SPI, and status peripherals.
-- Most \c *_CPU signals represent host-control paths, while signals without
-- the \c CPU suffix are the corresponding device-facing or physical FPGA pins.
--
entity FPGA_CTRL_TLDF is
	port
	(
-- {ALTERA_IO_BEGIN} DO NOT REMOVE THIS LINE!

		--! Differential crystal clock input; \c inclk0n is the negative phase.
		inclk0n : in std_logic;
		--! Differential crystal clock input; positive phase.
		inclk0 : in std_logic;
		--! Active reset control for the AD9957 DDS.
		AD9957_RESET : in std_logic;
		--! SDRAM column-address strobe, low-active.
		sdram_cas_n : in std_logic;
		--! SDRAM clock-enable output.
		sdram_cke : in std_logic;
		--! SDRAM clock output.
		SDRAM_CLK : in std_logic;
		--! SDRAM chip-select, low-active.
		sdram_cs_n : in std_logic;
		--! SDRAM upper-byte data mask.
		sdram_dqmh : in std_logic;
		--! SDRAM lower-byte data mask.
		sdram_dqml : in std_logic;
		--! SDRAM row-address strobe, low-active.
		sdram_ras_n : in std_logic;
		--! SDRAM write-enable, low-active.
		sdram_we_n : in std_logic;
		--! MAX-device chip-select input.
		MAX_CS : in std_logic;
		--! AD5355 chip-select output.
		AD5355_CS : in std_logic;
		--! AD5355 latch-enable output.
		AD5355_LE : in std_logic;
		--! AD5355 serial-MOSI output.
		AD5355_MOSI : in std_logic;
		--! AD5355 serial-clock output.
		AD5355_SCK : in std_logic;
		--! AD5355 mux control output.
		AD5355_MUX_CPU : in std_logic;
		--! MAX-device serial-MISO input.
		MAX_MISO : in std_logic;
		--! MAX-device serial-MOSI input.
		MAX_MOSI : in std_logic;
		--! MAX-device serial-clock input.
		MAX_SCK : in std_logic;
		--! ADF5355 chip-select control from the CPU.
		ADF5355_CS_CPU : in std_logic;
		--! ADF5355 latch-enable control from the CPU.
		ADF5355_LE_CPU : in std_logic;
		--! ADF5355 mux input.
		ADF5355_MUX : in std_logic;
		--! AD9957 reset control from the CPU.
		AD9957_RESET_CPU : in std_logic;
		--! AD9957 serial-clock output.
		AD9957_SCK : in std_logic;
		--! AD9957 serial-MISO input.
		AD9957_MISO : in std_logic;
		--! AD9957 serial-MOSI output.
		AD9957_MOSI : in std_logic;
		--! AD9957 profile 0 select.
		AD9957_P0 : in std_logic;
		--! AD9957 profile 1 select.
		AD9957_P1 : in std_logic;
		--! AD9957 profile 2 select.
		AD9957_P2 : in std_logic;
		--! AD9957 chip-select output.
		AD9957_CS : in std_logic;
		--! AD9957 chip-select control from the CPU.
		AD9957_CS_CPU : in std_logic;
		--! AD9957 I/O update output.
		AD9957_IOUP : in std_logic;
		--! AD9957 I/O update control from the CPU.
		AD9957_IOUP_CPU : in std_logic;
		--! AD9957 OSK control output.
		AD9957_CCI_OSK : in std_logic;
		--! AD9957 temperature-diode return or status input.
		AD9957_CCI_RT : in std_logic;
		--! AD9957 overflow status input.
		AD9957_CCI_OVFL : in std_logic;
		--! AD9957 parallel data clock input.
		AD9957_PDCLK : in std_logic;
		--! AD9957 synchronization-clock input.
		AD9957_SYNC_CLK : in std_logic;
		--! FPGA interrupt output to the host.
		FPGA_IRQ : in std_logic;
		--! FPGA status LED output.
		FPGA_LED1 : in std_logic;
		--! AD9957 I/O reset output.
		AD9957_IO_RST : in std_logic;
		--! AD9957 I/O reset control from the CPU.
		AD9957_IO_RST_CPU : in std_logic;
		--! AD9957 transmit-enable or frame-sync output.
		AD9957_TXENABLE : in std_logic;
		--! SDRAM row/column address bus.
		sdram_a : in std_logic_vector(0 to 12);
		--! SDRAM bank-address bus.
		sdram_ba : in std_logic_vector(0 to 1);
		--! SDRAM bidirectional 16-bit data bus.
		sdram_dq : in std_logic_vector(0 to 15);
		--! AD9957 18-bit parallel data bus.
		AD9957_DATA : in std_logic_vector(0 to 17)
-- {ALTERA_IO_END} DO NOT REMOVE THIS LINE!

	);

-- {ALTERA_ATTRIBUTE_BEGIN} DO NOT REMOVE THIS LINE!
-- {ALTERA_ATTRIBUTE_END} DO NOT REMOVE THIS LINE!
end FPGA_CTRL_TLDF;

architecture ppl_type of FPGA_CTRL_TLDF is

-- {ALTERA_COMPONENTS_BEGIN} DO NOT REMOVE THIS LINE!
-- {ALTERA_COMPONENTS_END} DO NOT REMOVE THIS LINE!
begin
-- {ALTERA_INSTANTIATION_BEGIN} DO NOT REMOVE THIS LINE!
-- {ALTERA_INSTANTIATION_END} DO NOT REMOVE THIS LINE!

end;


