--!
-- \file ad9957_interface_tb.vhd
-- \brief Behavioral testbench for the AD9957 interface block.
-- \details
-- Exercises reset, through-mode muxing, fixed-frequency register updates,
-- and SDRAM/QDUC playback start control.

library ieee;
use ieee.std_logic_1164.all;

entity ad9957_interface_tb is
end entity;

architecture tb of ad9957_interface_tb is
    signal clk : std_logic := '0';
    signal rst : std_logic := '1';

    signal av_address : std_logic_vector(7 downto 0) := (others => '0');
    signal av_write : std_logic := '0';
    signal av_read : std_logic := '0';
    signal av_writedata : std_logic_vector(15 downto 0) := (others => '0');
    signal av_readdata : std_logic_vector(15 downto 0);
    signal av_waitrequest : std_logic;
    signal av_readdatavalid : std_logic;

    signal sdram_addr : std_logic_vector(31 downto 0);
    signal sdram_re : std_logic;
    signal sdram_rdata : std_logic_vector(15 downto 0) := x"4000";
    signal sdram_rvalid : std_logic := '1';
    signal sdram_rpop : std_logic;
    signal sdram_waddr : std_logic_vector(23 downto 0);
    signal sdram_wdata : std_logic_vector(15 downto 0);
    signal sdram_wen : std_logic;
    signal sdram_wr_ready : std_logic := '1';

    signal ad9957_sck : std_logic;
    signal ad9957_mosi : std_logic;
    signal ad9957_miso : std_logic := '0';
    signal ad9957_cs_n : std_logic;
    signal ad9957_ioup : std_logic;
    signal ad9957_reset_n : std_logic;
    signal ad9957_ioreset_n : std_logic;
    signal ad9957_p0 : std_logic;
    signal ad9957_p1 : std_logic;
    signal ad9957_p2 : std_logic;
    signal ad9957_txenable : std_logic;
    signal ad9957_data : std_logic_vector(17 downto 0);
    signal ad9957_pdclk : std_logic := '0';

    signal cpu_sck : std_logic := '0';
    signal cpu_mosi : std_logic := '0';
    signal cpu_miso : std_logic;
    signal cpu_cs_n : std_logic := '1';
    signal cpu_ioup : std_logic := '0';
    signal cpu_reset : std_logic := '0';
    signal cpu_ioreset : std_logic := '0';

    constant clk_period : time := 10 ns;
begin
    clk_process : process
    begin
        clk <= '0';
        wait for clk_period / 2;
        clk <= '1';
        wait for clk_period / 2;
    end process;

    pdclk_process : process
    begin
        wait for 20 ns;
        ad9957_pdclk <= not ad9957_pdclk;
    end process;

    uut : entity work.ad9957_interface
        port map (
            clk => clk,
            rst => rst,
            av_address => av_address,
            av_write => av_write,
            av_read => av_read,
            av_writedata => av_writedata,
            av_readdata => av_readdata,
            av_waitrequest => av_waitrequest,
            av_readdatavalid => av_readdatavalid,
            sdram_addr => sdram_addr,
            sdram_re => sdram_re,
            sdram_rdata => sdram_rdata,
            sdram_rvalid => sdram_rvalid,
            sdram_rpop => sdram_rpop,
            sdram_waddr => sdram_waddr,
            sdram_wdata => sdram_wdata,
            sdram_wen => sdram_wen,
            sdram_wr_ready => sdram_wr_ready,
            ad9957_sck => ad9957_sck,
            ad9957_mosi => ad9957_mosi,
            ad9957_miso => ad9957_miso,
            ad9957_cs_n => ad9957_cs_n,
            ad9957_ioup => ad9957_ioup,
            ad9957_reset_n => ad9957_reset_n,
            ad9957_ioreset_n => ad9957_ioreset_n,
            ad9957_p0 => ad9957_p0,
            ad9957_p1 => ad9957_p1,
            ad9957_p2 => ad9957_p2,
            ad9957_txenable => ad9957_txenable,
            ad9957_data => ad9957_data,
            ad9957_pdclk => ad9957_pdclk,
            cpu_ad9957_sck => cpu_sck,
            cpu_ad9957_mosi => cpu_mosi,
            cpu_ad9957_miso => cpu_miso,
            cpu_ad9957_cs_n => cpu_cs_n,
            cpu_ad9957_ioup => cpu_ioup,
            cpu_ad9957_reset => cpu_reset,
            cpu_ad9957_ioreset => cpu_ioreset
        );

    stimulus : process
    begin
        wait for 50 ns;
        rst <= '0';

        -- Fixed-frequency mode: set 10 MHz.
        av_address <= x"03";
        av_writedata <= x"9680";
        av_write <= '1';
        wait for clk_period;
        av_address <= x"04";
        av_writedata <= x"0098";
        wait for clk_period;
        av_address <= x"00";
        av_writedata <= x"0001";
        wait for clk_period;
        av_address <= x"01";
        av_writedata <= x"0001";
        wait for clk_period;
        av_write <= '0';

        -- Arbitrary-waveform playback start and 16-bit binary16 sample.
        av_address <= x"02";
        av_writedata <= x"0005";
        av_write <= '1';
        wait for clk_period;
        av_address <= x"10";
        av_writedata <= x"0000";
        wait for clk_period;
        av_address <= x"11";
        av_writedata <= x"0000";
        wait for clk_period;
        av_address <= x"12";
        av_writedata <= x"0010";
        wait for clk_period;
        av_address <= x"13";
        av_writedata <= x"0000";
        wait for clk_period;
        av_address <= x"00";
        av_writedata <= x"0005";
        wait for clk_period;
        av_address <= x"01";
        av_writedata <= x"0001";
        wait for clk_period;
        av_write <= '0';

        wait for 500 ns;
        wait;
    end process;
end architecture;
