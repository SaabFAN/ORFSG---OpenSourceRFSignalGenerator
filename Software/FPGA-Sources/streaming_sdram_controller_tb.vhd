--!
-- \file streaming_sdram_controller_tb.vhd
-- \brief Self-checking testbench for streaming_sdram_controller.
-- \details
-- Instantiates the controller with a minimal behavioral SDRAM model and
-- verifies:
--   1. the controller completes power-up initialization and becomes ready;
--   2. a streaming write burst drives eight correctly-ordered words onto
--      sdram_dq (first beat aligned with the WRITE command) and the model
--      stores them;
--   3. a streaming read burst captures eight correctly-ordered words from
--      sdram_dq into the read FIFO (CAS-latency aligned).
-- Run with GHDL:  ghdl -a --std=08 streaming_sdram_controller.vhd
--                 ghdl -a --std=08 streaming_sdram_controller_tb.vhd
--                 ghdl -r --std=08 streaming_sdram_controller_tb --stop-time=2ms
-- \ingroup FPGA_SDRAM_Controller

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity streaming_sdram_controller_tb is
end entity;

architecture sim of streaming_sdram_controller_tb is
    --! DUT configuration under test.  The defaults match an IS42S16400J-style
    --! x16 part; change these to exercise a different chip.
    constant CLK_FREQ_HZ   : integer := 50_000_000;
    constant ROW_BITS      : integer := 12;
    constant COL_BITS      : integer := 10;
    constant BANK_BITS     : integer := 2;
    constant DATA_BITS     : integer := 16;
    constant ADDR_PINS     : integer := 13;
    constant CAS_LATENCY   : integer := 2;
    constant BURST_LENGTH  : integer := 8;

    constant CLK_PERIOD : time := 20 ns;  -- 50 MHz
    constant ADDR_BITS  : integer := ROW_BITS + BANK_BITS + COL_BITS;

    signal clk : std_logic := '0';
    signal rst : std_logic := '1';

    signal av_address       : std_logic_vector(7 downto 0) := (others => '0');
    signal av_write         : std_logic := '0';
    signal av_read          : std_logic := '0';
    signal av_writedata     : std_logic_vector(15 downto 0) := (others => '0');
    signal av_readdata      : std_logic_vector(15 downto 0);
    signal av_waitrequest   : std_logic;
    signal av_readdatavalid : std_logic;

    signal stream_wr_addr  : std_logic_vector(ADDR_BITS-1 downto 0) := (others => '0');
    signal stream_wr_data  : std_logic_vector(DATA_BITS-1 downto 0) := (others => '0');
    signal stream_wr_en    : std_logic := '0';
    signal stream_wr_ready : std_logic;

    signal stream_rd_addr  : std_logic_vector(ADDR_BITS-1 downto 0) := (others => '0');
    signal stream_rd_req   : std_logic := '0';
    signal stream_rd_pop   : std_logic := '0';
    signal stream_rd_data  : std_logic_vector(DATA_BITS-1 downto 0);
    signal stream_rd_valid : std_logic;
    signal stream_rd_ready : std_logic;

    signal sdram_clk   : std_logic;
    signal sdram_cke   : std_logic;
    signal sdram_cs_n  : std_logic;
    signal sdram_ras_n : std_logic;
    signal sdram_cas_n : std_logic;
    signal sdram_we_n  : std_logic;
    signal sdram_ba    : std_logic_vector(BANK_BITS-1 downto 0);
    signal sdram_addr  : std_logic_vector(ADDR_PINS-1 downto 0);
    signal sdram_dqml  : std_logic;
    signal sdram_dqmh  : std_logic;
    signal sdram_dq    : std_logic_vector(DATA_BITS-1 downto 0);

    -- Behavioral SDRAM model: flat 256-word memory indexed by column[7:0].
    type mem_t is array(0 to 255) of std_logic_vector(DATA_BITS-1 downto 0);
    signal mem : mem_t := (others => (others => '0'));

    -- Test data: one entry per burst beat, generated so the testbench works
    -- for any DATA_BITS / BURST_LENGTH combination.
    type data_array_t is array(0 to BURST_LENGTH-1) of std_logic_vector(DATA_BITS-1 downto 0);
    function make_test_data return data_array_t is
        variable d : data_array_t;
    begin
        for i in d'range loop
            d(i) := std_logic_vector(resize(to_unsigned(16#AAAA#, 32) + i * 16#1111#, DATA_BITS));
        end loop;
        return d;
    end function;
    constant TEST_DATA : data_array_t := make_test_data;

    signal errors : integer := 0;
begin
    clk <= not clk after CLK_PERIOD / 2;

    dut : entity work.streaming_sdram_controller
        generic map (
            CLK_FREQ_HZ  => CLK_FREQ_HZ,
            ROW_BITS     => ROW_BITS,
            COL_BITS     => COL_BITS,
            BANK_BITS    => BANK_BITS,
            DATA_BITS    => DATA_BITS,
            ADDR_PINS    => ADDR_PINS,
            CAS_LATENCY  => CAS_LATENCY,
            BURST_LENGTH => BURST_LENGTH
        )
        port map (
            clk => clk, rst => rst,
            av_address => av_address, av_write => av_write, av_read => av_read,
            av_writedata => av_writedata, av_readdata => av_readdata,
            av_waitrequest => av_waitrequest, av_readdatavalid => av_readdatavalid,
            stream_wr_addr => stream_wr_addr, stream_wr_data => stream_wr_data,
            stream_wr_en => stream_wr_en, stream_wr_ready => stream_wr_ready,
            stream_rd_addr => stream_rd_addr, stream_rd_req => stream_rd_req,
            stream_rd_pop => stream_rd_pop, stream_rd_data => stream_rd_data,
            stream_rd_valid => stream_rd_valid, stream_rd_ready => stream_rd_ready,
            sdram_clk => sdram_clk, sdram_cke => sdram_cke, sdram_cs_n => sdram_cs_n,
            sdram_ras_n => sdram_ras_n, sdram_cas_n => sdram_cas_n,
            sdram_we_n => sdram_we_n, sdram_ba => sdram_ba, sdram_addr => sdram_addr,
            sdram_dqml => sdram_dqml, sdram_dqmh => sdram_dqmh,
            sdram_dq => sdram_dq
        );

    --! \brief Minimal behavioral SDRAM model.
    --! Handles WRITE (capture 8 beats) and READ (drive 8 beats after CL=2)
    --! bursts.  ACTIVE/PRECHARGE/REFRESH are ignored (flat memory).
    sdram_model : process(clk)
        variable wr_active : boolean := false;
        variable wr_beat   : integer range 0 to BURST_LENGTH := 0;
        variable wr_base   : integer := 0;
        variable rd_active : boolean := false;
        variable rd_beat   : integer range 0 to BURST_LENGTH := 0;
        variable rd_cl     : integer range 0 to CAS_LATENCY := 0;
        variable rd_base   : integer := 0;
    begin
        if rising_edge(clk) then
            -- Default: SDRAM releases the data bus.
            sdram_dq <= (others => 'Z');

            if sdram_cke = '1' and sdram_cs_n = '0' then
                -- WRITE command or write-burst continuation.
                if sdram_ras_n = '1' and sdram_cas_n = '0' and sdram_we_n = '0'
                   and not wr_active then
                    wr_base := to_integer(unsigned(sdram_addr(7 downto 0))) mod 256;
                    mem(wr_base) <= sdram_dq;          -- beat 0 (command cycle)
                    wr_active := true;
                    wr_beat := 1;
                elsif wr_active and wr_beat < BURST_LENGTH then
                    mem((wr_base + wr_beat) mod 256) <= sdram_dq;
                    wr_beat := wr_beat + 1;
                    if wr_beat >= BURST_LENGTH then
                        wr_active := false;
                    end if;
                end if;

                -- READ command detection.
                if sdram_ras_n = '1' and sdram_cas_n = '0' and sdram_we_n = '1'
                   and not rd_active then
                    rd_base := to_integer(unsigned(sdram_addr(7 downto 0))) mod 256;
                    rd_active := true;
                    rd_beat := 0;
                    --! Drive the first beat CAS_LATENCY edges after detection.
                    rd_cl := CAS_LATENCY - 1;
                end if;

                -- READ burst drive (beat 0 appears CAS_LATENCY cycles late).
                if rd_active then
                    if rd_cl > 0 then
                        rd_cl := rd_cl - 1;
                    else
                        sdram_dq <= mem((rd_base + rd_beat) mod 256);
                        rd_beat := rd_beat + 1;
                        if rd_beat >= BURST_LENGTH then
                            rd_active := false;
                        end if;
                    end if;
                end if;
            end if;
        end if;
    end process;

    --! \brief Main stimulus and self-checking sequence.
    stim : process
        procedure check(exp, got : std_logic_vector(DATA_BITS-1 downto 0);
                       constant idx : integer; constant what : string) is
        begin
            if exp /= got then
                errors <= errors + 1;
                report "FAIL: " & what & " [" & integer'image(idx) &
                       "] expected " & to_hstring(exp) & " got " & to_hstring(got)
                    severity error;
            end if;
        end procedure;
    begin
        -- Reset.
        rst <= '1';
        wait for 10 * CLK_PERIOD;
        rst <= '0';

        -- Wait for power-up initialization to complete.  INIT_STABILIZE_CYCLES
        -- (5000) + INIT_PRECHARGE_WAIT (1000) + margin.
        wait for 7000 * CLK_PERIOD;

        -- Check the controller reports ready (status register 0x00, bit 1).
        av_address <= x"00";
        av_read <= '1';
        wait for 2 * CLK_PERIOD;
        av_read <= '0';
        wait for 2 * CLK_PERIOD;
        if av_readdata(1) /= '1' then
            errors <= errors + 1;
            report "FAIL: controller not ready after initialization" severity error;
        end if;

        --! Write test: push one burst of words, then verify the model stored
        --! them.
        for i in 0 to BURST_LENGTH-1 loop
            stream_wr_addr <= std_logic_vector(to_unsigned(i, ADDR_BITS));
            stream_wr_data <= TEST_DATA(i);
            stream_wr_en <= '1';
            wait until rising_edge(clk);
        end loop;
        stream_wr_en <= '0';
        stream_wr_addr <= (others => '0');
        stream_wr_data <= (others => '0');

        -- Wait for the write burst (and any intervening refresh) to complete.
        wait for 200 * CLK_PERIOD;

        for i in 0 to BURST_LENGTH-1 loop
            check(TEST_DATA(i), mem(i), i, "SDRAM write");
        end loop;

        --! Read test: request one burst of words from address 0, then pop
        --! and check.
        stream_rd_addr <= x"000000";
        stream_rd_req <= '1';
        wait until rising_edge(clk);
        stream_rd_req <= '0';

        -- Wait for the read burst to fill the FIFO.
        wait for 200 * CLK_PERIOD;

        for i in 0 to BURST_LENGTH-1 loop
            -- Sample at a fresh clock edge so the read pointer has settled
            -- after the previous pop.  This avoids two pitfalls: a bare
            -- "wait until stream_rd_valid = '1'" can suspend forever when the
            -- flag is already high, and reading the data on the same edge as
            -- the pop would observe the pre-increment read pointer.
            loop
                wait until rising_edge(clk);
                exit when stream_rd_valid = '1';
            end loop;
            check(TEST_DATA(i), stream_rd_data, i, "SDRAM read");
            stream_rd_pop <= '1';
            wait until rising_edge(clk);
            stream_rd_pop <= '0';
        end loop;

        -- Summary.
        if errors = 0 then
            report "TEST PASSED: all checks succeeded" severity note;
        else
            report "TEST FAILED: " & integer'image(errors) & " error(s)"
                severity failure;
        end if;
        wait;
    end process;
end architecture;