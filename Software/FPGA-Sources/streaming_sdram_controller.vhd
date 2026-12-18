--!
-- \file streaming_sdram_controller.vhd
-- \brief SDRAM controller with dedicated, stall-tolerant streaming ports.
-- \details
-- The controller separates slow host configuration from high-rate stream
-- traffic.  Read and write FIFOs decouple AD9957 timing from SDRAM command
-- latency.  Sequential read addresses keep banks and rows open and use burst
-- transfers.  Row misses activate and precharge only the affected bank.
-- \ingroup FPGA_SDRAM_Controller

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity streaming_sdram_controller is
    port (
        clk : in std_logic;
        rst : in std_logic;

        av_address       : in std_logic_vector(7 downto 0);
        av_write         : in std_logic;
        av_read          : in std_logic;
        av_writedata     : in std_logic_vector(15 downto 0);
        av_readdata      : out std_logic_vector(15 downto 0);
        av_waitrequest   : out std_logic;
        av_readdatavalid : out std_logic;

        stream_wr_addr : in std_logic_vector(23 downto 0);
        stream_wr_data : in std_logic_vector(15 downto 0);
        stream_wr_en   : in std_logic;
        stream_wr_ready: out std_logic;

        stream_rd_addr : in std_logic_vector(23 downto 0);
        stream_rd_req  : in std_logic;
        stream_rd_pop  : in std_logic;
        stream_rd_data : out std_logic_vector(15 downto 0);
        stream_rd_valid: out std_logic;
        stream_rd_ready: out std_logic;

        sdram_clk   : out std_logic;
        sdram_cke   : out std_logic;
        sdram_cs_n  : out std_logic;
        sdram_ras_n : out std_logic;
        sdram_cas_n : out std_logic;
        sdram_we_n  : out std_logic;
        sdram_ba    : out std_logic_vector(1 downto 0);
        sdram_addr  : out std_logic_vector(12 downto 0);
        sdram_dq    : inout std_logic_vector(15 downto 0)
    );
end entity;

architecture rtl of streaming_sdram_controller is
    constant FIFO_DEPTH : integer := 256;
    type fifo16_t is array(0 to FIFO_DEPTH-1) of std_logic_vector(15 downto 0);

    signal rd_fifo : fifo16_t := (others => (others => '0'));
    signal wr_fifo : fifo16_t := (others => (others => '0'));
    type addr_fifo_t is array(0 to FIFO_DEPTH-1) of std_logic_vector(23 downto 0);
    signal wr_addr_fifo : addr_fifo_t := (others => (others => '0'));
    signal rd_wr_ptr : integer range 0 to FIFO_DEPTH-1 := 0;
    signal rd_rd_ptr : integer range 0 to FIFO_DEPTH-1 := 0;
    signal rd_count  : integer range 0 to FIFO_DEPTH := 0;
    signal wr_wr_ptr : integer range 0 to FIFO_DEPTH-1 := 0;
    signal wr_rd_ptr : integer range 0 to FIFO_DEPTH-1 := 0;
    signal wr_count  : integer range 0 to FIFO_DEPTH := 0;

    type state_t is (S_RESET, S_INIT_PRECHARGE, S_INIT_REFRESH,
                     S_INIT_MODE, S_IDLE, S_ACTIVATE_ROW, S_ACTIVATE_WAIT, S_READ,
                     S_WRITE, S_PRECHARGE, S_REFRESH);
    signal state : state_t := S_RESET;

    signal init_count : unsigned(15 downto 0) := (others => '0');
    signal refresh_count : unsigned(15 downto 0) := (others => '0');
    signal cmd_count : unsigned(4 downto 0) := (others => '0');
    signal cas_count : unsigned(3 downto 0) := (others => '0');
    signal burst_count : unsigned(3 downto 0) := (others => '0');

    signal req_pending : std_logic := '0';
    signal req_read : std_logic := '0';
    signal req_addr : std_logic_vector(23 downto 0) := (others => '0');

    signal active_row_valid : std_logic_vector(3 downto 0) := (others => '0');
    type row_array_t is array(0 to 3) of std_logic_vector(11 downto 0);
    signal active_row : row_array_t := (others => (others => '0'));

    signal status_ready : std_logic := '0';
    signal rd_data_valid : std_logic := '0';
    signal av_rd_data : std_logic_vector(15 downto 0) := (others => '0');
    signal av_rd_valid : std_logic := '0';

    signal address_inflight : std_logic_vector(23 downto 0) := (others => '0');

begin
    stream_wr_ready <= '1' when wr_count < FIFO_DEPTH else '0';
    stream_rd_ready <= '1' when rd_count < FIFO_DEPTH else '0';
    av_waitrequest <= '0';

    av_register : process(clk)
    begin
        if rising_edge(clk) then
            av_rd_valid <= av_read;
            if rst = '1' then
                av_rd_data <= (others => '0');
            else
                if av_read = '1' then
                    case av_address is
                        when x"00" => av_rd_data <= x"000" & "00" & status_ready & rd_count(7);
                        when x"01" => av_rd_data <= std_logic_vector(to_unsigned(rd_count, 16));
                        when x"02" => av_rd_data <= std_logic_vector(to_unsigned(wr_count, 16));
                        when others => av_rd_data <= (others => '0');
                    end case;
                elsif av_write = '1' and av_address = x"10" then
                    av_rd_data <= av_writedata;
                end if;
            end if;
        end if;
    end process;

    av_readdata <= av_rd_data;
    av_readdatavalid <= av_rd_valid;

    stream_read_fifo : process(clk)
    begin
        if rising_edge(clk) then
            if rst = '1' then
                rd_wr_ptr <= 0;
                rd_rd_ptr <= 0;
                rd_count <= 0;
            else
                if rd_data_valid = '1' and rd_count < FIFO_DEPTH then
                    rd_fifo(rd_wr_ptr) <= sdram_dq;
                    rd_wr_ptr <= (rd_wr_ptr + 1) mod FIFO_DEPTH;
                    if stream_rd_pop = '1' and rd_count > 0 then
                        rd_count <= rd_count;
                        rd_rd_ptr <= (rd_rd_ptr + 1) mod FIFO_DEPTH;
                    else
                        rd_count <= rd_count + 1;
                    end if;
                elsif stream_rd_pop = '1' and rd_count > 0 then
                    rd_rd_ptr <= (rd_rd_ptr + 1) mod FIFO_DEPTH;
                    rd_count <= rd_count - 1;
                end if;
                if stream_rd_ready = '1' and stream_rd_req = '1' and req_pending = '0' then
                    req_addr <= stream_rd_addr;
                    req_read <= '1';
                    req_pending <= '1';
                end if;
            end if;
        end if;
    end process;

    stream_rd_data <= rd_fifo(rd_rd_ptr);
    stream_rd_valid <= '1' when rd_count > 0 else '0';

    stream_write_fifo : process(clk)
    begin
        if rising_edge(clk) then
            if rst = '1' then
                wr_wr_ptr <= 0;
                wr_rd_ptr <= 0;
                wr_count <= 0;
            else
                if stream_wr_en = '1' and wr_count < FIFO_DEPTH then
                    wr_fifo(wr_wr_ptr) <= stream_wr_data;
                    wr_addr_fifo(wr_wr_ptr) <= stream_wr_addr;
                    wr_wr_ptr <= (wr_wr_ptr + 1) mod FIFO_DEPTH;
                    wr_count <= wr_count + 1;
                end if;
            end if;
        end if;
    end process;

    sdram_control : process(clk)
        variable bank : integer;
        variable row : std_logic_vector(11 downto 0);
    begin
        if rising_edge(clk) then
            sdram_clk <= clk;
            sdram_cke <= '1';
            sdram_cs_n <= '0';
            sdram_ras_n <= '1';
            sdram_cas_n <= '1';
            sdram_we_n <= '1';
            sdram_ba <= (others => '0');
            sdram_addr <= (others => '0');
            sdram_dq <= (others => 'Z');
            rd_data_valid <= '0';

            if rst = '1' then
                state <= S_RESET;
                init_count <= (others => '0');
                refresh_count <= (others => '0');
                status_ready <= '0';
                active_row_valid <= (others => '0');
                req_pending <= '0';
            else
                case state is
                    when S_RESET =>
                        status_ready <= '0';
                        sdram_cke <= '0';
                        init_count <= init_count + 1;
                        if init_count >= 200 then
                            sdram_cke <= '1';
                            state <= S_INIT_PRECHARGE;
                        end if;

                    when S_INIT_PRECHARGE =>
                        sdram_ras_n <= '0';
                        sdram_we_n <= '0';
                        sdram_ba <= "00";
                        sdram_addr(10) <= '1';
                        cmd_count <= (others => '0');
                        state <= S_INIT_REFRESH;

                    when S_INIT_REFRESH =>
                        sdram_ras_n <= '0';
                        sdram_cas_n <= '0';
                        cmd_count <= cmd_count + 1;
                        if cmd_count >= 7 then
                            state <= S_INIT_MODE;
                        end if;

                    when S_INIT_MODE =>
                        sdram_ba <= "00";
                        sdram_addr <= "0000000100100";
                        sdram_ras_n <= '0';
                        sdram_cas_n <= '0';
                        sdram_we_n <= '0';
                        state <= S_IDLE;

                    when S_IDLE =>
                        status_ready <= '1';
                        refresh_count <= refresh_count + 1;
                        if refresh_count >= 7800 then
                            refresh_count <= (others => '0');
                            state <= S_REFRESH;
                        elsif req_pending = '1' then
                            address_inflight <= req_addr;
                            bank := to_integer(unsigned(req_addr(11 downto 10)));
                            row := req_addr(23 downto 12);
                            sdram_ba <= req_addr(11 downto 10);
                            if active_row_valid(bank) = '1' and active_row(bank) = row then
                                if req_read = '1' then
                                    sdram_addr(9 downto 0) <= req_addr(9 downto 0);
                                    sdram_cas_n <= '0';
                                    sdram_addr(10) <= '0';
                                    burst_count <= (others => '0');
                                    cas_count <= "0010";
                                    state <= S_READ;
                                    req_pending <= '0';
                                elsif wr_count > 0 then
                                    sdram_addr(9 downto 0) <= req_addr(9 downto 0);
                                    sdram_cas_n <= '0';
                                    sdram_we_n <= '0';
                                    sdram_addr(10) <= '0';
                                    burst_count <= (others => '0');
                                    state <= S_WRITE;
                                    req_pending <= '0';
                                end if;
                            else
                                if active_row_valid(bank) = '1' then
                                    sdram_ba <= req_addr(11 downto 10);
                                    sdram_addr(10) <= '1';
                                    sdram_ras_n <= '0';
                                    sdram_we_n <= '0';
                                    active_row_valid(bank) <= '0';
                                    state <= S_PRECHARGE;
                                else
                                    sdram_ba <= req_addr(11 downto 10);
                                    active_row(bank) <= row;
                                    active_row_valid(bank) <= '1';
                                    state <= S_ACTIVATE_ROW;
                                end if;
                            end if;
                        elsif wr_count > 0 then
                            req_read <= '0';
                            req_addr <= wr_addr_fifo(wr_rd_ptr);
                            req_pending <= '1';
                        end if;

                    when S_ACTIVATE_ROW =>
                        bank := to_integer(unsigned(address_inflight(11 downto 10)));
                        sdram_ba <= address_inflight(11 downto 10);
                        sdram_addr <= "0" & address_inflight(23 downto 12);
                        sdram_ras_n <= '0';
                        state <= S_ACTIVATE_WAIT;

                    when S_ACTIVATE_WAIT =>
                        bank := to_integer(unsigned(address_inflight(11 downto 10)));
                        sdram_ba <= address_inflight(11 downto 10);
                        sdram_addr(9 downto 0) <= address_inflight(9 downto 0);
                        sdram_cas_n <= '0';
                        if req_read = '1' then
                            burst_count <= (others => '0');
                            cas_count <= "0010";
                            state <= S_READ;
                        else
                            sdram_we_n <= '0';
                            burst_count <= (others => '0');
                            state <= S_WRITE;
                        end if;

                    when S_READ =>
                        cas_count <= cas_count - 1 when cas_count > 0 else cas_count;
                        if cas_count = 0 then
                            rd_data_valid <= '1';
                            burst_count <= burst_count + 1;
                            if burst_count >= 7 then
                                state <= S_IDLE;
                            end if;
                        end if;

                    when S_WRITE =>
                        sdram_dq <= wr_fifo(wr_rd_ptr);
                        burst_count <= burst_count + 1;
                        if burst_count = 0 then
                            wr_rd_ptr <= (wr_rd_ptr + 1) mod FIFO_DEPTH;
                            wr_count <= wr_count - 1;
                        elsif burst_count < 7 then
                            wr_rd_ptr <= (wr_rd_ptr + 1) mod FIFO_DEPTH;
                            wr_count <= wr_count - 1;
                        else
                            state <= S_IDLE;
                        end if;

                    when S_PRECHARGE =>
                        sdram_addr(10) <= '1';
                        sdram_ras_n <= '0';
                        sdram_we_n <= '0';
                        sdram_ba <= address_inflight(11 downto 10);
                        cmd_count <= cmd_count + 1;
                        if cmd_count >= 2 then
                            cmd_count <= (others => '0');
                            state <= S_ACTIVATE_ROW;
                        end if;

                    when S_REFRESH =>
                        sdram_ras_n <= '0';
                        sdram_cas_n <= '0';
                        cmd_count <= cmd_count + 1;
                        if cmd_count >= 7 then
                            active_row_valid <= (others => '0');
                            state <= S_IDLE;
                        end if;
                end case;
            end if;
        end if;
    end process;
end architecture;
