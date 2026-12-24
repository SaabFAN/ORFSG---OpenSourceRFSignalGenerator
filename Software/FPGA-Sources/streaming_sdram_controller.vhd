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
    generic (
        --! \name Clock and refresh
        --! \{
        --! \brief System clock frequency in Hz.  Used to derive the refresh
        --! interval and every AC-timing wait from the actual clock.
        CLK_FREQ_HZ : integer := 50_000_000;
        --! \brief Rows per bank that must be refreshed within REFRESH_PERIOD_NS.
        --! Each auto-refresh command refreshes one row per bank, so one refresh
        --! is needed every REFRESH_PERIOD_NS / REFRESH_ROWS.
        REFRESH_ROWS : integer := 8192;
        --! \brief Refresh window in ns.  64 ms (64_000_000 ns) is typical; some
        --! industrial-grade parts require a shorter window (e.g. 32 ms).
        REFRESH_PERIOD_NS : integer := 64_000_000;
        --! \}

        --! \name Memory geometry (read these off the SDRAM datasheet)
        --! \{
        --! \brief Row-address bits, driven on A0..A[ROW_BITS-1] during ACTIVE.
        ROW_BITS : integer := 12;
        --! \brief Column-address bits, driven on A0..A[COL_BITS-1] during
        --! READ/WRITE.  Must be <= 10 because A10 is the auto-precharge bit.
        COL_BITS : integer := 10;
        --! \brief Bank-address bits, driven on BA0..BA[BANK_BITS-1].
        BANK_BITS : integer := 2;
        --! \brief Data-bus width in bits (4, 8 or 16).  The streaming ports and
        --! the data FIFOs scale with this; the Avalon status port stays 16 bits.
        DATA_BITS : integer := 16;
        --! \brief Number of physical address pins A0..A[ADDR_PINS-1].  Must be
        --! at least max(ROW_BITS, COL_BITS); the mode register uses the low bits.
        ADDR_PINS : integer := 13;
        --! \}

        --! \name Mode-register options
        --! \{
        --! \brief CAS latency in clocks (2 or 3).  Programs mode-register bits
        --! M6-M4 and sets the read-capture latency.
        CAS_LATENCY : integer := 2;
        --! \brief Burst length in words (1, 2, 4 or 8).  Programs mode-register
        --! bits M2-M0 and sets how many words one burst transfers.
        BURST_LENGTH : integer := 8;
        --! \}

        --! \name AC timing in nanoseconds (converted to clk cycles)
        --! \{
        --! \brief tRCD: ACTIVE-to-READ/WRITE delay, in ns.
        T_RCD_NS : integer := 20;
        --! \brief tRFC: refresh-cycle time, in ns.
        T_RFC_NS : integer := 60
        --! \}
    );
    port (
        clk : in std_logic;
        rst : in std_logic;

        --! \name Avalon-MM slave port (host configuration / status)
        --! \{
        av_address       : in std_logic_vector(7 downto 0);
        av_write         : in std_logic;
        av_read          : in std_logic;
        av_writedata     : in std_logic_vector(15 downto 0);
        av_readdata      : out std_logic_vector(15 downto 0);
        av_waitrequest   : out std_logic;
        av_readdatavalid : out std_logic;
        --! \}

        --! \name Streaming write port (host -> SDRAM)
        --! \{
        stream_wr_addr : in std_logic_vector(ROW_BITS+BANK_BITS+COL_BITS-1 downto 0);
        stream_wr_data : in std_logic_vector(DATA_BITS-1 downto 0);
        stream_wr_en   : in std_logic;
        stream_wr_ready: out std_logic;
        --! \}

        --! \name Streaming read port (SDRAM -> host)
        --! \{
        stream_rd_addr : in std_logic_vector(ROW_BITS+BANK_BITS+COL_BITS-1 downto 0);
        stream_rd_req  : in std_logic;
        stream_rd_pop  : in std_logic;
        stream_rd_data : out std_logic_vector(DATA_BITS-1 downto 0);
        stream_rd_valid: out std_logic;
        stream_rd_ready: out std_logic;
        --! \}

        --! \name Physical SDRAM interface (e.g. AD9957 waveform memory)
        --! \{
        sdram_clk   : out std_logic;
        sdram_cke   : out std_logic;
        sdram_cs_n  : out std_logic;
        sdram_ras_n : out std_logic;
        sdram_cas_n : out std_logic;
        sdram_we_n  : out std_logic;
        sdram_ba    : out std_logic_vector(BANK_BITS-1 downto 0);
        sdram_addr  : out std_logic_vector(ADDR_PINS-1 downto 0);
        --! Byte masks (active low).  Tied low: full-word writes only.  Connect
        --! per the datasheet (x16 uses both, x8 only the lower mask).
        sdram_dqml  : out std_logic;
        sdram_dqmh  : out std_logic;
        sdram_dq    : inout std_logic_vector(DATA_BITS-1 downto 0)
        --! \}
    );
end entity;

architecture rtl of streaming_sdram_controller is
    --! \brief Depth of the read/write data and address FIFOs (power of two,
    --!        so pointer wrap uses a modulo of FIFO_DEPTH).
    constant FIFO_DEPTH : integer := 256;
    type fifo_data_t is array(0 to FIFO_DEPTH-1) of std_logic_vector(DATA_BITS-1 downto 0);

    --! \name Geometry-derived constants
    --! \{
    --! Width of the host-facing address: row + bank + column fields.
    constant ADDR_BITS : integer := ROW_BITS + BANK_BITS + COL_BITS;
    --! Number of banks (2**BANK_BITS); sizes the open-row cache.
    constant BANK_COUNT : integer := 2 ** BANK_BITS;
    --! \}

    --! \name Timing constants derived from the generics
    --! \{
    --! Refresh interval in clk cycles: one auto-refresh every
    --! REFRESH_PERIOD_NS / REFRESH_ROWS.  Integer division rounds the interval
    --! down so refreshes are never spaced too far apart.  The two-step
    --! (ns/1000)*(Hz/1e6) form keeps intermediates inside 32-bit range.
    constant REFRESH_INTERVAL_CYCLES : integer :=
        (REFRESH_PERIOD_NS / 1_000) * (CLK_FREQ_HZ / 1_000_000) / REFRESH_ROWS;
    --! Power-up CKE-low stabilization, >= 100 us, in clk cycles.
    constant INIT_STABILIZE_CYCLES : integer := CLK_FREQ_HZ / 10_000;
    --! Wait after CKE rises before the first command (>= 20 us), in cycles.
    constant INIT_PRECHARGE_WAIT : integer := CLK_FREQ_HZ / 50_000;
    --! tRCD (ACTIVE to CAS) in clk cycles, rounded up so the wait always meets
    --! the datasheet minimum.  (T_RCD_NS * CLK_FREQ_HZ) / 1e9 is computed as
    --! (T_RCD_NS * MHz + 999) / 1000 to stay inside 32-bit integer range.
    constant TRCD_CYCLES : integer :=
        (T_RCD_NS * (CLK_FREQ_HZ / 1_000_000) + 999) / 1_000;
    --! tRFC (refresh cycle time) in clk cycles, rounded up (see TRCD_CYCLES).
    constant TRFC_CYCLES : integer :=
        (T_RFC_NS * (CLK_FREQ_HZ / 1_000_000) + 999) / 1_000;
    --! Burst length in words.  A write burst is only dispatched once this many
    --! words are buffered; a read captures exactly this many beats.
    constant BURST_WORDS : integer := BURST_LENGTH;
    --! \}

    --! \brief Mode-register burst-length field (M2-M0): 000=1, 001=2, 010=4,
    --! 011=8.  The CAS-latency field (M6-M4) is written directly from the
    --! CAS_LATENCY generic in S_INIT_MODE.
    function bl_field(bl : integer) return std_logic_vector is
    begin
        case bl is
            when 1     => return "000";
            when 2     => return "001";
            when 4     => return "010";
            when others => return "011";  -- 8 (and any unsupported value)
        end case;
    end function;
    constant BURST_LEN_FIELD : std_logic_vector(2 downto 0) :=
        bl_field(BURST_LENGTH);

    --! \name FIFO storage
    --! \{
    --! rd_fifo buffers DATA_BITS-wide words read back from SDRAM before they
    --! are presented to the stream read port.  wr_fifo buffers words waiting
    --! to be written to SDRAM.
    signal rd_fifo : fifo_data_t := (others => (others => '0'));
    signal wr_fifo : fifo_data_t := (others => (others => '0'));
    type addr_fifo_t is array(0 to FIFO_DEPTH-1) of std_logic_vector(ADDR_BITS-1 downto 0);
    signal wr_addr_fifo : addr_fifo_t := (others => (others => '0'));
    --! \}
    --! \name Read FIFO pointers and occupancy
    --! \{
    signal rd_wr_ptr : integer range 0 to FIFO_DEPTH-1 := 0;
    signal rd_rd_ptr : integer range 0 to FIFO_DEPTH-1 := 0;
    signal rd_count  : integer range 0 to FIFO_DEPTH := 0;
    --! \}
    --! \name Write FIFO pointers and occupancy
    --! \{
    signal wr_wr_ptr : integer range 0 to FIFO_DEPTH-1 := 0;
    signal wr_rd_ptr : integer range 0 to FIFO_DEPTH-1 := 0;
    signal wr_count  : integer range 0 to FIFO_DEPTH := 0;
    --! \}

    --! \brief Main SDRAM command sequencer states.
    --! S_RESET..S_INIT_MODE perform power-up initialization; S_IDLE services
    --! requests; S_ACTIVATE_ROW/S_ACTIVATE_WAIT open a row; S_READ/S_WRITE
    --! perform burst transfers; S_PRECHARGE closes a mismatched row;
    --! S_REFRESH performs periodic auto-refresh.
    type state_t is (S_RESET, S_INIT_PRECHARGE, S_INIT_REFRESH,
                     S_INIT_MODE, S_IDLE, S_ACTIVATE_ROW, S_ACTIVATE_WAIT, S_READ,
                     S_WRITE, S_PRECHARGE, S_REFRESH);
    signal state : state_t := S_RESET;

    signal init_count : unsigned(15 downto 0) := (others => '0');
    signal refresh_count : unsigned(15 downto 0) := (others => '0');
    --! \brief Set by the free-running refresh timer when an auto-refresh is
    --! due; cleared by sdram_control when S_REFRESH is entered.
    signal refresh_pending : std_logic := '0';
    --! \brief General command wait counter (init refresh spacing, tRFC).
    signal cmd_count : unsigned(7 downto 0) := (others => '0');
    --! \brief tRCD wait counter used by S_ACTIVATE_WAIT.
    signal trcd_count : unsigned(7 downto 0) := (others => '0');
    signal cas_count : unsigned(3 downto 0) := (others => '0');
    signal burst_count : unsigned(3 downto 0) := (others => '0');

    --! \brief Latched stream request: pending flag, read/write direction and
    --! the ADDR_BITS-wide target address currently being serviced.  Owned
    --! solely by the sdram_control process.
    signal req_pending : std_logic := '0';
    signal req_read : std_logic := '0';
    signal req_addr : std_logic_vector(ADDR_BITS-1 downto 0) := (others => '0');

    --! \brief Stream read request handshake.  sreq_valid/sreq_addr are owned
    --! by stream_read_fifo; sreq_ack is owned by sdram_control.  The request
    --! is held until the command sequencer acknowledges it.
    signal sreq_valid : std_logic := '0';
    signal sreq_addr : std_logic_vector(ADDR_BITS-1 downto 0) := (others => '0');
    signal sreq_ack : std_logic := '0';

    --! \brief Write FIFO pop pulse, owned by sdram_control and consumed by
    --! stream_write_fifo, so the FIFO pointers have a single owner.
    signal wr_pop : std_logic := '0';

    --! \brief Local write-burst pointer owned by sdram_control.  It walks the
    --! write FIFO independently of the (one-cycle-delayed) wr_rd_ptr so that
    --! all eight burst beats are driven and popped exactly once.
    signal wr_burst_ptr : integer range 0 to FIFO_DEPTH-1 := 0;

    --! \brief Sticky read-FIFO overflow flag (owned by stream_read_fifo) and
    --! the one-cycle clear pulse from the Avalon register interface.
    signal rd_overflow : std_logic := '0';
    signal clr_overflow : std_logic := '0';

    --! \brief Open-row cache: one entry per bank holding the row currently
    --! activated, plus a valid bit per bank.  A hit avoids precharge/activate.
    signal active_row_valid : std_logic_vector(BANK_COUNT-1 downto 0) := (others => '0');
    type row_array_t is array(0 to BANK_COUNT-1) of std_logic_vector(ROW_BITS-1 downto 0);
    signal active_row : row_array_t := (others => (others => '0'));

    signal status_ready : std_logic := '0';
    signal rd_data_valid : std_logic := '0';
    signal av_rd_data : std_logic_vector(av_readdata'range) := (others => '0');
    signal av_rd_valid : std_logic := '0';

    signal address_inflight : std_logic_vector(ADDR_BITS-1 downto 0) := (others => '0');

begin
    --! \brief Backpressure flags.  The write port accepts data while its FIFO
    --! is not full.  The read port's ready reflects the request handshake: it
    --! is high while no stream read request is pending acknowledgement, i.e.
    --! the controller can accept a new request.  The Avalon port never stalls.
    stream_wr_ready <= '1' when wr_count < FIFO_DEPTH else '0';
    stream_rd_ready <= '1' when sreq_valid = '0' else '0';
    av_waitrequest <= '0';

    --! \brief Byte masks tied low: only full 16-bit word writes are supported.
    sdram_dqml <= '0';
    sdram_dqmh <= '0';

    --! \brief Avalon memory-mapped register interface.
    --! \details
    --! Serves slow host configuration/status access independently of the
    --! streaming path.  Reads are pipelined: av_read is delayed one cycle to
    --! produce av_readdatavalid, matching Avalon MM wait-state behaviour.
    --! Register map:
    --!   - 0x00: status (bit 0 = read FIFO MSB, bit 1 = controller ready,
    --!            bit 2 = sticky read-FIFO overflow)
    --!   - 0x01: read FIFO occupancy
    --!   - 0x02: write FIFO occupancy
    --!   - 0x03: write any value to clear the read-FIFO overflow flag
    --!   - 0x10: write-only scratch register (echoed back on read)
    av_register : process(clk)
        variable rd_count_slv : std_logic_vector(15 downto 0);
    begin
        if rising_edge(clk) then
            av_rd_valid <= av_read;
            clr_overflow <= '0';
            if rst = '1' then
                av_rd_data <= (others => '0');
            else
                rd_count_slv := std_logic_vector(to_unsigned(rd_count, 16));
                if av_read = '1' then
                    case av_address is
                        --! Status: bit 7 = read-FIFO MSB, bit 1 = ready,
                        --! bit 2 = sticky overflow.  Assigned bit-wise so the
                        --! register width can differ from DATA_BITS.
                        when x"00" =>
                            av_rd_data <= (others => '0');
                            av_rd_data(7) <= rd_count_slv(7);
                            av_rd_data(2) <= rd_overflow;
                            av_rd_data(1) <= status_ready;
                        when x"01" => av_rd_data <= std_logic_vector(to_unsigned(rd_count, 16));
                        when x"02" => av_rd_data <= std_logic_vector(to_unsigned(wr_count, 16));
                        when others => av_rd_data <= (others => '0');
                    end case;
                elsif av_write = '1' then
                    case av_address is
                        when x"03"   => clr_overflow <= '1';
                        when x"10"   => av_rd_data <= av_writedata;
                        when others  => null;
                    end case;
                end if;
            end if;
        end if;
    end process;

    av_readdata <= av_rd_data;
    av_readdatavalid <= av_rd_valid;

    --! \brief Read-side FIFO and stream read request capture.
    --! \details
    --! Latches incoming stream read requests into the sreq_valid/sreq_addr
    --! handshake (owned by this process) and pushes SDRAM read data
    --! (sdram_dq, signalled by rd_data_valid) into rd_fifo.  The command
    --! sequencer acknowledges a request with sreq_ack.  Simultaneous push
    --! and pop are handled so no word is lost.
    stream_read_fifo : process(clk)
    begin
        if rising_edge(clk) then
            if rst = '1' then
                rd_wr_ptr <= 0;
                rd_rd_ptr <= 0;
                rd_count <= 0;
                sreq_valid <= '0';
                rd_overflow <= '0';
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
                --! Sticky overflow: a read beat arrived while the FIFO was
                --! full and had to be dropped.  Cleared by a write to 0x03.
                if clr_overflow = '1' then
                    rd_overflow <= '0';
                elsif rd_data_valid = '1' and rd_count >= FIFO_DEPTH then
                    rd_overflow <= '1';
                end if;
                --! Request handshake: hold the request until acknowledged.
                if sreq_ack = '1' then
                    sreq_valid <= '0';
                elsif stream_rd_req = '1' and sreq_valid = '0' then
                    sreq_addr <= stream_rd_addr;
                    sreq_valid <= '1';
                end if;
            end if;
        end if;
    end process;

    stream_rd_data <= rd_fifo(rd_rd_ptr);
    stream_rd_valid <= '1' when rd_count > 0 else '0';

    --! \brief Write-side FIFO: buffers host stream writes (data and address)
    --! until the command sequencer drains them into SDRAM.  Writes are
    --! accepted whenever the FIFO is not full (stream_wr_ready).  The read
    --! pointers are advanced only by the wr_pop pulse from sdram_control,
    --! keeping this process the single owner of the FIFO pointers.
    stream_write_fifo : process(clk)
    begin
        if rising_edge(clk) then
            if rst = '1' then
                wr_wr_ptr <= 0;
                wr_rd_ptr <= 0;
                wr_count <= 0;
            else
                if wr_pop = '1' and wr_count > 0 then
                    wr_rd_ptr <= (wr_rd_ptr + 1) mod FIFO_DEPTH;
                    wr_count <= wr_count - 1;
                elsif stream_wr_en = '1' and wr_count < FIFO_DEPTH then
                    wr_fifo(wr_wr_ptr) <= stream_wr_data;
                    wr_addr_fifo(wr_wr_ptr) <= stream_wr_addr;
                    wr_wr_ptr <= (wr_wr_ptr + 1) mod FIFO_DEPTH;
                    wr_count <= wr_count + 1;
                end if;
            end if;
        end if;
    end process;

    --! \brief SDRAM command sequencer and physical interface driver.
    --! \details
    --! Single process generating all SDRAM control signals (CKE, CS_N,
    --! RAS_N, CAS_N, WE_N, BA, A, DQ).  It performs power-up initialization,
    --! services read/write requests with an open-row cache per bank (row hits
    --! go straight to a burst CAS command; misses precharge and re-activate
    --! only the affected bank), issues periodic auto-refresh, and drives the
    --! burst counters for read/write data transfer.
    sdram_control : process(clk)
        variable bank : integer;
        variable row : std_logic_vector(ROW_BITS-1 downto 0);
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
            sreq_ack <= '0';
            wr_pop <= '0';

            if rst = '1' then
                state <= S_RESET;
                init_count <= (others => '0');
                refresh_count <= (others => '0');
                refresh_pending <= '0';
                status_ready <= '0';
                active_row_valid <= (others => '0');
                req_pending <= '0';
            else
                --! Free-running refresh timer: runs in every state so refresh
                --! is never starved by sustained streaming traffic.  When it
                --! expires it raises refresh_pending, serviced in S_IDLE.
                if refresh_count >= REFRESH_INTERVAL_CYCLES - 1 then
                    refresh_count <= (others => '0');
                    refresh_pending <= '1';
                else
                    refresh_count <= refresh_count + 1;
                end if;
                case state is
                    --! Power-up: hold CKE low for the stabilization period
                    --! (>= 100 us, derived from CLK_FREQ_HZ) before any command.
                    when S_RESET =>
                        status_ready <= '0';
                        sdram_cke <= '0';
                        init_count <= init_count + 1;
                        if init_count >= INIT_STABILIZE_CYCLES then
                            sdram_cke <= '1';
                            init_count <= (others => '0');
                            state <= S_INIT_PRECHARGE;
                        end if;

                    --! Wait >= 20 us with CKE high, then issue the
                    --! precharge-all command (A10 = 1) to reset array state.
                    when S_INIT_PRECHARGE =>
                        if init_count < INIT_PRECHARGE_WAIT then
                            init_count <= init_count + 1;
                        else
                            sdram_ras_n <= '0';
                            sdram_we_n <= '0';
                            sdram_ba <= (others => '0');
                            sdram_addr(10) <= '1';
                            cmd_count <= (others => '0');
                            state <= S_INIT_REFRESH;
                        end if;

                    --! Eight auto-refresh cycles to initialize the internal
                    --! refresh counter of the SDRAM.
                    when S_INIT_REFRESH =>
                        sdram_ras_n <= '0';
                        sdram_cas_n <= '0';
                        cmd_count <= cmd_count + 1;
                        if cmd_count >= 7 then
                            cmd_count <= (others => '0');
                            state <= S_INIT_MODE;
                        end if;

                    --! Load mode register from the generics: burst length
                    --! field M2-M0, sequential burst (M3 = 0), CAS latency
                    --! field M6-M4, standard operation, write burst set by
                    --! the mode register.  All other bits are reserved and
                    --! driven low.
                    when S_INIT_MODE =>
                        sdram_ba <= (others => '0');
                        sdram_addr <= (others => '0');
                        sdram_addr(2 downto 0) <= BURST_LEN_FIELD;
                        sdram_addr(6 downto 4) <= std_logic_vector(to_unsigned(CAS_LATENCY, 3));
                        sdram_ras_n <= '0';
                        sdram_cas_n <= '0';
                        sdram_we_n <= '0';
                        state <= S_IDLE;

                    --! Idle: dispatch the next request.  Read requests have
                    --! priority; otherwise a queued write is taken from the
                    --! write address FIFO.  Row hits issue a burst CAS
                    --! directly; row misses precharge or activate first.
                    when S_IDLE =>
                        status_ready <= '1';
                        if refresh_pending = '1' then
                            refresh_pending <= '0';
                            cmd_count <= (others => '0');
                            state <= S_REFRESH;
                        elsif req_pending = '1' then
                            address_inflight <= req_addr;
                            bank := to_integer(unsigned(req_addr(COL_BITS+BANK_BITS-1 downto COL_BITS)));
                            row := req_addr(ADDR_BITS-1 downto COL_BITS+BANK_BITS);
                            sdram_ba <= req_addr(COL_BITS+BANK_BITS-1 downto COL_BITS);
                            if active_row_valid(bank) = '1' and active_row(bank) = row then
                                if req_read = '1' then
                                    sdram_addr(COL_BITS-1 downto 0) <= req_addr(COL_BITS-1 downto 0);
                                    sdram_cas_n <= '0';
                                    sdram_addr(10) <= '0';
                                    burst_count <= (others => '0');
                                    cas_count <= to_unsigned(CAS_LATENCY - 1, cas_count'length);
                                    state <= S_READ;
                                    req_pending <= '0';
                                elsif wr_count >= BURST_WORDS then
                                    sdram_addr(COL_BITS-1 downto 0) <= req_addr(COL_BITS-1 downto 0);
                                    sdram_cas_n <= '0';
                                    sdram_we_n <= '0';
                                    sdram_addr(10) <= '0';
                                    --! First write beat is driven together with
                                    --! the WRITE command so it is captured on the
                                    --! same clock edge as the command.
                                    sdram_dq <= wr_fifo(wr_rd_ptr);
                                    wr_burst_ptr <= (wr_rd_ptr + 1) mod FIFO_DEPTH;
                                    wr_pop <= '1';
                                    burst_count <= (others => '0');
                                    state <= S_WRITE;
                                    req_pending <= '0';
                                end if;
                            else
                                --! Row miss: the request is committed to
                                --! address_inflight and will be serviced
                                --! unconditionally after precharge/activate,
                                --! so the pending flag is cleared here.
                                if active_row_valid(bank) = '1' then
                                    sdram_ba <= req_addr(COL_BITS+BANK_BITS-1 downto COL_BITS);
                                    sdram_addr(10) <= '1';
                                    sdram_ras_n <= '0';
                                    sdram_we_n <= '0';
                                    active_row_valid(bank) <= '0';
                                    cmd_count <= (others => '0');
                                    req_pending <= '0';
                                    state <= S_PRECHARGE;
                                else
                                    sdram_ba <= req_addr(COL_BITS+BANK_BITS-1 downto COL_BITS);
                                    active_row(bank) <= row;
                                    active_row_valid(bank) <= '1';
                                    req_pending <= '0';
                                    state <= S_ACTIVATE_ROW;
                                end if;
                            end if;
                        elsif sreq_valid = '1' then
                            --! Latch the stream read request and acknowledge
                            --! it; dispatch happens on the next cycle via
                            --! req_pending.
                            sreq_ack <= '1';
                            req_addr <= sreq_addr;
                            req_read <= '1';
                            req_pending <= '1';
                        elsif wr_count >= BURST_WORDS then
                            req_read <= '0';
                            req_addr <= wr_addr_fifo(wr_rd_ptr);
                            req_pending <= '1';
                        end if;

                    --! ACTIVE command: open the requested row in its bank.
                    when S_ACTIVATE_ROW =>
                        sdram_ba <= address_inflight(COL_BITS+BANK_BITS-1 downto COL_BITS);
                        --! Row address on A0..A[ROW_BITS-1]; upper pins are
                        --! already driven low by the process defaults.
                        sdram_addr(ROW_BITS-1 downto 0) <= address_inflight(ADDR_BITS-1 downto COL_BITS+BANK_BITS);
                        sdram_ras_n <= '0';
                        trcd_count <= (others => '0');
                        state <= S_ACTIVATE_WAIT;

                    --! Wait tRCD after activation, then issue the burst
                    --! READ or WRITE command.
                    when S_ACTIVATE_WAIT =>
                        sdram_ba <= address_inflight(COL_BITS+BANK_BITS-1 downto COL_BITS);
                        sdram_addr(COL_BITS-1 downto 0) <= address_inflight(COL_BITS-1 downto 0);
                        if trcd_count < TRCD_CYCLES then
                            trcd_count <= trcd_count + 1;
                        else
                            sdram_cas_n <= '0';
                            if req_read = '1' then
                                burst_count <= (others => '0');
                                cas_count <= to_unsigned(CAS_LATENCY - 1, cas_count'length);
                                state <= S_READ;
                            else
                                sdram_we_n <= '0';
                                --! First write beat aligned with the command.
                                sdram_dq <= wr_fifo(wr_rd_ptr);
                                wr_burst_ptr <= (wr_rd_ptr + 1) mod FIFO_DEPTH;
                                wr_pop <= '1';
                                burst_count <= (others => '0');
                                state <= S_WRITE;
                            end if;
                        end if;

                    --! Burst read: count CAS latency cycles, then capture
                    --! BURST_WORDS words from sdram_dq into the read FIFO.
                    when S_READ =>
                        cas_count <= cas_count - 1 when cas_count > 0 else cas_count;
                        if cas_count = 0 then
                            rd_data_valid <= '1';
                            burst_count <= burst_count + 1;
                            if burst_count >= BURST_WORDS - 1 then
                                state <= S_IDLE;
                            end if;
                        end if;

                    --! Burst write: drive the remaining BURST_WORDS-1 words
                    --! from the write FIFO onto sdram_dq using the local
                    --! wr_burst_ptr, requesting one FIFO pop per beat.  The
                    --! first beat was already driven with the WRITE command.
                    when S_WRITE =>
                        if burst_count < BURST_WORDS - 1 then
                            sdram_dq <= wr_fifo(wr_burst_ptr);
                            wr_burst_ptr <= (wr_burst_ptr + 1) mod FIFO_DEPTH;
                            wr_pop <= '1';
                            burst_count <= burst_count + 1;
                        else
                            state <= S_IDLE;
                        end if;

                    --! PRECHARGE the bank whose open row does not match the
                    --! request, then re-activate the correct row.
                    when S_PRECHARGE =>
                        sdram_addr(10) <= '1';
                        sdram_ras_n <= '0';
                        sdram_we_n <= '0';
                        sdram_ba <= address_inflight(COL_BITS+BANK_BITS-1 downto COL_BITS);
                        cmd_count <= cmd_count + 1;
                        if cmd_count >= 2 then
                            cmd_count <= (others => '0');
                            state <= S_ACTIVATE_ROW;
                        end if;

                    --! Periodic auto-refresh: a single refresh command followed
                    --! by a tRFC wait.  Invalidates the open-row cache because
                    --! refresh implicitly precharges all banks.
                    when S_REFRESH =>
                        if cmd_count = 0 then
                            sdram_ras_n <= '0';
                            sdram_cas_n <= '0';
                            cmd_count <= cmd_count + 1;
                        elsif cmd_count < TRFC_CYCLES then
                            cmd_count <= cmd_count + 1;
                        else
                            active_row_valid <= (others => '0');
                            cmd_count <= (others => '0');
                            state <= S_IDLE;
                        end if;
                end case;
            end if;
        end if;
    end process;
end architecture;
