library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

--! Shared serial path for an ADF5355.
--! The host owns the pins after reset. Ownership changes only when the host
--! explicitly reports an idle bus and any FPGA-initiated transfer has ended.
--! This block transports register words; it does not calculate frequencies,
--! initialize the synthesizer, or generate ramps.
entity adf5355_serial is
    generic (
        --! System-clock cycles per serial half-period.
        HALF_PERIOD_CYCLES : positive := 5;
        --! System-clock cycles for each LE setup, high, and hold interval.
        LE_CYCLES : positive := 50
    );
    port (
        clk                 : in  std_logic;
        reset               : in  std_logic;
        --! Assert to request FPGA ownership; deassert for direct-through.
        fpga_request        : in  std_logic;
        --! Host guarantees no SPI activity until it owns the interface again.
        host_quiescent      : in  std_logic;
        fpga_owned          : out std_logic;
        busy                : out std_logic;
        --! A transfer starts on a rising edge with both valid and ready high.
        word_valid          : in  std_logic;
        word_ready          : out std_logic;
        word_data           : in  std_logic_vector(31 downto 0);
        host_sck            : in  std_logic;
        host_data           : in  std_logic;
        host_le             : in  std_logic;
        host_ce             : in  std_logic;
        device_sck          : out std_logic;
        device_data         : out std_logic;
        device_le           : out std_logic;
        device_ce           : out std_logic;
        device_muxout       : in  std_logic;
        host_muxout         : out std_logic
    );
end entity;

architecture rtl of adf5355_serial is
    type state_t is (idle, clock_low, clock_high, le_setup, le_high, le_hold);
    signal state : state_t := idle;
    signal owned : std_logic := '0';
    signal shift_word : std_logic_vector(31 downto 0) := (others => '0');
    signal bits_left : natural range 0 to 32 := 0;
    signal half_count : natural range 0 to HALF_PERIOD_CYCLES - 1 := 0;
    signal le_count : natural range 0 to LE_CYCLES - 1 := 0;
    signal serial_clock : std_logic := '0';
    signal serial_le : std_logic := '0';
    signal ready_int : std_logic;
begin
    fpga_owned <= owned;
    busy <= '0' when state = idle else '1';
    ready_int <= '1' when owned = '1' and fpga_request = '1' and state = idle
                 and reset = '0' else '0';
    word_ready <= ready_int;
    device_sck <= serial_clock when owned = '1' else host_sck;
    device_data <= shift_word(31) when owned = '1' else host_data;
    device_le <= serial_le when owned = '1' else host_le;
    -- The schematic's ADF5355_CS net is connected to active-high CE.
    device_ce <= '1' when owned = '1' else host_ce;
    host_muxout <= device_muxout;

    process (clk)
    begin
        if rising_edge(clk) then
            if reset = '1' then
                state <= idle;
                owned <= '0';
                serial_clock <= '0';
                serial_le <= '0';
                shift_word <= (others => '0');
                bits_left <= 0;
                half_count <= 0;
                le_count <= 0;
            else
                case state is
                    when idle =>
                        serial_clock <= '0';
                        serial_le <= '0';
                        if owned = '0' then
                            if fpga_request = '1' and host_quiescent = '1'
                               and host_sck = '0' and host_le = '0' then
                                owned <= '1';
                            end if;
                        elsif fpga_request = '0' then
                            if host_quiescent = '1' and host_sck = '0'
                               and host_le = '0' then
                                owned <= '0';
                            end if;
                        elsif word_valid = '1' and ready_int = '1' then
                            shift_word <= word_data;
                            bits_left <= 32;
                            half_count <= 0;
                            state <= clock_low;
                        end if;
                    when clock_low =>
                        if half_count = HALF_PERIOD_CYCLES - 1 then
                            half_count <= 0;
                            serial_clock <= '1';
                            state <= clock_high;
                        else
                            half_count <= half_count + 1;
                        end if;
                    when clock_high =>
                        if half_count = HALF_PERIOD_CYCLES - 1 then
                            half_count <= 0;
                            serial_clock <= '0';
                            if bits_left = 1 then
                                bits_left <= 0;
                                le_count <= 0;
                                state <= le_setup;
                            else
                                bits_left <= bits_left - 1;
                                shift_word <= shift_word(30 downto 0) & '0';
                                state <= clock_low;
                            end if;
                        else
                            half_count <= half_count + 1;
                        end if;
                    when le_setup =>
                        if le_count = LE_CYCLES - 1 then
                            le_count <= 0;
                            serial_le <= '1';
                            state <= le_high;
                        else
                            le_count <= le_count + 1;
                        end if;
                    when le_high =>
                        if le_count = LE_CYCLES - 1 then
                            le_count <= 0;
                            serial_le <= '0';
                            state <= le_hold;
                        else
                            le_count <= le_count + 1;
                        end if;
                    when le_hold =>
                        if le_count = LE_CYCLES - 1 then
                            le_count <= 0;
                            state <= idle;
                        else
                            le_count <= le_count + 1;
                        end if;
                end case;
            end if;
        end if;
    end process;
end architecture;
