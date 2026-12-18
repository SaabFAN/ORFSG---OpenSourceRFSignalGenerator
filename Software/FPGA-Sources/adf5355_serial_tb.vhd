library ieee;
use ieee.std_logic_1164.all;
use std.env.all;

entity adf5355_serial_tb is
end entity;

architecture test of adf5355_serial_tb is
    signal clk : std_logic := '0';
    signal reset : std_logic := '1';
    signal request, quiescent, owned, busy : std_logic := '0';
    signal valid, ready : std_logic := '0';
    signal word_data : std_logic_vector(31 downto 0) := x"918273A4";
    signal host_sck, host_data, host_le, host_ce : std_logic := '0';
    signal device_sck, device_data, device_le, device_ce : std_logic;
    signal muxout : std_logic := '0';
    signal host_muxout : std_logic;
    signal received : std_logic_vector(31 downto 0) := (others => '0');
    signal edges : natural := 0;
    signal latches : natural := 0;
begin
    clk <= not clk after 10 ns;
    dut : entity work.adf5355_serial
        generic map (HALF_PERIOD_CYCLES => 2, LE_CYCLES => 3)
        port map (
            clk => clk, reset => reset, fpga_request => request,
            host_quiescent => quiescent, fpga_owned => owned, busy => busy,
            word_valid => valid, word_ready => ready, word_data => word_data,
            host_sck => host_sck, host_data => host_data, host_le => host_le,
            host_ce => host_ce, device_sck => device_sck, device_data => device_data,
            device_le => device_le, device_ce => device_ce,
            device_muxout => muxout, host_muxout => host_muxout
        );

    process (device_sck)
    begin
        if rising_edge(device_sck) and owned = '1' then
            received <= received(30 downto 0) & device_data;
            edges <= edges + 1;
        end if;
    end process;

    process (device_le)
    begin
        if rising_edge(device_le) and owned = '1' then
            latches <= latches + 1;
        end if;
    end process;

    process
    begin
        wait for 40 ns;
        wait until rising_edge(clk);
        reset <= '0';
        host_sck <= '1'; host_data <= '1'; host_le <= '1'; host_ce <= '1';
        muxout <= '1';
        wait for 1 ns;
        assert owned = '0' and device_sck = '1' and device_data = '1'
            and device_le = '1' and device_ce = '1' and host_muxout = '1'
            report "direct-through signals incorrect" severity failure;
        request <= '1'; quiescent <= '1';
        wait for 60 ns;
        assert owned = '0' report "ownership changed with active host pins" severity failure;
        host_sck <= '0'; host_le <= '0'; quiescent <= '0';
        wait for 60 ns;
        assert owned = '0' report "ownership changed without host consent" severity failure;
        quiescent <= '1';
        wait until owned = '1';
        wait for 1 ns;
        assert ready = '1' and device_ce = '1' severity failure;
        valid <= '1';
        wait until rising_edge(clk);
        valid <= '0';
        wait for 1 ns;
        assert busy = '1' and ready = '0' severity failure;
        request <= '0'; quiescent <= '0';
        wait for 300 ns;
        assert owned = '1' report "ownership changed during transfer" severity failure;
        wait until busy = '0';
        wait for 1 ns;
        assert edges = 32 and received = word_data and latches = 1
            report "incorrect register serialisation" severity failure;
        wait for 60 ns;
        assert owned = '1' report "ownership returned without host consent" severity failure;
        request <= '1';
        word_data <= x"25C0FFEE";
        wait until rising_edge(clk);
        wait for 1 ns;
        assert ready = '1' severity failure;
        valid <= '1';
        wait until rising_edge(clk);
        valid <= '0';
        wait until busy = '1';
        wait until busy = '0';
        wait for 1 ns;
        assert edges = 64 and received = word_data and latches = 2
            report "incorrect second register serialisation" severity failure;
        request <= '0'; quiescent <= '1';
        wait until owned = '0';
        wait for 1 ns;
        host_ce <= '0'; host_data <= '0'; muxout <= '0';
        wait for 1 ns;
        assert device_ce = '0' and device_data = '0' and host_muxout = '0'
            report "direct-through not restored" severity failure;
        request <= '1';
        wait until owned = '1';
        valid <= '1';
        wait until rising_edge(clk);
        valid <= '0';
        wait until busy = '1';
        reset <= '1'; request <= '0';
        wait until rising_edge(clk);
        wait for 1 ns;
        assert owned = '0' and busy = '0' and device_ce = host_ce
            report "reset did not abort and return ownership" severity failure;
        report "adf5355_serial_tb passed" severity note;
        stop;
        wait;
    end process;
end architecture;
