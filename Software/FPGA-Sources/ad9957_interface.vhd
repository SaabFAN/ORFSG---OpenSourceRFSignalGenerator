--!
-- \file ad9957_interface.vhd
-- \brief FPGA control interface for the AD9957 synthesizer.
-- \details
-- Provides CPU through-mode and autonomous modes for fixed frequency,
-- frequency ramping, single-tone modulation, QDUC/IQ, interpolating DAC,
-- internal-RAM playback, and SDRAM waveform playback.
--
-- The host register interface uses 16-bit data and 8-bit addresses.
-- SDRAM transport is a simple read handshake: set sdram_addr and pulse
-- sdram_re, then consume sdram_rdata when sdram_rvalid is asserted.
-- \ingroup FPGA_AD9957

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity ad9957_interface is
    port (
        clk             : in std_logic;
        rst             : in std_logic;

        av_address      : in std_logic_vector(7 downto 0);
        av_write        : in std_logic;
        av_read         : in std_logic;
        av_writedata    : in std_logic_vector(15 downto 0);
        av_readdata     : out std_logic_vector(15 downto 0);
        av_waitrequest  : out std_logic;
        av_readdatavalid: out std_logic;

        sdram_addr      : out std_logic_vector(31 downto 0);
        sdram_re        : out std_logic;
        sdram_rdata     : in std_logic_vector(15 downto 0);
        sdram_rvalid    : in std_logic;
        sdram_rpop      : out std_logic;
        sdram_waddr     : out std_logic_vector(23 downto 0);
        sdram_wdata     : out std_logic_vector(15 downto 0);
        sdram_wen       : out std_logic;
        sdram_wr_ready  : in std_logic;

        ad9957_sck      : out std_logic;
        ad9957_mosi     : out std_logic;
        ad9957_miso     : in std_logic;
        ad9957_cs_n     : out std_logic;
        ad9957_ioup     : out std_logic;
        ad9957_reset_n  : out std_logic;
        ad9957_ioreset_n: out std_logic;
        ad9957_p0       : out std_logic;
        ad9957_p1       : out std_logic;
        ad9957_p2       : out std_logic;
        ad9957_txenable : out std_logic;
        ad9957_data     : out std_logic_vector(17 downto 0);
        ad9957_pdclk    : in std_logic;

        cpu_ad9957_sck  : in std_logic;
        cpu_ad9957_mosi : in std_logic;
        cpu_ad9957_miso : out std_logic;
        cpu_ad9957_cs_n : in std_logic;
        cpu_ad9957_ioup : in std_logic;
        cpu_ad9957_reset: in std_logic;
        cpu_ad9957_ioreset: in std_logic
    );
end entity;

architecture rtl of ad9957_interface is
    -- Host operation modes.
    constant MODE_THROUGH       : std_logic_vector(2 downto 0) := "000";
    constant MODE_FREQUENCY     : std_logic_vector(2 downto 0) := "001";
    constant MODE_FREQUENCY_RAMP: std_logic_vector(2 downto 0) := "010";
    constant MODE_MODULATION    : std_logic_vector(2 downto 0) := "011";
    constant MODE_IQ            : std_logic_vector(2 downto 0) := "100";
    constant MODE_ARBITRARY     : std_logic_vector(2 downto 0) := "101";
    constant MODE_INTERNAL_RAM  : std_logic_vector(2 downto 0) := "110";

    -- Modulation submodes.
    constant MOD_AMPLITUDE      : std_logic_vector(1 downto 0) := "00";
    constant MOD_FREQUENCY      : std_logic_vector(1 downto 0) := "01";
    constant MOD_PHASE          : std_logic_vector(1 downto 0) := "10";

    -- SDRAM waveform formats.
    constant FORMAT_SIGNED16    : std_logic_vector(1 downto 0) := "00";
    constant FORMAT_BINARY16    : std_logic_vector(1 downto 0) := "01";
    constant FORMAT_Q1_15       : std_logic_vector(1 downto 0) := "10";

    type spi_state_t is (SPI_IDLE, SPI_TX, SPI_IOUP);
    signal spi_state : spi_state_t := SPI_IDLE;
    signal spi_cmd   : std_logic_vector(7 downto 0);
    signal spi_data  : std_logic_vector(63 downto 0);
    signal spi_len   : integer range 1 to 9 := 1;
    signal spi_index : integer range 0 to 9 := 0;
    signal spi_bit   : integer range 0 to 7 := 0;
    signal spi_shift : std_logic_vector(71 downto 0) := (others => '0');
    signal spi_busy  : std_logic := '0';
    signal spi_req   : std_logic := '0';
    signal spi_start : std_logic := '0';

    signal mode_reg          : std_logic_vector(2 downto 0) := MODE_THROUGH;
    signal control_reg       : std_logic_vector(15 downto 0) := (others => '0');
    signal modsub_reg        : std_logic_vector(1 downto 0) := MOD_FREQUENCY;
    signal waveform_format   : std_logic_vector(1 downto 0) := FORMAT_SIGNED16;
    signal freq_hz           : std_logic_vector(31 downto 0) := (others => '0');
    signal freq_start_mhz    : std_logic_vector(31 downto 0) := (others => '0');
    signal freq_stop_mhz     : std_logic_vector(31 downto 0) := (others => '0');
    signal ramp_rate_tenth_hz: std_logic_vector(15 downto 0) := (others => '0');
    signal ramp_direction    : std_logic := '0';
    signal ramp_active       : std_logic := '0';
    signal ramp_counter      : unsigned(26 downto 0) := (others => '0');
    signal ramp_freq_mhz     : unsigned(31 downto 0) := (others => '0');
    signal ramp_start_mhz    : unsigned(31 downto 0) := (others => '0');
    signal ramp_stop_mhz     : unsigned(31 downto 0) := (others => '0');
    signal ramp_rate_mhz_step: unsigned(31 downto 0) := (others => '0');

    signal phase_word        : std_logic_vector(15 downto 0) := (others => '0');
    signal amp_word          : std_logic_vector(13 downto 0) := (others => '0');
    signal sdram_start_addr  : std_logic_vector(31 downto 0) := (others => '0');
    signal sdram_length      : std_logic_vector(31 downto 0) := (others => '0');
    signal sdram_pos         : unsigned(31 downto 0) := (others => '0');
    signal sdram_end         : unsigned(31 downto 0) := (others => '0');
    signal sample_pos        : unsigned(23 downto 0) := (others => '0');
    signal sdram_waddr_int   : std_logic_vector(23 downto 0) := (others => '0');
    signal sdram_wdata_int   : std_logic_vector(15 downto 0) := (others => '0');
    signal sdram_wen_int     : std_logic := '0';
    signal sdram_re_int      : std_logic := '0';
    signal sdram_rpop_int    : std_logic := '0';
    signal iq_i_word         : std_logic_vector(15 downto 0) := (others => '0');
    signal iq_q_word         : std_logic_vector(15 downto 0) := (others => '0');
    signal iq_toggle         : std_logic := '0';
    signal wav_data18        : std_logic_vector(17 downto 0) := (others => '0');
    signal playback_active   : std_logic := '0';
    signal loop_playback     : std_logic := '0';

    signal status_freq_done  : std_logic := '0';
    signal status_ramp_done  : std_logic := '0';
    signal status_sdram_error: std_logic := '0';
    signal control0_d         : std_logic := '0';
    signal control1_d         : std_logic := '0';

    signal rd_valid_reg      : std_logic := '0';
    signal rd_data_reg       : std_logic_vector(15 downto 0) := (others => '0');
    signal pdclk_d1          : std_logic := '0';
    signal pdclk_rise        : std_logic := '0';

    signal profile_ftw       : std_logic_vector(31 downto 0) := (others => '0');
    signal profile_word      : std_logic_vector(63 downto 0) := (others => '0');
begin
    av_waitrequest <= '0';

    --! \brief Host register interface.
    host_register_process : process(clk)
    begin
        if rising_edge(clk) then
            rd_valid_reg <= av_read;
            if rst = '1' then
                mode_reg <= MODE_THROUGH;
                control_reg <= (others => '0');
                modsub_reg <= MOD_FREQUENCY;
                waveform_format <= FORMAT_SIGNED16;
                freq_hz <= (others => '0');
                freq_start_mhz <= (others => '0');
                freq_stop_mhz <= (others => '0');
                ramp_rate_tenth_hz <= (others => '0');
                phase_word <= (others => '0');
                amp_word <= (others => '0');
                sdram_start_addr <= (others => '0');
                sdram_length <= (others => '0');
                iq_i_word <= (others => '0');
                iq_q_word <= (others => '0');
                sample_pos <= (others => '0');
                sdram_wen_int <= '0';
                rd_data_reg <= (others => '0');
            else
                sdram_wen_int <= '0';
                if av_write = '1' then
                    case av_address is
                        when x"00" =>
                            mode_reg <= av_writedata(2 downto 0);
                            sample_pos <= (others => '0');
                        when x"01" => control_reg <= av_writedata;
                        when x"02" => modsub_reg <= av_writedata(1 downto 0); waveform_format <= av_writedata(3 downto 2);
                        when x"03" => freq_hz(15 downto 0) <= av_writedata;
                        when x"04" => freq_hz(31 downto 16) <= av_writedata;
                        when x"05" => phase_word <= av_writedata;
                        when x"06" => amp_word <= av_writedata(13 downto 0);
                        when x"07" => freq_start_mhz(15 downto 0) <= av_writedata;
                        when x"08" => freq_start_mhz(31 downto 16) <= av_writedata;
                        when x"09" => freq_stop_mhz(15 downto 0) <= av_writedata;
                        when x"0A" => freq_stop_mhz(31 downto 16) <= av_writedata;
                        when x"0B" => ramp_rate_tenth_hz <= av_writedata;
                        when x"10" => sdram_start_addr(15 downto 0) <= av_writedata;
                        when x"11" => sdram_start_addr(31 downto 16) <= av_writedata;
                        when x"12" => sdram_length(15 downto 0) <= av_writedata;
                        when x"13" => sdram_length(31 downto 16) <= av_writedata;
                        when x"14" => iq_i_word <= av_writedata;
                        when x"15" => iq_q_word <= av_writedata;
                        when x"16" =>
                            sdram_wdata_int <= av_writedata;
                            sdram_wen_int <= '1';
                            if mode_reg = MODE_IQ then
                                sdram_waddr_int <= std_logic_vector(resize(sample_pos, 24));
                            elsif mode_reg = MODE_ARBITRARY then
                                sdram_waddr_int <= std_logic_vector(resize(sample_pos, 24));
                            else
                                sdram_waddr_int <= std_logic_vector(resize(sample_pos, 24));
                            end if;
                            if sdram_wr_ready = '1' then
                                sample_pos <= sample_pos + 1;
                            end if;
                        when others => null;
                    end case;
                end if;

                if av_read = '1' then
                    case av_address is
                        when x"00" => rd_data_reg <= "0000000000000" & mode_reg;
                        when x"01" => rd_data_reg <= control_reg;
                        when x"02" => rd_data_reg <= "000000000000" & waveform_format & modsub_reg;
                        when x"03" => rd_data_reg <= freq_hz(15 downto 0);
                        when x"04" => rd_data_reg <= freq_hz(31 downto 16);
                        when x"80" => rd_data_reg <= status_sdram_error & status_ramp_done & status_freq_done & "0000000000000";
                        when others => rd_data_reg <= (others => '0');
                    end case;
                end if;
            end if;
        end if;
    end process;

    av_readdata <= rd_data_reg;
    av_readdatavalid <= rd_valid_reg;

    --! \brief Rising-edge detector for the AD9957 PDCLK output.
    pdclk_process : process(clk)
    begin
        if rising_edge(clk) then
            pdclk_d1 <= ad9957_pdclk;
            pdclk_rise <= ad9957_pdclk and not pdclk_d1;
        end if;
    end process;

    --! \brief Convert binary16, signed-16, or Q1.15 to a signed 18-bit word.
    function convert_waveform(
        input_value : std_logic_vector(15 downto 0);
        format      : std_logic_vector(1 downto 0)
    ) return std_logic_vector is
        variable mantissa : integer;
        variable exponent : integer;
        variable sign     : integer;
        variable mant_scaled : integer;
        variable output_int : integer;
    begin
        if format = FORMAT_SIGNED16 then
            mantissa := to_integer(signed(input_value));
            mantissa := mantissa * 4;
            if mantissa > 131071 then
                mantissa := 131071;
            elsif mantissa < -131072 then
                mantissa := -131072;
            end if;
            return std_logic_vector(to_signed(mantissa, 18));
        elsif format = FORMAT_Q1_15 then
            mantissa := to_integer(signed(input_value));
            if mantissa > 131071 then
                mantissa := 131071;
            elsif mantissa < -131072 then
                mantissa := -131072;
            end if;
            return std_logic_vector(to_signed(mantissa * 4, 18));
        else
            sign := 1;
            if input_value(15) = '1' then
                sign := -1;
            end if;
            exponent := to_integer(unsigned(input_value(14 downto 10))) - 15;
            mantissa := to_integer(unsigned(input_value(9 downto 0)));
            mant_scaled := 1024 + mantissa;
            if exponent >= 0 then
                for i in 1 to exponent loop
                    mant_scaled := mant_scaled * 2;
                end loop;
            else
                for i in 1 to (-exponent) loop
                    mant_scaled := mant_scaled / 2;
                end loop;
            end if;
            output_int := sign * mant_scaled;
            output_int := output_int * 128;
            if output_int > 131071 then
                output_int := 131071;
            elsif output_int < -131072 then
                output_int := -131072;
            end if;
            return std_logic_vector(to_signed(output_int, 18));
        end if;
    end function;

    --! \brief Convert Hz to AD9957 32-bit frequency-tuning word.
    function hz_to_ftw(freq_hz_value : std_logic_vector(31 downto 0))
        return std_logic_vector is
        variable freq : unsigned(63 downto 0);
        variable ftw  : unsigned(63 downto 0);
    begin
        freq := resize(unsigned(freq_hz_value), 64);
        ftw := (freq * x"0000000100000000") / x"000000003B9ACA00";
        return std_logic_vector(ftw(31 downto 0));
    end function;

    function mhz_to_ftw(freq_mhz_value : unsigned(31 downto 0))
        return std_logic_vector is
        variable ftw : unsigned(63 downto 0);
    begin
        ftw := resize(freq_mhz_value, 64) * to_unsigned(4294967, 64) / to_unsigned(1000000, 64);
        return std_logic_vector(ftw(31 downto 0));
    end function;

    --! \brief Fixed-mode and ramp profile update engine.
    control_process : process(clk)
        variable ftw_profile : std_logic_vector(63 downto 0);
        variable one_second  : integer := 100000000;
        variable ftw_value   : std_logic_vector(31 downto 0);
    begin
        if rising_edge(clk) then
            if rst = '1' then
                ramp_active <= '0';
                ramp_counter <= (others => '0');
                status_freq_done <= '0';
                status_ramp_done <= '0';
                playback_active <= '0';
                sdram_pos <= (others => '0');
                sdram_end <= (others => '0');
                iq_toggle <= '0';
            else
                status_freq_done <= '0';
                status_ramp_done <= '0';
                control0_d <= control_reg(0);
                control1_d <= control_reg(1);

                if mode_reg = MODE_THROUGH then
                    playback_active <= '0';
                    ramp_active <= '0';
                elsif mode_reg = MODE_INTERNAL_RAM then
                    playback_active <= '0';
                    ramp_active <= '0';
                    if control_reg(0) = '1' and control0_d = '0' and spi_busy = '0' then
                        ftw_profile := x"00000000" & hz_to_ftw(freq_hz);
                        spi_cmd <= x"05";
                        spi_data <= ftw_profile;
                        spi_len <= 9;
                        spi_start <= '1';
                    end if;
                elsif mode_reg = MODE_FREQUENCY then
                    ramp_active <= '0';
                    if control_reg(0) = '1' and control0_d = '0' and spi_busy = '0' then
                        profile_ftw <= hz_to_ftw(freq_hz);
                        ftw_profile := x"00000000" & hz_to_ftw(freq_hz);
                        spi_cmd <= x"05";
                        spi_data <= ftw_profile;
                        spi_len <= 9;
                        spi_start <= '1';
                        status_freq_done <= '1';
                    end if;
                elsif mode_reg = MODE_FREQUENCY_RAMP then
                    if control_reg(0) = '1' and control0_d = '0' and ramp_active = '0' then
                        ramp_start_mhz <= unsigned(freq_start_mhz);
                        ramp_stop_mhz <= unsigned(freq_stop_mhz);
                        ramp_freq_mhz <= unsigned(freq_start_mhz);
                        ramp_counter <= (others => '0');
                        ramp_direction <= '1' when unsigned(freq_stop_mhz) >= unsigned(freq_start_mhz) else '0';
                        ramp_rate_mhz_step <= resize(unsigned(ramp_rate_tenth_hz) * 100, 32);
                        ramp_active <= '1';
                    elsif control_reg(1) = '1' and control1_d = '0' then
                        ramp_active <= '0';
                        status_ramp_done <= '1';
                    elsif ramp_active = '1' then
                        if ramp_counter >= to_unsigned(one_second - 1, ramp_counter'length) then
                            ramp_counter <= (others => '0');
                            if ramp_direction = '1' then
                                if ramp_freq_mhz >= ramp_stop_mhz then
                                    ramp_freq_mhz <= ramp_stop_mhz;
                                    ramp_active <= '0';
                                    status_ramp_done <= '1';
                                elsif ramp_freq_mhz + ramp_rate_mhz_step > ramp_stop_mhz then
                                    ramp_freq_mhz <= ramp_stop_mhz;
                                else
                                    ramp_freq_mhz <= ramp_freq_mhz + ramp_rate_mhz_step;
                                end if;
                            else
                                if ramp_freq_mhz <= ramp_stop_mhz then
                                    ramp_freq_mhz <= ramp_stop_mhz;
                                    ramp_active <= '0';
                                    status_ramp_done <= '1';
                                elsif ramp_freq_mhz - ramp_rate_mhz_step < ramp_stop_mhz then
                                    ramp_freq_mhz <= ramp_stop_mhz;
                                else
                                    ramp_freq_mhz <= ramp_freq_mhz - ramp_rate_mhz_step;
                                end if;
                            end if;
                        else
                            ramp_counter <= ramp_counter + 1;
                        end if;
                    end if;

                    if ramp_active = '1' and spi_busy = '0' and ramp_counter = 0 then
                        ftw_profile := x"00000000" & mhz_to_ftw(ramp_freq_mhz);
                        spi_cmd <= x"05";
                        spi_data <= ftw_profile;
                        spi_len <= 9;
                        spi_start <= '1';
                    end if;
                elsif mode_reg = MODE_MODULATION then
                    ramp_active <= '0';
                    playback_active <= '0';
                    if control_reg(0) = '1' and control0_d = '0' and spi_busy = '0' then
                        ftw_value := hz_to_ftw(freq_hz);
                        if modsub_reg = MOD_FREQUENCY then
                            ftw_profile := x"00000000" & ftw_value;
                        elsif modsub_reg = MOD_PHASE then
                            ftw_profile := x"00000000" & ftw_value;
                        else
                            ftw_profile := x"00000000" & ftw_value;
                        end if;
                        spi_cmd <= x"05";
                        spi_data <= ftw_profile;
                        spi_len <= 9;
                        spi_start <= '1';
                    end if;
                elsif mode_reg = MODE_IQ or mode_reg = MODE_ARBITRARY then
                    playback_active <= control_reg(0);
                    if control_reg(0) = '1' then
                        ad9957_txenable <= '1';
                    else
                        ad9957_txenable <= '0';
                    end if;
                end if;
            end if;
        end if;
    end process;

    --! \brief AD9957 SPI register-write engine.
    spi_process : process(clk)
    begin
        if rising_edge(clk) then
            if rst = '1' then
                spi_state <= SPI_IDLE;
                spi_busy <= '0';
                ad9957_sck <= '0';
                ad9957_mosi <= '0';
                ad9957_cs_n <= '1';
                ad9957_ioup <= '0';
                spi_start <= '0';
            elsif mode_reg = MODE_THROUGH then
                ad9957_sck <= cpu_ad9957_sck;
                ad9957_mosi <= cpu_ad9957_mosi;
                cpu_ad9957_miso <= ad9957_miso;
                ad9957_cs_n <= cpu_ad9957_cs_n;
                ad9957_ioup <= cpu_ad9957_ioup;
                ad9957_reset_n <= not cpu_ad9957_reset;
                ad9957_ioreset_n <= not cpu_ad9957_ioreset;
                spi_busy <= '0';
                spi_state <= SPI_IDLE;
            else
                ad9957_reset_n <= '1';
                ad9957_ioreset_n <= '1';
                case spi_state is
                    when SPI_IDLE =>
                        ad9957_sck <= '0';
                        ad9957_cs_n <= '1';
                        ad9957_ioup <= '0';
                        if spi_start = '1' then
                            spi_busy <= '1';
                            spi_shift <= spi_cmd & spi_data;
                            spi_index <= 0;
                            spi_bit <= 7;
                            ad9957_cs_n <= '0';
                            spi_state <= SPI_TX;
                            spi_start <= '0';
                        end if;
                    when SPI_TX =>
                        ad9957_sck <= not ad9957_sck;
                        if ad9957_sck = '0' then
                            ad9957_mosi <= spi_shift(71);
                            spi_shift <= spi_shift(70 downto 0) & '0';
                        else
                            if spi_bit = 0 then
                                spi_bit <= 7;
                                if spi_index + 1 >= spi_len then
                                    ad9957_cs_n <= '1';
                                    ad9957_ioup <= '1';
                                    spi_state <= SPI_IOUP;
                                else
                                    spi_index <= spi_index + 1;
                                end if;
                            else
                                spi_bit <= spi_bit - 1;
                            end if;
                        end if;
                    when SPI_IOUP =>
                        ad9957_ioup <= '0';
                        spi_busy <= '0';
                        spi_state <= SPI_IDLE;
                end case;
            end if;
        end if;
    end process;

    --! \brief SDRAM playback for IDAC and arbitrary-waveform modes.
    sdram_process : process(clk)
    begin
        if rising_edge(clk) then
            if rst = '1' then
                sdram_re_int <= '0';
                sdram_pos <= (others => '0');
                sdram_end <= (others => '0');
                wav_data18 <= (others => '0');
                iq_toggle <= '0';
                status_sdram_error <= '0';
            else
                sdram_re_int <= '0';
                sdram_rpop_int <= '0';
                if mode_reg = MODE_IQ or mode_reg = MODE_ARBITRARY then
                    if playback_active = '1' then
                        sdram_end <= unsigned(sdram_start_addr) + unsigned(sdram_length);
                        if sdram_pos = 0 then
                            sdram_pos <= unsigned(sdram_start_addr);
                        end if;
                        sdram_addr <= std_logic_vector(sdram_pos);
                        sdram_re_int <= '1';
                        if sdram_rvalid = '1' then
                            sdram_rpop_int <= '1';
                            if mode_reg = MODE_IQ then
                                if iq_toggle = '0' then
                                    wav_data18 <= "00" & sdram_rdata;
                                    iq_toggle <= '1';
                                else
                                    wav_data18 <= "00" & sdram_rdata;
                                    iq_toggle <= '0';
                                end if;
                            else
                                wav_data18 <= convert_waveform(sdram_rdata, waveform_format);
                            end if;
                            if sdram_pos + 1 >= sdram_end then
                                if loop_playback = '1' then
                                    sdram_pos <= unsigned(sdram_start_addr);
                                else
                                    sdram_pos <= sdram_pos;
                                    playback_active <= '0';
                                end if;
                            else
                                sdram_pos <= sdram_pos + 1;
                            end if;
                        end if;
                    end if;
                end if;
            end if;
        end if;
    end process;

    sdram_re <= sdram_re_int;
    sdram_rpop <= sdram_rpop_int;
    sdram_waddr <= sdram_waddr_int;
    sdram_wdata <= sdram_wdata_int;
    sdram_wen <= sdram_wen_int;
    loop_playback <= control_reg(2);
    ad9957_data <= wav_data18 when (mode_reg = MODE_IQ or mode_reg = MODE_ARBITRARY)
                   else (others => '0');
    ad9957_p0 <= '0';
    ad9957_p1 <= '0';
    ad9957_p2 <= '0';
end architecture;
